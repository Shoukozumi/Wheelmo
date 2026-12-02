"""Record our Mid-360S over Ethernet, without ROS or the Livox SDK, into a file parse_capture.py reads.

    python3 -I tools/recording/record.py --info                           # from Modeling/livox_mid360s/
    python3 -I tools/recording/record.py mid360s_table --seconds 180      # 3 min of spherical points + IMU
    python3 -I tools/recording/record.py shinai_1m --seconds 20 --note "shinai upright, 1.00 m along +X"
    python3 -I tools/recording/record.py screen_45 --detect-mode sensitive

It speaks Livox's Mid-360 series control protocol directly (UDP; Livox wiki "livox_eth_protocol_mid360"):
- finds the sensor by broadcast (port 56000) and reads its serial number, firmware and settings;
- switches it to spherical points (data type 3, so rays with no return keep their angles) and points its point,
  IMU and status streams at this computer;
- saves every packet it sends as a pcap file (each packet wrapped in Ethernet + IPv4 + UDP headers, as tcpdump
  would write it), plus a JSON file with the sensor's details, the settings used and a once-a-second status
  log (state, core temperature, diagnostics);
- on exit puts the point type, detection mode and IMU switch back as it found them.

Standard library only, so it runs on the laptop (WSL, with Livox Viewer closed: both use the same ports) and on
the Jetson. Under WSL's mirrored networking, Windows' Hyper-V firewall must let the sensor's UDP in: see
README.md, "Recording our own sensor".
"""

from __future__ import annotations

import argparse
import binascii
import datetime as dt
import ipaddress
import json
import re
import select
import socket
import struct
import subprocess
import sys
import time
import zlib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]

# ---------------------------------------------------------------- protocol constants (Livox wiki, Mid-360 series)

DISCOVERY_PORT = 56000      # fixed, broadcast only
LIDAR_CMD_PORT = 56100
HOST_CMD_PORT = 56101       # "recommended"
# stream: (LiDAR source port, host destination port, key that configures it)
STREAMS = {"status": (56200, 56201, 0x0005), "points": (56300, 56301, 0x0006), "imu": (56400, 56401, 0x0007)}

CMD_DISCOVERY, CMD_SET, CMD_GET = 0x0000, 0x0100, 0x0101
REQ, ACK = 0x00, 0x01
SENDER_HOST = 0x00

K_POINT_TYPE, K_PATTERN_MODE = 0x0000, 0x0001
K_DETECT_MODE, K_WORK_MODE, K_IMU_ON, K_SPEED_MODE = 0x0018, 0x001A, 0x001C, 0x0021
K_SERIAL, K_PRODUCT, K_FIRMWARE, K_LOADER, K_HARDWARE, K_MAC = 0x8000, 0x8001, 0x8002, 0x8003, 0x8004, 0x8005
K_STATE, K_CORE_TEMP, K_DIAG, K_HMS = 0x8006, 0x8007, 0x800E, 0x8011

INFO_KEYS = [K_SERIAL, K_PRODUCT, K_FIRMWARE, K_LOADER, K_HARDWARE, K_MAC, K_STATE, K_CORE_TEMP, K_DIAG, K_HMS,
             K_POINT_TYPE, K_PATTERN_MODE, K_DETECT_MODE, K_WORK_MODE, K_IMU_ON, K_SPEED_MODE,
             *(key for _, _, key in STREAMS.values())]
STATUS_KEYS = [K_STATE, K_CORE_TEMP, K_DIAG]

DEVICE_TYPES = {9: "Mid-360", 35: "Mid-360S", 41: "Mid-360L"}
STATES = {0x01: "sampling", 0x02: "idle", 0x04: "error", 0x05: "self-check", 0x06: "motor start-up",
          0x08: "upgrading", 0x09: "ready"}
POINT_TYPES = {1: "Cartesian 32-bit", 2: "Cartesian 16-bit", 3: "spherical"}
DETECT_MODES = {"normal": 0, "sensitive": 1}
SPEED_MODES = {0: "normal", 1: "low-speed", 2: "high-speed"}
RET_CODES = {0x00: "success", 0x01: "failed", 0x02: "not allowed in the current state", 0x03: "value out of range",
             0x20: "parameter not supported", 0x21: "takes effect after a reboot", 0x22: "read-only",
             0x23: "wrong length", 0x24: "key count mismatch"}
SAMPLING = 0x01
POINT_DATA_TYPE_OFFSET = 10  # data_type byte in a point packet header

# ---------------------------------------------------------------- frames


HEAD = struct.Struct("<BBHIHBB6s")  # sof, version, length, seq_num, cmd_id, cmd_type, sender_type, reserved
SOF = 0xAA


def crc16(data: bytes) -> int:
    """CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF): the control frame's header check."""
    return binascii.crc_hqx(data, 0xFFFF)


def crc32(data: bytes) -> int:
    """CRC-32 (the zlib one): the control frame's data check."""
    return zlib.crc32(data) & 0xFFFFFFFF


def pack_frame(cmd_id: int, seq: int, data: bytes = b"", cmd_type: int = REQ) -> bytes:
    """A control frame from the host: 24-byte header (two CRCs) + data. An empty data field has CRC32 0."""
    head = HEAD.pack(SOF, 0, 24 + len(data), seq, cmd_id, cmd_type, SENDER_HOST, bytes(6))
    return head + struct.pack("<HI", crc16(head), crc32(data) if data else 0) + data


def unpack_frame(buf: bytes) -> tuple[int, int, int, bytes]:
    """(seq_num, cmd_id, cmd_type, data) of a control frame; ValueError if it isn't a valid one."""
    if len(buf) < 24 or buf[0] != SOF:
        raise ValueError("not a Livox control frame")
    _, _, length, seq, cmd_id, cmd_type, _, _ = HEAD.unpack_from(buf)
    c16, c32 = struct.unpack_from("<HI", buf, 18)
    if length < 24 or length > len(buf):
        raise ValueError(f"bad length {length}")
    if c16 != crc16(buf[:18]):
        raise ValueError("header CRC mismatch")
    data = bytes(buf[24:length])
    if data and c32 != crc32(data):
        raise ValueError("data CRC mismatch")
    return seq, cmd_id, cmd_type, data


def pack_key_values(items: dict[int, bytes]) -> bytes:
    """Parameter-configuration data: key_num, reserved, then (key, length, value) per key."""
    return struct.pack("<HH", len(items), 0) + b"".join(struct.pack("<HH", k, len(v)) + v for k, v in items.items())


def pack_keys(keys: list[int]) -> bytes:
    """Parameter-inquiry data: key_num, reserved, then the keys."""
    return struct.pack("<HH", len(keys), 0) + b"".join(struct.pack("<H", k) for k in keys)


def unpack_key_values(buf: bytes, count: int) -> dict[int, bytes]:
    out, off = {}, 0
    for _ in range(count):
        key, length = struct.unpack_from("<HH", buf, off)
        out[key] = bytes(buf[off + 4:off + 4 + length])
        off += 4 + length
    return out


def host_target(host_ip: str, host_port: int, lidar_port: int) -> bytes:
    """Value of a *_host_ipcfg key: destination IP, destination (host) port, source (LiDAR) port."""
    return socket.inet_aton(host_ip) + struct.pack("<HH", host_port, lidar_port)


def _text(b: bytes) -> str:
    return b.split(b"\0", 1)[0].decode(errors="replace")


def describe(values: dict[int, bytes]) -> dict:
    """Readable form of the parameters in ``values`` (only the keys present)."""
    d: dict = {}
    v = values.get
    if K_SERIAL in values:
        d["serial"] = _text(v(K_SERIAL))
    if K_PRODUCT in values:
        d["product_info"] = _text(v(K_PRODUCT))
    for key, name in ((K_FIRMWARE, "firmware"), (K_LOADER, "loader"), (K_HARDWARE, "hardware")):
        if key in values:
            d[name] = ".".join(str(x) for x in v(key))
    if K_MAC in values:
        d["mac"] = ":".join(f"{x:02x}" for x in v(K_MAC))
    if K_STATE in values:
        d["state"] = STATES.get(v(K_STATE)[0], f"0x{v(K_STATE)[0]:02x}")
    if K_CORE_TEMP in values:
        d["core_temp_c"] = struct.unpack("<i", v(K_CORE_TEMP))[0] / 100.0
    if K_DIAG in values:
        d["diag_status"] = f"0x{struct.unpack('<H', v(K_DIAG))[0]:04x}"  # 0 = every module normal
    if K_HMS in values:
        d["hms_codes"] = [f"0x{c:08x}" for c in struct.unpack(f"<{len(v(K_HMS)) // 4}I", v(K_HMS)) if c]
    if K_POINT_TYPE in values:
        d["point_type"] = POINT_TYPES.get(v(K_POINT_TYPE)[0], str(v(K_POINT_TYPE)[0]))
    if K_PATTERN_MODE in values:
        d["pattern_mode"] = "non-repetitive" if v(K_PATTERN_MODE)[0] == 0 else str(v(K_PATTERN_MODE)[0])
    if K_DETECT_MODE in values:
        d["detect_mode"] = {0: "normal", 1: "sensitive"}.get(v(K_DETECT_MODE)[0], str(v(K_DETECT_MODE)[0]))
    if K_WORK_MODE in values:
        d["target_work_mode"] = STATES.get(v(K_WORK_MODE)[0], str(v(K_WORK_MODE)[0]))
    if K_IMU_ON in values:
        d["imu_on"] = bool(v(K_IMU_ON)[0])
    if K_SPEED_MODE in values:
        d["motor_speed_mode"] = SPEED_MODES.get(v(K_SPEED_MODE)[0], str(v(K_SPEED_MODE)[0]))
    for name, (_, _, key) in STREAMS.items():
        if key in values and len(v(key)) == 8:
            ip = socket.inet_ntoa(v(key)[:4])
            host_port, lidar_port = struct.unpack("<HH", v(key)[4:])
            d[f"{name}_sent_to"] = f"{ip}:{host_port} (from LiDAR port {lidar_port})"
    return d


# ---------------------------------------------------------------- network


def broadcast_addresses() -> list[str]:
    """Broadcast address of every local IPv4 network (from ``ip addr``); 255.255.255.255 if that fails."""
    try:
        out = subprocess.run(["ip", "-4", "-o", "addr", "show"], capture_output=True, text=True, check=True).stdout
    except (OSError, subprocess.CalledProcessError):
        return ["255.255.255.255"]
    nets = {ipaddress.ip_interface(f"{m[1]}/{m[2]}").network for m in re.finditer(r"inet (\d+\.\d+\.\d+\.\d+)/(\d+)", out)}
    found = sorted(str(n.broadcast_address) for n in nets if not n.is_loopback and n.prefixlen < 31)
    return found or ["255.255.255.255"]


def source_ip_for(ip: str) -> str:
    """This computer's address on the route to ``ip``."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.connect((ip, 9))
        return s.getsockname()[0]


def _bind_udp(addr: str, port: int, what: str) -> socket.socket:
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.bind((addr, port))
    except OSError as e:
        s.close()
        raise SystemExit(f"can't open UDP port {port} for {what} ({e.strerror}). Close Livox Viewer, the ROS "
                         "driver or any other program talking to the sensor, then try again.") from e
    return s


def discover(timeout: float = 1.5) -> list[dict]:
    """Every Mid-360-series LiDAR answering the broadcast discovery on the local networks."""
    s = _bind_udp("", DISCOVERY_PORT, "discovery")
    s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    frame = pack_frame(CMD_DISCOVERY, 0)
    for addr in broadcast_addresses():
        try:
            s.sendto(frame, (addr, DISCOVERY_PORT))
        except OSError:
            pass
    found: dict[str, dict] = {}
    end = time.monotonic() + timeout
    while (left := end - time.monotonic()) > 0:
        if not select.select([s], [], [], left)[0]:
            break
        buf, _ = s.recvfrom(2048)
        try:
            _, cmd_id, cmd_type, data = unpack_frame(buf)
        except ValueError:
            continue
        if cmd_id != CMD_DISCOVERY or cmd_type != ACK or len(data) < 24:  # our own broadcast comes back as a REQ
            continue
        _, dev, serial, ip, port = struct.unpack_from("<BB16s4sH", data)
        found[_text(serial)] = {"serial": _text(serial), "device_type": dev,
                                "model": DEVICE_TYPES.get(dev, f"unknown (type {dev})"),
                                "ip": socket.inet_ntoa(ip), "cmd_port": port}
    s.close()
    return list(found.values())


class Lidar:
    """Control connection to one LiDAR: blocking requests (``get``, ``set``) and fire-and-forget ones (``send``)."""

    def __init__(self, ip: str, cmd_port: int = LIDAR_CMD_PORT, host_ip: str | None = None,
                 host_cmd_port: int = HOST_CMD_PORT, timeout: float = 1.0):
        self.ip, self.cmd_port, self.timeout = ip, cmd_port, timeout
        self.host_ip = host_ip or source_ip_for(ip)
        self.sock = _bind_udp(self.host_ip, host_cmd_port, "commands")
        self.seq = 0

    def close(self) -> None:
        self.sock.close()

    def send(self, cmd_id: int, data: bytes = b"") -> int:
        self.seq = (self.seq + 1) & 0xFFFFFFFF
        self.sock.sendto(pack_frame(cmd_id, self.seq, data), (self.ip, self.cmd_port))
        return self.seq

    def read_ack(self) -> tuple[int, int, bytes] | None:
        """(seq_num, cmd_id, data) of one waiting ACK, or None."""
        try:
            buf = self.sock.recv(2048, socket.MSG_DONTWAIT)
            seq, cmd_id, cmd_type, data = unpack_frame(buf)
        except (BlockingIOError, ValueError):
            return None
        return (seq, cmd_id, data) if cmd_type == ACK else None

    def request(self, cmd_id: int, data: bytes = b"", tries: int = 3) -> bytes:
        for _ in range(tries):
            seq = self.send(cmd_id, data)
            end = time.monotonic() + self.timeout
            while (left := end - time.monotonic()) > 0:
                if not select.select([self.sock], [], [], left)[0]:
                    break
                ack = self.read_ack()
                if ack and ack[0] == seq and ack[1] == cmd_id:
                    return ack[2]
        raise TimeoutError(f"no answer from {self.ip}:{self.cmd_port} to command 0x{cmd_id:04x}")

    def _get(self, keys: list[int]) -> tuple[int, dict[int, bytes]]:
        data = self.request(CMD_GET, pack_keys(keys))
        ret, count = struct.unpack_from("<BH", data)
        return ret, (unpack_key_values(data[3:], count) if ret == 0 else {})

    def get(self, keys: list[int]) -> dict[int, bytes]:
        """Values of ``keys``; a key the sensor doesn't support is left out (it fails the whole inquiry, as
        Viewer 2.6.2 found, so on failure ask one key at a time)."""
        ret, values = self._get(keys)
        if ret == 0 or len(keys) == 1:
            return values
        out: dict[int, bytes] = {}
        for key in keys:
            out.update(self._get([key])[1])
        return out

    def set(self, key: int, value: bytes) -> int:
        """Set one parameter; returns the sensor's return code (0 = success)."""
        return self.request(CMD_SET, pack_key_values({key: value}))[0]


# ---------------------------------------------------------------- pcap


def _ip_checksum(header: bytes) -> int:
    s = sum(struct.unpack(f">{len(header) // 2}H", header))
    s = (s & 0xFFFF) + (s >> 16)
    s = (s & 0xFFFF) + (s >> 16)
    return ~s & 0xFFFF


class PcapWriter:
    """tcpdump-style pcap (libpcap 2.4, Ethernet link type): each UDP payload in Ethernet + IPv4 + UDP headers."""

    def __init__(self, path: Path, lidar_mac: bytes = bytes(6)):
        self.f = open(path, "wb", buffering=1 << 20)
        self.f.write(struct.pack("<IHHiIII", 0xA1B2C3D4, 2, 4, 0, 0, 65535, 1))
        self.eth = bytes(6) + lidar_mac + b"\x08\x00"
        self.ip_id = 0

    def write(self, t: float, src: tuple[str, int], dst: tuple[str, int], payload: bytes) -> None:
        udp = struct.pack(">HHHH", src[1], dst[1], 8 + len(payload), 0)  # no UDP checksum (allowed on IPv4)
        self.ip_id = (self.ip_id + 1) & 0xFFFF
        ip = struct.pack(">BBHHHBBH4s4s", 0x45, 0, 28 + len(payload), self.ip_id, 0x4000, 64, 17, 0,
                         socket.inet_aton(src[0]), socket.inet_aton(dst[0]))
        ip = ip[:10] + struct.pack(">H", _ip_checksum(ip)) + ip[12:]
        frame = self.eth + ip + udp + payload
        sec = int(t)
        self.f.write(struct.pack("<IIII", sec, int((t - sec) * 1e6), len(frame), len(frame)) + frame)

    def close(self) -> None:
        self.f.close()


# ---------------------------------------------------------------- recording


def _with(stem: Path, suffix: str) -> Path:
    """``stem`` + ``suffix``, keeping any dots in the name (``shinai_1.02`` -> ``shinai_1.02.pcap``)."""
    return stem.with_name(stem.name + suffix)


def _check(ret: int, what: str, required: bool = False) -> bool:
    if ret == 0:
        return True
    msg = f"{what}: sensor says {RET_CODES.get(ret, f'error 0x{ret:02x}')}"
    if required:
        raise SystemExit(msg)
    print(f"[WARN] {msg}")
    return False


def record(lidar: Lidar, sensor: dict, out: Path, seconds: float, warmup: float, detect_mode: str | None,
           imu: bool, note: str, keep_settings: bool) -> dict:
    """Configure the sensor, save ``seconds`` of its packets to ``out``.pcap, write ``out``.json; returns the JSON."""
    before = lidar.get([K_POINT_TYPE, K_DETECT_MODE, K_IMU_ON])
    socks = {name: _bind_udp(lidar.host_ip, host_port, f"the {name} stream")
             for name, (_, host_port, _) in STREAMS.items()}
    for s in socks.values():
        s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 8 << 20)
        s.setblocking(False)
    by_sock = {s: name for name, s in socks.items()}

    changed: dict[int, bytes] = {}

    def setting(key: int, value: bytes, what: str, required: bool = False) -> None:
        if before.get(key) not in (None, value):
            changed[key] = before[key]
        _check(lidar.set(key, value), what, required)

    setting(K_POINT_TYPE, b"\x03", "spherical points", required=True)
    for name, (lidar_port, host_port, key) in STREAMS.items():
        _check(lidar.set(key, host_target(lidar.host_ip, host_port, lidar_port)), f"sending {name} here",
               required=name == "points")
    setting(K_IMU_ON, b"\x01" if imu else b"\x00", "IMU on" if imu else "IMU off")
    if detect_mode:
        setting(K_DETECT_MODE, bytes([DETECT_MODES[detect_mode]]), f"{detect_mode} detection mode")
    _check(lidar.set(K_WORK_MODE, bytes([SAMPLING])), "start sampling", required=True)

    stats = {name: 0 for name in STREAMS}
    points = lost = 0
    last_cnt: int | None = None
    status_log: list[dict] = []
    pending: dict[int, float] = {}
    pcap = PcapWriter(_with(out, ".pcap"), bytes.fromhex(sensor.get("mac", "00" * 6).replace(":", "")))
    tty = sys.stdout.isatty()
    t_start = time.monotonic()
    t_rec = t_start + warmup
    t_end = t_rec + seconds
    next_status = t_start
    last_print = 0.0
    started_utc = None
    status: dict = {}
    print(f"[INFO] {'warming up ' + format(warmup, 'g') + ' s, then ' if warmup else ''}recording "
          f"{seconds:g} s to {_with(out, '.pcap')}  (Ctrl-C stops early)")
    try:
        while (now := time.monotonic()) < t_end:
            if now >= next_status:
                pending[lidar.send(CMD_GET, pack_keys(STATUS_KEYS))] = now - t_rec
                next_status += 1.0
            ready = select.select([*socks.values(), lidar.sock], [], [], 0.05)[0]
            if lidar.sock in ready:
                while (ack := lidar.read_ack()) is not None:
                    seq, cmd_id, data = ack
                    if cmd_id == CMD_GET and seq in pending and data[0] == 0:
                        status = describe(unpack_key_values(data[3:], struct.unpack_from("<H", data, 1)[0]))
                        status_log.append({"t_s": round(pending.pop(seq), 2), **status})
            recording = time.monotonic() >= t_rec
            if recording and started_utc is None:
                started_utc = dt.datetime.now(dt.timezone.utc).isoformat(timespec="seconds")
            for s in ready:
                name = by_sock.get(s)
                if name is None:
                    continue
                lidar_port = STREAMS[name][0]
                while True:
                    try:
                        payload, (src_ip, src_port) = s.recvfrom(2048)
                    except BlockingIOError:
                        break
                    if not recording:
                        continue
                    pcap.write(time.time(), (src_ip, src_port or lidar_port), (lidar.host_ip, STREAMS[name][1]),
                               payload)
                    stats[name] += 1
                    # count spherical packets only: the first few after the switch are still Cartesian
                    if name == "points" and len(payload) >= 36 and payload[POINT_DATA_TYPE_OFFSET] == 3:
                        dot_num, cnt = struct.unpack_from("<HH", payload, 5)
                        points += dot_num
                        if last_cnt is not None and cnt != 0 and cnt != (last_cnt + 1) & 0xFFFF:
                            lost += (cnt - last_cnt - 1) & 0xFFFF
                        last_cnt = cnt
            now = time.monotonic()
            if now - last_print >= (1.0 if tty else 10.0):
                last_print = now
                el = now - t_rec
                temp = status.get("core_temp_c")
                line = (f"{'recording' if el >= 0 else 'warming up'} {abs(el):5.0f} s  "
                        f"{points / el if el > 0.5 else 0:9,.0f} points/s  {lost} packets lost  "
                        f"{'' if temp is None else format(temp, '.1f') + ' C  '}{status.get('state', '')}")
                print("\r" + line.ljust(90), end="", flush=True) if tty else print(line, flush=True)
    except KeyboardInterrupt:
        print("\n[INFO] stopped early")
    finally:
        pcap.close()
        for s in socks.values():
            s.close()
        restored = {}
        if not keep_settings:
            for key, value in changed.items():
                if _check(lidar.set(key, value), f"restoring 0x{key:04x}"):
                    restored.update(describe({key: value}))
    if tty:
        print()
    duration = max(time.monotonic() - t_rec, 0.0)
    meta = {
        "pcap": _with(out, ".pcap").name,
        "note": note,
        "started_utc": started_utc,
        "seconds": round(min(duration, seconds), 2),
        "warmup_s": warmup,
        "sensor": sensor,
        "host_ip": lidar.host_ip,
        "settings_used": {"point_type": "spherical", "imu_on": imu,
                          "detect_mode": detect_mode or sensor.get("detect_mode")},
        "settings_restored": restored,
        "packets": stats,
        "points": points,
        "point_rate_hz": round(points / duration) if duration > 0 else 0,
        "point_packets_lost_estimate": lost,
        "status_log": status_log,
        "recorded_with": "Modeling/livox_mid360s/tools/recording/record.py",
    }
    _with(out, ".json").write_text(json.dumps(meta, indent=2) + "\n")
    print(f"[INFO] {points:,} points ({meta['point_rate_hz']:,}/s), {stats['imu']:,} IMU packets, "
          f"~{lost} point packets lost")
    print(f"[INFO] wrote {_with(out, '.pcap')} and {_with(out, '.json').name}")
    return meta


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("name", nargs="?", help="recording name (default: capture_<date>_<time>)")
    ap.add_argument("--info", action="store_true", help="only find the sensor and print its details; change nothing")
    ap.add_argument("--seconds", type=float, default=60.0, help="how long to record (default 60)")
    ap.add_argument("--warmup", type=float, default=0.0, help="seconds to run before recording starts (default 0)")
    ap.add_argument("--detect-mode", choices=sorted(DETECT_MODES), default=None,
                    help="set the detection mode for this recording (sensitive: better on very dark or bright "
                         "surfaces, slightly more noise); default: leave it as it is")
    ap.add_argument("--no-imu", action="store_true", help="don't record the IMU stream")
    ap.add_argument("--note", default="", help="what the sensor was looking at; saved in the JSON")
    ap.add_argument("--lidar-ip", help="pick this sensor if several answer")
    ap.add_argument("--host-ip", help="this computer's address on the sensor's network (default: found from the route)")
    ap.add_argument("--out-dir", type=Path, default=ROOT / "recordings", help="default: recordings/")
    ap.add_argument("--keep-settings", action="store_true", help="leave the sensor in spherical mode afterwards")
    args = ap.parse_args()

    found = discover()
    if args.lidar_ip:
        found = [d for d in found if d["ip"] == args.lidar_ip] or [{"ip": args.lidar_ip, "cmd_port": LIDAR_CMD_PORT}]
    if not found:
        raise SystemExit("no sensor answered. Check it's powered (C.V. lit, ~0.5 A at 12 V) and cabled, that this "
                         "computer has an address on 192.168.1.x, and on WSL that the Hyper-V firewall rule from "
                         "README.md is in place.")
    if len(found) > 1:
        raise SystemExit("several sensors answered: " + ", ".join(f"{d['serial']} at {d['ip']}" for d in found)
                         + ". Pick one with --lidar-ip.")
    lidar = Lidar(found[0]["ip"], found[0].get("cmd_port", LIDAR_CMD_PORT), args.host_ip)
    try:
        sensor = {**{k: v for k, v in found[0].items() if k != "cmd_port"}, **describe(lidar.get(INFO_KEYS))}
        width = max(map(len, sensor))
        print("\n".join(f"  {k.ljust(width)}  {v}" for k, v in sensor.items()))
        if sensor.get("model") not in (None, "Mid-360S"):
            print(f"[WARN] this is a {sensor['model']}, not the Mid-360S the twin describes")
        if sensor.get("motor_speed_mode", "normal") != "normal":
            print("[WARN] the motor isn't in normal speed mode; the twin's scan pattern assumes normal")
        if args.info:
            return
        args.out_dir.mkdir(parents=True, exist_ok=True)
        name = args.name or dt.datetime.now().strftime("capture_%Y%m%d_%H%M%S")
        out = args.out_dir / name
        if _with(out, ".pcap").exists():
            raise SystemExit(f"{_with(out, '.pcap')} already exists; pick another name")
        record(lidar, sensor, out, args.seconds, args.warmup, args.detect_mode, not args.no_imu, args.note,
               args.keep_settings)
    finally:
        lidar.close()


if __name__ == "__main__":
    main()
