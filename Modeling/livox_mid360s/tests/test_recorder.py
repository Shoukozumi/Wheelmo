"""The recorder's protocol layer and pcap output, without the real sensor (a fake LiDAR on localhost)."""

import importlib.util
import socket
import struct
import threading
from pathlib import Path

import numpy as np
import pytest

TOOLS = Path(__file__).resolve().parents[1] / "tools" / "recording"


def _load(name):
    spec = importlib.util.spec_from_file_location(name, TOOLS / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


record = _load("record")
parse_capture = _load("parse_capture")


def test_crcs_match_the_protocols_named_algorithms():
    assert record.crc16(b"123456789") == 0x29B1        # CRC-16/CCITT-FALSE check value
    assert record.crc32(b"123456789") == 0xCBF43926    # CRC-32 check value


def test_frame_round_trip_and_corruption():
    data = record.pack_keys([record.K_SERIAL, record.K_CORE_TEMP])
    frame = record.pack_frame(record.CMD_GET, 7, data)
    assert frame[0] == 0xAA and struct.unpack_from("<H", frame, 2)[0] == len(frame) == 24 + len(data)
    assert record.unpack_frame(frame) == (7, record.CMD_GET, record.REQ, data)
    empty = record.pack_frame(record.CMD_DISCOVERY, 0)
    assert len(empty) == 24 and struct.unpack_from("<I", empty, 20)[0] == 0  # empty data: CRC32 field is 0
    for i in (5, 30):
        bad = bytearray(frame)
        bad[i] ^= 0xFF
        with pytest.raises(ValueError):
            record.unpack_frame(bytes(bad))


def test_key_values_and_targets():
    items = {record.K_POINT_TYPE: b"\x03", 0x0006: record.host_target("192.168.1.50", 56301, 56300)}
    packed = record.pack_key_values(items)
    assert struct.unpack_from("<HH", packed) == (2, 0)
    assert record.unpack_key_values(packed[4:], 2) == items
    assert items[0x0006] == bytes([192, 168, 1, 50]) + struct.pack("<HH", 56301, 56300)
    d = record.describe({**items, record.K_CORE_TEMP: struct.pack("<i", 4237), record.K_STATE: b"\x01",
                         record.K_FIRMWARE: bytes([35, 1, 1, 13]), record.K_SERIAL: b"ARMCP8L0030814\0\0"})
    assert d["point_type"] == "spherical" and d["state"] == "sampling" and d["core_temp_c"] == 42.37
    assert d["points_sent_to"] == "192.168.1.50:56301 (from LiDAR port 56300)"
    assert d["firmware"] == "35.1.1.13" and d["serial"] == "ARMCP8L0030814"


def test_pcap_output_reads_back_through_the_parser(tmp_path):
    path = tmp_path / "rec.pcap"
    pcap = record.PcapWriter(path, bytes.fromhex("3491f034c240"))
    rng = np.random.default_rng(0)
    for k in range(50):
        pts = np.zeros(96, parse_capture.SPHERICAL)
        pts["depth"] = rng.integers(0, 9000, 96)
        pts["theta"], pts["phi"] = rng.integers(3800, 9700, 96), rng.integers(0, 36000, 96)
        head = parse_capture.HEADER.pack(0, 36 + pts.nbytes, 4800, 96, k, 0, 3, 0, bytes(12), 0, 10**9 + k * 480_000)
        pcap.write(1000.0 + k * 4.8e-4, ("192.168.1.114", 56300), ("192.168.1.50", 56301), head + pts.tobytes())
        if k % 10 == 0:  # IMU packets share the file but come from another port
            pcap.write(1000.0, ("192.168.1.114", 56400), ("192.168.1.50", 56401), bytes(60))
    pcap.close()
    pts = parse_capture.parse(path)
    assert len(pts["depth"]) == 50 * 96
    assert np.all(np.diff(pts["time_ns"]) > 0)


class FakeLidar:
    """Answers parameter inquiries like the sensor: a key it doesn't know fails the whole inquiry (0x20)."""

    VALUES = {record.K_SERIAL: b"ARMCP8L0030814\0\0", record.K_CORE_TEMP: struct.pack("<i", 4100),
              record.K_STATE: b"\x01", record.K_POINT_TYPE: b"\x01"}

    def __init__(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.settimeout(0.2)
        self.port = self.sock.getsockname()[1]
        self.sets = []
        self.stop = False
        self.thread = threading.Thread(target=self.serve, daemon=True)
        self.thread.start()

    def serve(self):
        while not self.stop:
            try:
                buf, addr = self.sock.recvfrom(2048)
            except socket.timeout:
                continue
            seq, cmd_id, _, data = record.unpack_frame(buf)
            if cmd_id == record.CMD_GET:
                n = struct.unpack_from("<H", data)[0]
                keys = struct.unpack_from(f"<{n}H", data, 4)
                if all(k in self.VALUES for k in keys):
                    kv = record.pack_key_values({k: self.VALUES[k] for k in keys})
                    reply = struct.pack("<B", 0) + kv[:2] + kv[4:]  # ret_code, key_num, key_value_list
                else:
                    reply = struct.pack("<BH", 0x20, 0)
            else:
                key, length = struct.unpack_from("<HH", data, 4)
                self.sets.append((key, data[8:8 + length]))
                reply = struct.pack("<BH", 0, 0)
            self.sock.sendto(record.pack_frame(cmd_id, seq, reply, cmd_type=record.ACK), addr)

    def close(self):
        self.stop = True
        self.thread.join()
        self.sock.close()


def test_get_and_set_against_a_fake_lidar():
    fake = FakeLidar()
    lidar = record.Lidar("127.0.0.1", fake.port, host_ip="127.0.0.1", host_cmd_port=0, timeout=0.5)
    try:
        values = lidar.get([record.K_SERIAL, record.K_CORE_TEMP, 0x0029])  # 0x0029: a Mid-360L-only key
        assert set(values) == {record.K_SERIAL, record.K_CORE_TEMP}        # fell back to one key at a time
        assert record.describe(values)["core_temp_c"] == 41.0
        assert lidar.set(record.K_POINT_TYPE, b"\x03") == 0
        assert fake.sets == [(record.K_POINT_TYPE, b"\x03")]
    finally:
        lidar.close()
        fake.close()
