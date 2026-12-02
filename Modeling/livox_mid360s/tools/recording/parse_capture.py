"""Turn a raw packet capture of our Mid-360S into a pattern file, and compare it with Livox's Mid-360 table.

    python -I tools/recording/parse_capture.py capture.pcap               # from Modeling/livox_mid360s/
    python -I tools/recording/parse_capture.py capture.pcap --save-pattern

How to record the capture: see README.md, section "Recording our own sensor". In short: put the sensor in
spherical mode (point data type 3) and save its UDP point packets (LiDAR port 56300) with tcpdump.

Point packet (Mid-360 series protocol, Livox wiki "livox_eth_protocol_mid360"), little-endian:
    0 version u8 | 1 length u16 | 3 time_interval u16 (0.1 us, first to last point) | 5 dot_num u16 |
    7 udp_cnt u16 | 9 frame_cnt u8 | 10 data_type u8 | 11 time_type u8 | 12 reserved 12 B | 24 crc32 u32 |
    28 timestamp u64 (ns, first point) | 36 points
    data_type 3 (spherical), 10 B per point: depth u32 (mm) | theta u16 (zenith, 0.01 deg) |
                                            phi u16 (azimuth, 0.01 deg) | reflectivity u8 | tag u8
    Points in a packet are equally spaced in time; like livox_ros_driver2, point i is at
    timestamp + i * time_interval * 100 / dot_num ns.

Writes next to the capture: <name>_points.npz (every point, every field) and, with --save-pattern,
<name>_pattern.npz in the twin's pattern format. Prints a comparison with the Mid-360 table: point rate, packet
loss, FOV, azimuth step, coverage vs time, and where in the table the recording best matches (which also
settles the table's azimuth zero).
"""

from __future__ import annotations

import argparse
import struct
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from livox_mid360s import pattern, specs  # noqa: E402

HEADER = struct.Struct("<BHHHHBBB12sIQ")  # 36 bytes
SPHERICAL = np.dtype([("depth", "<u4"), ("theta", "<u2"), ("phi", "<u2"), ("reflectivity", "u1"), ("tag", "u1")])
POINT_PORT = 56300  # LiDAR side of the point-data stream


# ------------------------------------------------------------------------------------------------------
# pcap reading (libpcap format, as written by tcpdump -w; Ethernet or Linux cooked captures)
# ------------------------------------------------------------------------------------------------------


def udp_payloads(path: Path, src_port: int = POINT_PORT):
    """Yield the UDP payloads sent from ``src_port`` in a pcap file."""
    data = path.read_bytes()
    magic = data[:4]
    if magic in (b"\xd4\xc3\xb2\xa1", b"\x4d\x3c\xb2\xa1"):
        end = "<"
    elif magic in (b"\xa1\xb2\xc3\xd4", b"\xa1\xb2\x3c\x4d"):
        end = ">"
    else:
        raise SystemExit("not a pcap file (pcapng isn't supported: record with tcpdump -w, or convert with editcap -F pcap)")
    linktype = struct.unpack(end + "I", data[20:24])[0]
    link_len = {1: 14, 113: 16, 276: 20}.get(linktype)  # Ethernet, Linux cooked v1, v2
    if link_len is None:
        raise SystemExit(f"unsupported link type {linktype}")
    off = 24
    rec = struct.Struct(end + "IIII")
    while off + 16 <= len(data):
        _, _, incl, _ = rec.unpack_from(data, off)
        off += 16
        frame = data[off:off + incl]
        off += incl
        eth_type = struct.unpack(">H", frame[link_len - 2:link_len])[0]
        if eth_type == 0x8100:  # VLAN tag
            link, eth_type = link_len + 4, struct.unpack(">H", frame[link_len + 2:link_len + 4])[0]
        else:
            link = link_len
        if eth_type != 0x0800:  # IPv4 only
            continue
        ip = frame[link:]
        ihl = (ip[0] & 0x0F) * 4
        if ip[9] != 17 or (struct.unpack(">H", ip[6:8])[0] & 0x1FFF):  # UDP, not a fragment
            continue
        sport, _, ulen = struct.unpack(">HHH", ip[ihl:ihl + 6])
        if sport == src_port:
            yield ip[ihl + 8:ihl + ulen]


def parse(path: Path) -> dict[str, np.ndarray]:
    """Every point in the capture, with its time."""
    cols = {k: [] for k in ("time_ns", "depth", "theta", "phi", "reflectivity", "tag", "udp_cnt", "index_in_packet")}
    other_types = set()
    for payload in udp_payloads(path):
        if len(payload) < HEADER.size:
            continue
        _, _, interval, dot_num, udp_cnt, _, data_type, _, _, _, ts = HEADER.unpack_from(payload)
        if data_type != 3:
            other_types.add(data_type)
            continue
        pts = np.frombuffer(payload, SPHERICAL, count=dot_num, offset=HEADER.size)
        i = np.arange(dot_num)
        cols["time_ns"].append(ts + (i * interval * 100) // dot_num)
        for k in ("depth", "theta", "phi", "reflectivity", "tag"):
            cols[k].append(pts[k])
        cols["udp_cnt"].append(np.full(dot_num, udp_cnt, np.uint16))
        cols["index_in_packet"].append(i.astype(np.uint8))
    if not cols["time_ns"]:
        hint = f" (found data types {sorted(other_types)}: switch the sensor to spherical, type 3)" if other_types else ""
        raise SystemExit(f"no spherical point packets from port {POINT_PORT} in {path}{hint}")
    out = {k: np.concatenate(v) for k, v in cols.items()}
    order = np.argsort(out["time_ns"], kind="stable")
    return {k: v[order] for k, v in out.items()}


# ------------------------------------------------------------------------------------------------------
# comparison with the Mid-360 table
# ------------------------------------------------------------------------------------------------------


def _xcorr(table: np.ndarray, rec: np.ndarray) -> np.ndarray:
    """Circular cross-correlation c[k] = sum_j table[(k + j) % n] * conj(rec[j]), for every lag k (FFT)."""
    n, m = len(table), len(rec)
    size = 1 << int(np.ceil(np.log2(n + m)))
    ext = np.r_[table, table[:m]]
    return np.fft.ifft(np.fft.fft(ext, size) * np.conj(np.fft.fft(rec, size)))[:n]


def best_match(rec_az: np.ndarray, rec_el: np.ndarray, tab_az: np.ndarray, tab_el: np.ndarray) -> tuple[int, float]:
    """Row of the table where the recording best fits, whatever the azimuth offset; and a 0..1 match score.

    Elevation (correlation of the de-meaned sequences) and azimuth (|correlation| of exp(i az), which ignores a
    constant offset) each score 0..1; the score is their mean.
    """
    m = len(rec_el)
    e_t, e_r = tab_el - tab_el.mean(), rec_el - rec_el.mean()
    c_el = _xcorr(e_t, e_r).real / (np.linalg.norm(e_r) * np.sqrt(np.mean(e_t**2) * m) + 1e-12)
    c_az = np.abs(_xcorr(np.exp(1j * np.radians(tab_az)), np.exp(1j * np.radians(rec_az)))) / m
    score = 0.5 * (c_el + c_az)
    lag = int(np.argmax(score))
    return lag, float(score[lag])


def compare(points: dict[str, np.ndarray]) -> dict[str, float]:
    t = (points["time_ns"] - points["time_ns"][0]) * 1e-9
    zen = points["theta"] * specs.SPHERICAL_ANGLE_UNIT_DEG
    az = points["phi"] * specs.SPHERICAL_ANGLE_UNIT_DEG
    el = 90.0 - zen
    angles_kept = float(np.mean((points["theta"] > 0) | (points["phi"] > 0)))
    no_return = points["depth"] == 0
    rate = (len(t) - 1) / t[-1]
    cnt = points["udp_cnt"][points["index_in_packet"] == 0].astype(np.int64)
    lost = int(np.sum((np.diff(cnt) % 65536) - 1)) if len(cnt) > 1 else 0
    rec = pattern.Pattern(az % 360.0, el, 1.0 / rate, "recording")
    table = pattern.load(pattern.TABLE_FILE)
    r = {"points": len(t), "seconds": float(t[-1]), "point_rate_hz": rate, "packets_lost": lost,
         "no_return_fraction": float(no_return.mean()), "no_return_angles_kept": angles_kept,
         "elevation_min": float(el.min()), "elevation_max": float(el.max())}
    daz = (np.diff(az[::specs.NUM_BEAMS]) + 180.0) % 360.0 - 180.0
    r["beam_azimuth_step_deg"] = float(np.median(daz))
    for s in (0.1, 0.5, 1.0):
        if t[-1] >= s:
            r[f"coverage_{s:g}s"] = pattern.coverage(rec, s)
            r[f"table_coverage_{s:g}s"] = pattern.coverage(table, s)
    # where in the table does the recording sit, and how far off is it (first 0.1 s)?
    m = min(len(el), int(0.1 * rate))
    lag, score = best_match(az[:m], el[:m], table.azimuth_deg, table.elevation_deg)
    idx = (lag + np.arange(m)) % len(table)
    d_az = (az[:m] - table.azimuth_deg[idx] + 180.0) % 360.0 - 180.0
    offset = float(np.degrees(np.angle(np.mean(np.exp(1j * np.radians(d_az))))))
    rec_dirs = pattern.Pattern(az[:m], el[:m], 1.0, "").directions()
    tab_dirs = table.directions(offset)[idx]
    err = np.degrees(np.linalg.norm(rec_dirs.astype(np.float64) - tab_dirs, axis=1))
    r.update(table_lag=lag, match_score=score, azimuth_offset_deg=offset, match_error_median_deg=float(np.median(err)),
             match_error_p95_deg=float(np.percentile(err, 95)))
    return r


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("capture", type=Path)
    ap.add_argument("--save-pattern", action="store_true", help="also write <name>_pattern.npz for the twin")
    ap.add_argument("--pattern-seconds", type=float, default=4.0,
                    help="how much of the recording the pattern file keeps (default 4 s, like Livox's table)")
    args = ap.parse_args()
    pts = parse(args.capture)
    stem = args.capture.with_suffix("")
    np.savez_compressed(f"{stem}_points.npz", **pts)
    r = compare(pts)
    print(f"{r['points']:,} points in {r['seconds']:.2f} s = {r['point_rate_hz']:,.0f} points/s "
          f"(spec {specs.POINT_RATE_HZ:,}); {r['packets_lost']} packets lost")
    print(f"no return: {r['no_return_fraction'] * 100:.1f} % of points; angles kept on {r['no_return_angles_kept'] * 100:.1f} %"
          " of all points (needs to be ~100 % for a usable pattern)")
    print(f"elevation {r['elevation_min']:.2f} .. {r['elevation_max']:.2f} deg (table -7.21 .. 52.16); "
          f"each beam steps {r['beam_azimuth_step_deg']:.3f} deg in azimuth per point (table -1.32)")
    for s in (0.1, 0.5, 1.0):
        if f"coverage_{s:g}s" in r:
            print(f"coverage after {s:g} s: {r[f'coverage_{s:g}s'] * 100:.1f} % (table {r[f'table_coverage_{s:g}s'] * 100:.1f} %)")
    print(f"best match in the table: row {r['table_lag']:,} (score {r['match_score']:.3f}), azimuth offset "
          f"{r['azimuth_offset_deg']:+.2f} deg; direction error over 0.1 s: median {r['match_error_median_deg']:.3f}, "
          f"95 % {r['match_error_p95_deg']:.3f} deg")
    print(f"wrote {stem}_points.npz")
    if args.save_pattern:
        out = Path(f"{stem}_pattern.npz")
        rate = r["point_rate_hz"]
        n = min(len(pts["phi"]), int(round(args.pattern_seconds * rate)))
        pattern.save(out, pts["phi"][:n] * specs.SPHERICAL_ANGLE_UNIT_DEG,
                     pts["theta"][:n] * specs.SPHERICAL_ANGLE_UNIT_DEG, 1.0 / rate,
                     f"our Mid-360S, first {n / rate:g} s of {args.capture.name}")
        print(f"wrote {out}: use it with LivoxPatternCfg(pattern_file=...)")


if __name__ == "__main__":
    main()
