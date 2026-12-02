"""The capture parser, on a synthetic tcpdump file built from the Mid-360 table."""

import importlib.util
import struct
from pathlib import Path

import numpy as np
import pytest

from livox_mid360s import pattern

spec = importlib.util.spec_from_file_location(
    "parse_capture", Path(__file__).resolve().parents[1] / "tools" / "recording" / "parse_capture.py")
parse_capture = importlib.util.module_from_spec(spec)
spec.loader.exec_module(parse_capture)


def fake_capture(path: Path, start: int, n_packets: int, az_offset_deg: float, drop: int | None = None) -> None:
    """tcpdump-style pcap of spherical point packets replaying the table from row ``start``."""
    tab = pattern.load(pattern.TABLE_FILE)
    theta = np.round((90.0 - tab.elevation_deg) / 0.01).astype(np.uint16)
    phi = (np.round(((tab.azimuth_deg + az_offset_deg) % 360.0) / 0.01).astype(np.int64) % 36000).astype(np.uint16)
    frames = []
    for k in range(n_packets):
        rows = (start + 96 * k + np.arange(96)) % len(tab)
        pts = np.zeros(96, parse_capture.SPHERICAL)
        pts["depth"] = np.where(rows % 7 == 0, 0, 2500)  # some rays with no return (angles kept)
        pts["theta"], pts["phi"] = theta[rows], phi[rows]
        header = parse_capture.HEADER.pack(5, 36 + pts.nbytes, 4800, 96, k % 65536, 0, 3, 0, b"\0" * 12, 0,
                                           10**9 + k * 480_000)
        payload = header + pts.tobytes()
        udp = struct.pack(">HHHH", 56300, 56301, 8 + len(payload), 0) + payload
        ip = struct.pack(">BBHHHBBH4s4s", 0x45, 0, 20 + len(udp), 0, 0, 64, 17, 0, bytes([192, 168, 1, 12]),
                         bytes([192, 168, 1, 5])) + udp
        eth = b"\x00" * 12 + b"\x08\x00" + ip
        if k != drop:
            frames.append(struct.pack("<IIII", k, 0, len(eth), len(eth)) + eth)
    head = struct.pack("<IHHiIII", 0xA1B2C3D4, 2, 4, 0, 0, 65535, 1)
    path.write_bytes(head + b"".join(frames))


def test_parse_and_match(tmp_path):
    f = tmp_path / "cap.pcap"
    fake_capture(f, start=123_456, n_packets=2200, az_offset_deg=180.0, drop=500)  # ~1 s
    pts = parse_capture.parse(f)
    assert len(pts["time_ns"]) == 2199 * 96
    assert np.all(np.diff(pts["time_ns"]) > 0)
    r = parse_capture.compare(pts)
    assert r["point_rate_hz"] == pytest.approx(200_000, rel=1e-3)
    assert r["packets_lost"] == 1
    assert r["no_return_angles_kept"] == 1.0
    assert r["table_lag"] == 123_456
    assert abs(abs(r["azimuth_offset_deg"]) - 180.0) < 0.02
    assert r["match_error_median_deg"] < 0.01
