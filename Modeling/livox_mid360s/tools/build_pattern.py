"""Livox's mid360.csv -> livox_mid360s/data/mid360_pattern.npz (sensor spherical units, 0.01 deg).

    python tools/fetch_sources.py && python -I tools/build_pattern.py      # from Modeling/livox_mid360s/

The CSV header says "Time/s,Azimuth/deg,Zenith/deg", but its first column is just the row number 1..800000.
Rows are played at 5 us each (200,000 points/s); see livox_mid360s/pattern.py for why.
"""

from __future__ import annotations

import shutil
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from livox_mid360s import pattern, specs  # noqa: E402

CSV = ROOT / "source" / "pattern" / "mid360.csv"
LICENSE = ROOT / "source" / "pattern" / "LICENSE"


def main() -> None:
    d = np.loadtxt(CSV, delimiter=",", skiprows=1, dtype=np.float64)
    if not np.array_equal(d[:, 0], np.arange(1, len(d) + 1)):
        raise SystemExit("column 1 is no longer a plain row index; check the CSV format")
    pattern.DATA_DIR.mkdir(exist_ok=True)
    pattern.save(pattern.TABLE_FILE, d[:, 1], d[:, 2], specs.RAY_PERIOD_S,
                 "Livox-SDK/livox_laser_simulation scan_mode/mid360.csv (Mid-360 table, MIT licence)")
    shutil.copy(LICENSE, pattern.DATA_DIR / "LICENSE-livox_laser_simulation.txt")
    p = pattern.load.__wrapped__(pattern.TABLE_FILE)
    print(f"wrote {pattern.TABLE_FILE.relative_to(ROOT)}: {len(p)} rays, {p.duration_s:.2f} s, "
          f"elevation {p.elevation_deg.min():.2f}..{p.elevation_deg.max():.2f} deg, "
          f"{pattern.TABLE_FILE.stat().st_size / 1e6:.1f} MB")


if __name__ == "__main__":
    main()
