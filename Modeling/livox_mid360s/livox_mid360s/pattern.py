"""The scan pattern: which direction each ray fires in, and when (numpy only, no simulator needed).

Two pattern files, both 800,000 rays (4.0 s at one ray every 5 us = 200,000 points/s), 4 interleaved beams:

- ``data/mid360s_recorded_pattern.npz`` (**default**): the first 4 s of a 3-minute spherical-mode recording of
  our own Mid-360S (SN ARMCP8L0030814, firmware 35.1.1.8, 2026-12-01; ``tools/recording/``). Its view edges
  match the whole 3 minutes to 0.02 deg.
- ``data/mid360_pattern.npz``: Livox's official **Mid-360** table (repo Livox-SDK/livox_laser_simulation, file
  scan_mode/mid360.csv, MIT licence; ``tools/build_pattern.py``), the stand-in before we had the sensor. It fills
  the view at the same rate as our unit (coverage vs time within 2 points), but its azimuth runs the other way
  (each beam steps -1.32 deg per ray; ours +1.31 deg, counter-clockwise like the manual, checked with a pole
  placed to the sensor's right), its vertical FOV is -7.21..+52.16 deg (ours -8.12..+53.74, tilted ~1.3 deg
  and varying with azimuth: ``elevation_edges``), and it doesn't match our ray sequence even mirrored.

Both are stored in the sensor's own spherical format (zenith and azimuth in 0.01 deg, as it sends them in
spherical mode).

Angles: azimuth phi from +X toward +Y, elevation = 90 deg - zenith (zenith theta from +Z), as in the manual:
x = r sin(theta) cos(phi), y = r sin(theta) sin(phi), z = r cos(theta).
"""

from __future__ import annotations

from dataclasses import dataclass
from functools import cache
from pathlib import Path

import numpy as np

from . import specs

DATA_DIR = Path(__file__).resolve().parent / "data"
RECORDED_FILE = DATA_DIR / "mid360s_recorded_pattern.npz"  # our unit
TABLE_FILE = DATA_DIR / "mid360_pattern.npz"                # Livox's Mid-360 table
PATTERN_FILE = RECORDED_FILE
ANGLE_UNIT_DEG = specs.SPHERICAL_ANGLE_UNIT_DEG


@dataclass(frozen=True)
class Pattern:
    """A scan pattern: ray ``i`` fires at ``i * ray_period_s`` toward (azimuth_deg[i], elevation_deg[i])."""

    azimuth_deg: np.ndarray    # (N,) float64, [0, 360)
    elevation_deg: np.ndarray  # (N,) float64
    ray_period_s: float
    source: str

    def __len__(self) -> int:
        return len(self.azimuth_deg)

    @property
    def duration_s(self) -> float:
        """Time to play the whole table once [s]."""
        return len(self) * self.ray_period_s

    def directions(self, azimuth_offset_deg: float = 0.0) -> np.ndarray:
        """Unit ray directions in the sensor frame, (N, 3) float32."""
        az = np.radians(self.azimuth_deg + azimuth_offset_deg)
        el = np.radians(self.elevation_deg)
        return np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], axis=-1).astype(np.float32)

    def window(self, seconds: float, start: int = 0) -> slice | np.ndarray:
        """Indices of the rays fired during ``seconds`` from ray ``start`` (wrapping around the table)."""
        n = int(round(seconds / self.ray_period_s))
        if start == 0 and n <= len(self):
            return slice(0, n)
        return (start + np.arange(n)) % len(self)


def save(path: Path, azimuth_deg: np.ndarray, zenith_deg: np.ndarray, ray_period_s: float, source: str) -> None:
    """Write a pattern in the sensor's spherical units (0.01 deg, uint16)."""
    az = np.round(np.mod(azimuth_deg, 360.0) / ANGLE_UNIT_DEG).astype(np.int64) % round(360.0 / ANGLE_UNIT_DEG)
    zen = np.round(np.asarray(zenith_deg) / ANGLE_UNIT_DEG).astype(np.int64)
    if zen.min() < 0 or zen.max() > round(180.0 / ANGLE_UNIT_DEG):
        raise ValueError("zenith must be within 0..180 deg")
    np.savez_compressed(path, azimuth_cdeg=az.astype(np.uint16), zenith_cdeg=zen.astype(np.uint16),
                        ray_period_s=np.float64(ray_period_s), source=np.str_(source))


@cache
def load(path: Path = PATTERN_FILE) -> Pattern:
    """Load a pattern file (default: the one recorded from our Mid-360S)."""
    with np.load(path) as f:
        az = f["azimuth_cdeg"].astype(np.float64) * ANGLE_UNIT_DEG
        el = 90.0 - f["zenith_cdeg"].astype(np.float64) * ANGLE_UNIT_DEG
        return Pattern(az, el, float(f["ray_period_s"]), str(f["source"]))


def coverage(pattern: Pattern, seconds: float, cell_deg: float = 0.5, start: int = 0) -> float:
    """Fraction of the FOV's ``cell_deg`` (azimuth x elevation) cells hit by at least one ray within ``seconds``.

    The grid spans 360 deg of azimuth and the pattern's own elevation range. This is how the coverage-vs-time
    curve in the manual (section 2.2) is compared with the table; Livox's exact cell size isn't stated.
    """
    idx = pattern.window(seconds, start)
    el_lo, el_hi = pattern.elevation_deg.min(), pattern.elevation_deg.max()
    n_az = int(round(360.0 / cell_deg))
    n_el = int(np.ceil((el_hi - el_lo) / cell_deg))
    ia = np.minimum((pattern.azimuth_deg[idx] / cell_deg).astype(np.int64), n_az - 1)
    ie = np.minimum(((pattern.elevation_deg[idx] - el_lo) / cell_deg).astype(np.int64), n_el - 1)
    return len(np.unique(ia * n_el + ie)) / (n_az * n_el)


def elevation_edges(pattern: Pattern, sector_deg: float = 30.0,
                    percentile: float = 0.1) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """(sector start azimuths, lowest, highest elevation) per azimuth sector [deg].

    The edges are the ``percentile`` / 100 - ``percentile`` elevations of the rays in each sector: the outermost
    rays are sparse, so the extreme values would depend on how long the pattern is.
    """
    starts = np.arange(0.0, 360.0, sector_deg)
    k = np.minimum((pattern.azimuth_deg // sector_deg).astype(np.int64), len(starts) - 1)
    lo = np.array([np.percentile(pattern.elevation_deg[k == i], percentile) for i in range(len(starts))])
    hi = np.array([np.percentile(pattern.elevation_deg[k == i], 100.0 - percentile) for i in range(len(starts))])
    return starts, lo, hi


def lowest_toward(pattern: Pattern, azimuth_deg: float, half_width_deg: float = 15.0,
                  percentile: float = 0.1) -> float:
    """Lowest elevation [deg] of the rays within ``half_width_deg`` of ``azimuth_deg`` (``percentile``, as above)."""
    near = np.abs((pattern.azimuth_deg - azimuth_deg + 180.0) % 360.0 - 180.0) <= half_width_deg
    return float(np.percentile(pattern.elevation_deg[near], percentile))


def beam(index: np.ndarray | int) -> np.ndarray:
    """Beam ("line") number of ray ``index``: rays come in groups of 4, one per beam, as in livox_ros_driver2."""
    return np.asarray(index) % specs.NUM_BEAMS
