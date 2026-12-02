"""Measure one object in front of the real sensor: which points are its, and how many of the rays aimed at it come back.

    python3 -I tools/recording/object_points.py BACKGROUND.pcap OBJECT.pcap [OBJECT2.pcap ...] [options]
    python3 -I tools/recording/object_points.py recordings/shinai_bg.pcap recordings/shinai_*m.pcap --diameter 0.03
    python3 -I tools/recording/object_points.py recordings/phone_bg.pcap recordings/phone_*.pcap --box-from recordings/phone_0.pcap

Every recording must be taken from the same, untouched sensor pose; the first is the scene without the object.
- **Object points**: points of an object recording that fall in 5 cm cells the background never hit (nor their
  neighbours), in cells hit at least ``--min-hits`` times (a still object is hit again and again; stray false
  points rarely land twice in one cell), within ``--max-range``.
- **The object's angular box**: azimuth/elevation span of its points (2nd–98th percentile), or of another
  recording's (``--box-from``: e.g. the phone square-on, to score it turned away, when few points come back). With
  ``--diameter`` (an upright cylinder such as a shinai) the azimuth span is instead the cylinder's true angular
  width at its measured distance, so the box holds exactly the rays that geometrically hit it.
- **Rays at the object**: every ray fired into the box, with or without a return (spherical mode keeps the angles
  of rays with no return), and the share that came back as object points. Below 100 %: rays the object didn't
  return (thin, dark, glossy or turned away). Above 100 % with ``--diameter``: the beam is wider than a line, so
  the object catches rays aimed just past its edges.

Reads .pcap (via parse_capture.py, which caches <name>_points.npz next to it) or *_points.npz. numpy only.
Azimuth follows the sensor's spherical output (from +X, away from the connector, toward +Y).
"""

from __future__ import annotations

import argparse
import importlib.util
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))
from livox_mid360s import specs  # noqa: E402

_spec = importlib.util.spec_from_file_location("parse_capture", HERE / "parse_capture.py")
parse_capture = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(parse_capture)

CELL_M = 0.05


def load(path: Path) -> dict[str, np.ndarray]:
    """Points of a recording: time [s from start], range [m], azimuth/elevation [deg], xyz [m], reflectivity, tag."""
    npz = path if path.name.endswith("_points.npz") else path.with_name(path.stem + "_points.npz")
    if npz.exists():
        raw = dict(np.load(npz))
    else:
        raw = parse_capture.parse(path)
        np.savez_compressed(npz, **raw)
    r = raw["depth"].astype(np.float64) / 1000.0
    az = raw["phi"] * specs.SPHERICAL_ANGLE_UNIT_DEG
    el = 90.0 - raw["theta"] * specs.SPHERICAL_ANGLE_UNIT_DEG
    a, e = np.radians(az), np.radians(el)
    xyz = np.stack([r * np.cos(e) * np.cos(a), r * np.cos(e) * np.sin(a), r * np.sin(e)], axis=-1)
    t = (raw["time_ns"] - raw["time_ns"][0]) / 1e9
    return {"t": t, "range": r, "az": az, "el": el, "xyz": xyz, "reflectivity": raw["reflectivity"],
            "tag": raw["tag"]}


def cell_keys(xyz: np.ndarray) -> np.ndarray:
    """One int64 per 5 cm cell (21 bits per axis, cells within +-50 km)."""
    c = np.floor(xyz / CELL_M).astype(np.int64) + (1 << 20)
    return (c[:, 0] << 42) | (c[:, 1] << 21) | c[:, 2]


def background_cells(bg: dict) -> np.ndarray:
    """Cells the background hit, grown by one cell in every direction (sorted, for np.isin)."""
    keys = np.unique(cell_keys(bg["xyz"][bg["range"] > 0]))
    out = [keys + ((dx << 42) + (dy << 21) + dz) for dx in (-1, 0, 1) for dy in (-1, 0, 1) for dz in (-1, 0, 1)]
    return np.unique(np.concatenate(out))


def object_mask(rec: dict, bg_cells: np.ndarray, max_range: float, min_hits: int,
                near: tuple[float, float] | None = None, radius: float = 0.25) -> np.ndarray:
    hit = (rec["range"] > 0) & (rec["range"] <= max_range)
    if near is not None:  # only around where the object stands (leaves out a person elsewhere in the room)
        hit &= np.hypot(rec["xyz"][:, 0] - near[0], rec["xyz"][:, 1] - near[1]) <= radius
    keys = cell_keys(rec["xyz"])
    new = hit & ~np.isin(keys, bg_cells)
    cells, inverse, counts = np.unique(keys[new], return_inverse=True, return_counts=True)
    mask = np.zeros(len(keys), bool)
    mask[np.flatnonzero(new)] = counts[inverse] >= min_hits
    return mask


def _wrap(deg: np.ndarray) -> np.ndarray:
    return (deg + 180.0) % 360.0 - 180.0


def angular_box(rec: dict, mask: np.ndarray) -> tuple[float, float, float, float]:
    """(azimuth centre, azimuth half-width, elevation low, elevation high) of the masked points [deg]."""
    az = rec["az"][mask]
    centre = float(np.degrees(np.angle(np.mean(np.exp(1j * np.radians(az))))))
    lo, hi = np.percentile(_wrap(az - centre), [2, 98])
    centre += (lo + hi) / 2
    e_lo, e_hi = np.percentile(rec["el"][mask], [2, 98])
    return centre % 360.0, (hi - lo) / 2, float(e_lo), float(e_hi)


def measure(rec: dict, mask: np.ndarray, box: tuple[float, float, float, float] | None,
            diameter: float | None) -> dict:
    seconds = float(rec["t"][-1])
    out = {"seconds": seconds, "object_points_per_s": mask.sum() / seconds}
    if mask.sum() < 5:
        out["note"] = "almost no object points"
        if box is None:
            return out
    else:
        rng = rec["range"][mask]
        refl = rec["reflectivity"][mask]
        out.update(range_m=float(np.median(rng)), range_sd_m=float(np.std(rng)),
                   reflectivity_median=float(np.median(refl)),
                   low_confidence_pct=float(np.mean((rec["tag"][mask] & 0x3F) != 0) * 100))
        own = angular_box(rec, mask)
        out.update(azimuth_deg=own[0], elevation_deg=(own[2], own[3]))
        if box is None:
            box = own
        if diameter:
            half = float(np.degrees(np.arcsin(min(1.0, diameter / 2 / out["range_m"]))))
            box = (own[0], half, own[2], own[3])
    centre, half, e_lo, e_hi = box
    in_box = (np.abs(_wrap(rec["az"] - centre)) <= half) & (rec["el"] >= e_lo) & (rec["el"] <= e_hi)
    rays = in_box.sum()
    out.update(box=box, rays_at_object_per_s=rays / seconds,
               returned_pct=float((mask & in_box).sum() / rays * 100) if rays else float("nan"),
               object_points_outside_box_per_s=float((mask & ~in_box).sum() / seconds))
    return out


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("background", type=Path, help="the scene without the object")
    ap.add_argument("recordings", type=Path, nargs="+", help="the scene with the object")
    ap.add_argument("--diameter", type=float, help="the object is an upright cylinder this thick [m]")
    ap.add_argument("--box-from", type=Path, help="score every recording against this one's angular box")
    ap.add_argument("--max-range", type=float, default=4.0, help="ignore points farther than this [m] (default 4)")
    ap.add_argument("--min-hits", type=int, default=3, help="hits a cell needs to count as the object (default 3)")
    ap.add_argument("--near", type=float, nargs=2, metavar=("X", "Y"),
                    help="only count points within --radius of this spot (sensor frame, m), e.g. 0.5 0")
    ap.add_argument("--radius", type=float, default=0.25, help="for --near [m] (default 0.25)")
    args = ap.parse_args()

    bg_cells = background_cells(load(args.background))
    box = None
    if args.box_from:
        ref = load(args.box_from)
        box = angular_box(ref, object_mask(ref, bg_cells, args.max_range, args.min_hits, args.near, args.radius))
        print(f"angular box from {args.box_from.name}: azimuth {box[0]:.1f} +- {box[1]:.2f} deg, "
              f"elevation {box[2]:.1f} .. {box[3]:.1f} deg")
    for path in args.recordings:
        rec = load(path)
        m = measure(rec, object_mask(rec, bg_cells, args.max_range, args.min_hits, args.near, args.radius), box,
                    args.diameter)
        print(f"\n{path.name} ({m['seconds']:.1f} s): {m['object_points_per_s']:,.0f} object points/s")
        if "range_m" in m:
            print(f"  at {m['range_m']:.3f} m (sd {m['range_sd_m'] * 100:.1f} cm), azimuth {m['azimuth_deg']:.1f} deg, "
                  f"elevation {m['elevation_deg'][0]:.1f} .. {m['elevation_deg'][1]:.1f} deg; reflectivity "
                  f"{m['reflectivity_median']:.0f}; {m['low_confidence_pct']:.1f} % tagged lower confidence")
        if "rays_at_object_per_s" in m:
            b = m["box"]
            print(f"  rays aimed at it (azimuth {b[0]:.1f} +- {b[1]:.2f}, elevation {b[2]:.1f} .. {b[3]:.1f} deg): "
                  f"{m['rays_at_object_per_s']:,.0f}/s, {m['returned_pct']:.0f} % came back as object points; "
                  f"{m['object_points_outside_box_per_s']:,.0f} object points/s fell outside the box")
        if "note" in m:
            print(f"  {m['note']}")


if __name__ == "__main__":
    main()
