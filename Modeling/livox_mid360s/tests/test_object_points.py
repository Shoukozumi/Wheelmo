"""object_points.py on a synthetic scene: a wall 3 m away, and a 3 cm upright pole 1 m in front of the sensor."""

import importlib.util
from pathlib import Path

import numpy as np
import pytest

spec = importlib.util.spec_from_file_location(
    "object_points", Path(__file__).resolve().parents[1] / "tools" / "recording" / "object_points.py")
op = importlib.util.module_from_spec(spec)
spec.loader.exec_module(op)


def scene(pole: bool, seed: int, n: int = 400_000, pole_returns: float = 1.0) -> dict:
    """Rays at random azimuth in +-30 deg and elevation -5..20 deg; the wall x = 3 m; optionally the pole."""
    rng = np.random.default_rng(seed)
    az = rng.uniform(-30, 30, n) % 360
    el = rng.uniform(-5, 20, n)
    a, e = np.radians(az), np.radians(el)
    r = 3.0 / (np.cos(e) * np.cos(a))
    if pole:  # axis at (1, 0), radius 1.5 cm, from 0.3 m below the sensor to 0.3 m above
        half = np.degrees(np.arcsin(0.015 / 1.0))
        rp = (1.0 - 0.015) / np.cos(e)
        z = rp * np.sin(e)
        on = (np.abs(op._wrap(az)) < half) & (np.abs(z) < 0.3) & (rng.random(n) < pole_returns)
        r = np.where(on, rp, r)
    r = r + rng.normal(0, 0.01, n)
    xyz = np.stack([r * np.cos(e) * np.cos(a), r * np.cos(e) * np.sin(a), r * np.sin(e)], axis=-1)
    return {"t": np.linspace(0, 2.0, n), "range": r, "az": az, "el": el, "xyz": xyz,
            "reflectivity": np.full(n, 40, np.uint8), "tag": np.zeros(n, np.uint8)}


def test_pole_is_found_and_every_ray_at_it_returns():
    bg = op.background_cells(scene(False, 1))
    rec = scene(True, 2)
    mask = op.object_mask(rec, bg, max_range=4.0, min_hits=3)
    assert np.all(np.abs(rec["range"][mask] - 1.0) < 0.06)          # only pole points
    m = op.measure(rec, mask, None, diameter=0.03)
    assert m["range_m"] == pytest.approx(0.99, abs=0.02)
    assert m["returned_pct"] == pytest.approx(100, abs=8)          # cylinder box = exactly the rays that hit it


def test_a_pole_that_returns_half_its_rays_scores_half():
    bg = op.background_cells(scene(False, 1))
    rec = scene(True, 3, pole_returns=0.5)
    m = op.measure(rec, op.object_mask(rec, bg, 4.0, 3), None, diameter=0.03)
    assert m["returned_pct"] == pytest.approx(50, abs=8)
