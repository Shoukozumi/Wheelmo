"""Specs and scan pattern (no simulator)."""

import math

import numpy as np
import pytest

from livox_mid360s import pattern, specs


def test_frame_and_rates():
    assert specs.POINTS_PER_FRAME == 20_000
    assert specs.RAY_PERIOD_S == pytest.approx(5e-6)
    assert specs.BASE_Z_M == pytest.approx(-0.047)
    assert specs.TOP_Z_M == pytest.approx(0.013)
    assert specs.CONNECTOR_AXIS_Z_M == pytest.approx(0.0173 - 0.047)


def test_noise_and_range_models():
    assert specs.range_sigma(0.2) == pytest.approx(0.04)
    assert specs.range_sigma(10.0) == pytest.approx(0.02)
    assert specs.range_sigma(0.05) == pytest.approx(0.04)   # flat outside the published points
    assert specs.range_sigma(30.0) == pytest.approx(0.02)
    assert specs.max_range(0.10) == pytest.approx(40.0)
    assert specs.max_range(0.80) == pytest.approx(70.0, abs=0.5)  # the Mid-360's published 80 % figure
    assert specs.max_range(5.0) == specs.RANGE_CUTOFF_M


def test_floor_visible_from():
    assert specs.floor_visible_from(1.0) == pytest.approx(1.0 / math.tan(math.radians(7)))   # ~8.1 h
    assert specs.floor_visible_from(1.0, inverted=True) == pytest.approx(1.0 / math.tan(math.radians(52)))
    assert specs.floor_visible_from(1.0, pitch_deg=30) == pytest.approx(1.0 / math.tan(math.radians(37)))
    assert specs.floor_visible_from(1.0, pitch_deg=-10) == math.inf
    # our unit's measured edges instead of the datasheet's
    assert specs.floor_visible_from(1.0, fov_deg=(-8.1, 53.7)) == pytest.approx(1.0 / math.tan(math.radians(8.1)))
    assert specs.floor_visible_from(1.0, inverted=True, fov_deg=(-8.1, 53.7)) == pytest.approx(
        1.0 / math.tan(math.radians(53.7)))


@pytest.fixture(scope="module")
def table():
    return pattern.load(pattern.TABLE_FILE)


@pytest.fixture(scope="module")
def recorded():
    return pattern.load()


def test_table(table):
    assert len(table) == 800_000
    assert table.duration_s == pytest.approx(4.0)
    assert -7.25 < table.elevation_deg.min() < -7.15
    assert 52.10 < table.elevation_deg.max() < 52.20
    assert table.azimuth_deg.min() >= 0 and table.azimuth_deg.max() < 360
    d = table.directions()
    assert d.dtype == np.float32 and np.allclose(np.linalg.norm(d, axis=1), 1, atol=1e-6)


def test_four_beams(table):
    for b in range(4):
        daz = (np.diff(table.azimuth_deg[b::4][:10_000]) + 180) % 360 - 180
        assert np.median(daz) == pytest.approx(-1.32, abs=0.02)


@pytest.mark.parametrize("seconds", [0.1, 0.3, 0.5, 1.0])
def test_coverage_matches_livox_curve(table, seconds):
    """Played at 200,000 rays/s the table reproduces the coverage plot in the manual (within 3 points)."""
    assert pattern.coverage(table, seconds) == pytest.approx(specs.LIVOX_COVERAGE_CURVE[seconds], abs=0.03)


def test_recorded_is_the_default(recorded):
    assert pattern.PATTERN_FILE == pattern.RECORDED_FILE
    assert len(recorded) == 800_000 and recorded.duration_s == pytest.approx(4.0)
    assert recorded.elevation_deg.min() == pytest.approx(-8.12, abs=0.01)
    assert recorded.elevation_deg.max() == pytest.approx(53.74, abs=0.01)
    assert "ARMCP8L0030814" in recorded.source


def test_recorded_beams_turn_the_other_way_from_the_table(recorded):
    """Our unit's azimuth counts counter-clockwise (a pole on its right showed up at 267.5 deg); the table's runs
    the other way."""
    for b in range(4):
        daz = (np.diff(recorded.azimuth_deg[b::4][:10_000]) + 180) % 360 - 180
        assert np.median(daz) == pytest.approx(1.31, abs=0.02)


@pytest.mark.parametrize("seconds", [0.1, 0.3, 0.5, 1.0])
def test_recorded_coverage_matches_livox_curve(recorded, seconds):
    assert pattern.coverage(recorded, seconds) == pytest.approx(specs.LIVOX_COVERAGE_CURVE[seconds], abs=0.03)


def test_recorded_fov_edges_tilt(recorded):
    """The view is tilted ~1.3 deg: lowest toward +X (in front, away from the connector), highest behind."""
    starts, lo, hi = pattern.elevation_edges(recorded)
    assert len(starts) == 12
    assert lo.min() == pytest.approx(-8.1, abs=0.1) and starts[np.argmin(lo)] in (0.0, 330.0)
    assert lo.max() == pytest.approx(-4.4, abs=0.1)
    assert hi.max() == pytest.approx(53.7, abs=0.1) and 150.0 <= starts[np.argmax(hi)] <= 210.0
    assert pattern.lowest_toward(recorded, 0.0) == pytest.approx(-8.1, abs=0.1)


def test_save_load_round_trip(tmp_path, table):
    f = tmp_path / "p.npz"
    zen = 90.0 - table.elevation_deg[:1000]
    pattern.save(f, table.azimuth_deg[:1000] + 360.0, zen, 5e-6, "test")
    p = pattern.load.__wrapped__(f)
    assert np.allclose(p.azimuth_deg, table.azimuth_deg[:1000], atol=0.006)
    assert np.allclose(p.elevation_deg, table.elevation_deg[:1000], atol=0.006)
    assert p.source == "test" and p.ray_period_s == 5e-6
