"""The 400 lb mannequin on the Staxi seat (no simulator; needs trimesh + rtree, as in the Simulations env)."""

import importlib.util
import math
from pathlib import Path

import numpy as np
import pytest

from occupant import anthropometry
from occupant.mannequin import CLEARANCE, build
from occupant.seat import staxi_seat

A = anthropometry.OBESE_180CM_181KG


@pytest.fixture(scope="module")
def seat():
    return staxi_seat()


@pytest.fixture(scope="module")
def body(seat):
    return build(A, seat)


def test_preset():
    assert A.mass == pytest.approx(181.4, abs=0.1)        # 400 lb
    assert A.bmi == pytest.approx(56, abs=0.5)
    assert sum(A.segment_fractions.values()) == pytest.approx(1.0)
    assert A.segment_fractions["trunk"] == pytest.approx(0.556, abs=0.005)


def test_seat_matches_staxi(seat):
    assert seat.seat_top_z == pytest.approx(0.561, abs=0.002)
    assert math.degrees(seat.back_angle) == pytest.approx(20.6, abs=0.2)
    assert math.degrees(seat.foot_angle) == pytest.approx(28.0, abs=0.5)


def test_mass_and_centre_of_mass(body, seat):
    mp = body.mass_properties
    assert mp.mass == pytest.approx(A.mass)
    com = mp.com
    assert abs(com[1]) < 1e-3                               # symmetric
    assert seat.back_x_at(com[2]) < com[0] < seat.seat_front_x   # over the seat, in front of the backrest
    above_seat = com[2] - seat.seat_top_z
    ahead_of_back = com[0] - seat.back_x_at(com[2])
    assert 0.20 < above_seat < 0.32 and 0.22 < ahead_of_back < 0.34   # research estimate: ~28 cm and ~28-29 cm
    assert np.all(np.linalg.eigvalsh(mp.inertia) > 0)


def test_outline(body):
    lo, hi = body.mesh().bounds
    assert hi[1] == pytest.approx(0.5 * A.elbow_breadth, abs=0.01)     # elbows: the widest part
    assert hi[2] == pytest.approx(1.465, abs=0.02)                     # head top, trunk reclined with the backrest
    assert lo[2] < 0.2                                                  # feet down on the footplates


def test_colliders_start_just_clear_of_the_chair(body):
    spec = importlib.util.spec_from_file_location("build", Path(__file__).resolve().parents[1] / "tools" / "build.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    rep = mod.fit_report(body)
    touches = {c["touches"] for c in rep["colliders"]}
    assert touches == {"seat", "seat front", "backrest", "footplate"}
    for c in rep["colliders"]:
        assert not c["penetrates"], c
        assert 0.5 * CLEARANCE * 1e3 <= c["gap_mm"] <= 2.0 * CLEARANCE * 1e3, c
