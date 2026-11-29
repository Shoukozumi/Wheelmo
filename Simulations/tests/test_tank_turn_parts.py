"""The tank-turn experiment's building blocks that run without Isaac Lab: the Staxi geometry read from the CAD
output, the footprint metrics and the wheel-speed controller."""

import math

import numpy as np
import pytest
import torch
from shapely.geometry import Polygon, box

from wheelmo_sim.footprint import angled_corridor_width, fit_circle, place, ring_about, swept_area, turning_diameter
from wheelmo_sim.motor import MotorCfg, WheelSpeedController, rolling_resistance
from wheelmo_sim.staxi_geometry import URDF, plan_outlines, staxi_geometry

needs_cad = pytest.mark.skipif(not URDF.exists(), reason="Staxi CAD not built (Modeling/staxi/build.py)")


# ---------------------------------------------------------------- Staxi geometry


@needs_cad
def test_staxi_numbers_match_the_cad():
    g = staxi_geometry()
    assert g.track == pytest.approx(0.636)
    assert g.rear_wheel_radius == pytest.approx(0.101)
    assert g.mass == pytest.approx(57 * 0.4536, abs=0.01)  # Staxi spec: 57 lb
    assert 0.10 < g.com[0] < 0.16 and abs(g.com[1]) < 1e-3


@needs_cad
def test_outline_reaches_the_footrests_and_tyres():
    body, caster = plan_outlines()
    minx, miny, maxx, maxy = body.bounds
    assert maxx == pytest.approx(0.721, abs=0.005)    # footrests
    assert minx == pytest.approx(-0.304, abs=0.005)   # brake bar
    assert maxy == pytest.approx(0.346, abs=0.005)    # tyre outer faces
    assert caster.bounds[0] < -0.09                   # the caster wheel trails behind its swivel
    # spinning about the axle midpoint sweeps a circle through the footrest corners
    reach = max(math.hypot(x, y) for x, y in body.exterior.coords)
    assert reach == pytest.approx(0.736, abs=0.005)


# ---------------------------------------------------------------- footprints


def test_angled_corridor_width_of_an_l():
    # an L made of a 1 m wide leg along +x and a 1 m wide leg turning left at its end
    l_shape = swept_area([box(0, 0, 5, 1), box(4, 0, 5, 5)])
    assert angled_corridor_width(l_shape, 0.0, +1) == pytest.approx(1.0, abs=1e-6)
    # the same L travelled the other way round is a right turn
    assert angled_corridor_width(place(l_shape, 0, 0, math.pi / 2), math.pi / 2, +1) == pytest.approx(1.0, abs=1e-6)
    mirrored = Polygon([(x, -y) for x, y in l_shape.exterior.coords])
    assert angled_corridor_width(mirrored, 0.0, -1) == pytest.approx(1.0, abs=1e-6)


def test_a_spinning_rectangle_needs_its_diagonal_circle():
    rect = box(-0.3, -0.2, 0.7, 0.2)
    sweep = swept_area([place(rect, 0, 0, a) for a in np.linspace(0, 2 * math.pi, 721)])
    assert turning_diameter(sweep) == pytest.approx(2 * math.hypot(0.7, 0.2), rel=1e-3)
    inner, outer = ring_about([place(rect, 0, 0, a) for a in (0.0, 1.0)], (0.0, 0.0))
    assert inner == 0.0 and outer == pytest.approx(math.hypot(0.7, 0.2))


def test_fit_circle():
    a = np.linspace(0, 2 * math.pi, 50)
    cx, cy, r = fit_circle(np.column_stack([1 + 2 * np.cos(a), -3 + 2 * np.sin(a)]))
    assert (cx, cy, r) == pytest.approx((1, -3, 2))


# ---------------------------------------------------------------- motor


def _spin_up(cfg: MotorCfg, inertia: float, load: float, seconds: float, target: float, dt: float = 1 / 480):
    """Drive a bare inertia with a constant load torque; return the speed and the controller."""
    ctrl = WheelSpeedController(cfg, 1, 1, dt, 0.101, inertia - cfg.rotor_inertia)
    w = torch.zeros(1, 1)
    for _ in range(int(seconds / dt)):
        tau = ctrl(torch.full((1, 1), target), w)
        w = w + (tau - load) / inertia * dt
    return w.item(), ctrl


def test_motor_reaches_target_without_overshoot_and_rejects_load():
    cfg = MotorCfg()
    inertia = 0.00524 + cfg.rotor_inertia  # a Staxi rear wheel plus the rotor, slipping freely
    w, ctrl = _spin_up(cfg, inertia, load=5.0, seconds=3.0, target=8.0)
    assert w == pytest.approx(8.0, abs=0.01)              # the integral removes the load error
    assert ctrl.command.item() == pytest.approx(8.0)


def test_motor_command_ramp_and_torque_limit():
    cfg = MotorCfg(accel_limit=1.0, torque_limit=40.0)
    dt = 1 / 480
    ctrl = WheelSpeedController(cfg, 1, 2, dt, 0.101, 0.00524)
    tau = ctrl(torch.tensor([[20.0, -20.0]]), torch.zeros(1, 2))
    assert ctrl.command[0, 0].item() == pytest.approx(1.0 / 0.101 * dt)  # one step of the ramp
    for _ in range(2000):  # a stalled wheel: the torque saturates and the integral doesn't wind up
        tau = ctrl(torch.tensor([[20.0, -20.0]]), torch.zeros(1, 2))
    assert tau.tolist()[0] == pytest.approx([40.0, -40.0])
    assert ctrl.integral.abs().max().item() <= 40.0
    assert ctrl.command[0, 0].item() == pytest.approx(cfg.speed_limit)


def test_rolling_resistance_opposes_the_spin():
    drag = rolling_resistance(torch.tensor([5.0, -5.0, 0.0]), torch.tensor([400.0, 400.0, 400.0]), 0.101, 0.015)
    assert drag[0].item() == pytest.approx(-0.015 * 400 * 0.101, rel=1e-3)
    assert drag[1].item() == pytest.approx(0.015 * 400 * 0.101, rel=1e-3)
    assert drag[2].item() == 0.0
