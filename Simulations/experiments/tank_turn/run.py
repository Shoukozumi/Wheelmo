"""Tank turn: how tightly can the Staxi turn with its two rear wheels driven directly?

The rear wheels get ideal speed-controlled motors (one per wheel, torque-limited, ramped); the casters and
anti-tip wheels stay passive. Tyres and floor share one friction coefficient (urethane on vinyl), so the wheels
can slip. Each variant (empty / with an occupant, turn ratio, corner style) runs in its own environment, all at
once; environments don't touch each other.

Tests:
    spin     wheels at equal and opposite speed: two full turns on the spot
    sweep    inner/outer wheel speed ratios from 0.75 down to -1: one full circle each
    square   a square course; corners as stop-and-spin (ratio -1) or rolling arcs (ratio > -1)

usage (from Simulations/):
    uv run python experiments/tank_turn/run.py --test spin
    uv run python experiments/tank_turn/run.py --test square --mu 0.25 --viz newton_gl
    uv run python experiments/tank_turn/run.py --test all      # every test at mu 0.5, 0.4 and 0.25

Results (summary JSON/CSV and plots) go to results/, time series to outputs/.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
import time
from pathlib import Path

from isaaclab.app import add_launcher_args, launch_simulation

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))  # Simulations/: the shared wheelmo_sim package

TESTS = ("spin", "sweep", "square")
MUS = (0.5, 0.4, 0.25)  # urethane on vinyl: grip while rolling, once sliding, slippery floor (README)
SWEEP_RATIOS = (0.75, 0.5, 0.25, 0.0, -0.25, -0.5, -0.75, -1.0)
SQUARE_RATIOS = (-1.0, -0.5, 0.0, 0.25, 0.5)

parser = argparse.ArgumentParser(description="Staxi tank-turn tests.")
parser.add_argument("--test", choices=TESTS + ("all",), default="spin")
parser.add_argument("--mu", type=float, default=0.5, help="tyre-floor friction coefficient (default 0.5)")
parser.add_argument("--mu_static", type=float, default=None,
                    help="static friction, PhysX only (Newton uses --mu alone); default = --mu")
parser.add_argument("--load", choices=("both", "empty", "occupied"), default="both",
                    help="run the empty chair, the chair with an occupant, or both side by side")
parser.add_argument("--occupant_mass", type=float, default=80.0, help="[kg]")
parser.add_argument("--speed", type=float, default=0.4, help="outer wheel's tyre speed [m/s] (spin: 72 deg/s)")
parser.add_argument("--accel", type=float, default=1.0, help="motor command ramp [m/s^2 of tyre speed]")
parser.add_argument("--torque", type=float, default=40.0, help="motor torque limit per wheel [N·m]")
parser.add_argument("--crr", type=float, default=0.015, help="rolling resistance coefficient")
parser.add_argument("--side", type=float, default=3.0, help="square course side [m]")
parser.add_argument("--ratios", type=float, nargs="+", default=None,
                    help="inner/outer wheel speed ratios (sweep) or corner ratios (square; -1 = stop and spin)")
parser.add_argument("--physics_hz", type=int, default=480)
parser.add_argument("--cone", choices=("elliptic", "pyramidal"), default="elliptic", help="MuJoCo friction cone")
parser.add_argument("--impratio", type=float, default=10.0,
                    help="MuJoCo friction-to-normal stiffness ratio: higher = less creep below the grip limit")
parser.add_argument("--fast", action="store_true", help="don't slow down to real time when a viewer is open")
parser.add_argument("--results", type=Path, default=HERE / "results")
parser.add_argument("--physics", default="newton_mjwarp", choices=["newton_mjwarp", "isaacsim_physx", "physx", "ovphysx"],
                    help="physics engine (default newton_mjwarp)")
add_launcher_args(parser)
args_cli = parser.parse_args()

if args_cli.test == "all":
    # one process per test and friction value (a process runs one simulation)
    for mu in MUS:
        for test in TESTS:
            cmd = [sys.executable, __file__, "--test", test, "--mu", str(mu)]
            print(f"\n===== {test}, mu {mu} =====", flush=True)
            subprocess.run(cmd, check=True)
    subprocess.run([sys.executable, str(HERE / "report.py"), "--summary"], check=True)
    sys.exit(0)

# WSL: run the Newton GL window on the GPU (must be set before the window's GL context exists)
if "microsoft" in Path("/proc/version").read_text().lower():
    os.environ.setdefault("GALLIUM_DRIVER", "d3d12")
    os.environ.setdefault("MESA_D3D12_DEFAULT_ADAPTER_NAME", "NVIDIA")

import numpy as np  # noqa: E402
import torch  # noqa: E402
from isaaclab_newton.physics import NewtonCfg  # noqa: E402

import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.assets import AssetBaseCfg  # noqa: E402
from isaaclab.scene import InteractiveSceneCfg  # noqa: E402
from isaaclab.sim import SimulationContext  # noqa: E402
from isaaclab.utils import instantiate  # noqa: E402

from wheelmo_sim.motor import MotorCfg, WheelSpeedController, rolling_resistance  # noqa: E402
from wheelmo_sim.staxi import (  # noqa: E402
    CASTER_SWIVEL_JOINTS, CASTER_WHEEL_JOINTS, DRIVE_JOINTS, Occupant, add_occupant, base_com, chair_mass_properties,
    check_usd, floor_material, rear_wheel_inertia, static_wheel_loads, staxi_cfg,
)
from wheelmo_sim.staxi_geometry import staxi_geometry  # noqa: E402

GEO = staxi_geometry()
R = GEO.rear_wheel_radius
HALF_TRACK = GEO.track / 2.0
CONTROL_HZ = 120     # path controller and logging rate (the motors run every physics step)
SETTLE_S = 0.6       # standing still before the test starts
STOP_S = 1.0         # standing still after it ends


def wrap(a):
    return (a + np.pi) % (2.0 * np.pi) - np.pi


def wheel_speeds(v: float, w: float) -> tuple[float, float]:
    """(left, right) wheel speeds [rad/s] for forward speed ``v`` [m/s] and yaw rate ``w`` [rad/s]."""
    return (v - w * HALF_TRACK) / R, (v + w * HALF_TRACK) / R


def arc_radius(k: float) -> float:
    """Path radius of the axle midpoint when the inner wheel turns at ``k`` x the outer wheel's speed."""
    return HALF_TRACK * (1.0 + k) / (1.0 - k)


# ------------------------------------------------------------------------------------------------------
# Test drivers: wheel-speed targets from the chair's state, one row per environment
# ------------------------------------------------------------------------------------------------------


class Spin:
    """Equal and opposite wheel speeds (turning left) for two full turns, then stop."""

    turns = 2.0

    def __init__(self, n):
        self.n = n
        self.start_yaw = None
        self.state = ["spin"] * n
        self.segment = np.zeros(n, dtype=int)

    def __call__(self, t, s):
        if self.start_yaw is None:
            self.start_yaw = s["yaw"].copy()
        out = np.zeros((self.n, 2))
        w_max = args_cli.speed / HALF_TRACK
        alpha = 0.8 * args_cli.accel / HALF_TRACK  # yaw deceleration the motor ramp allows (with margin)
        for i in range(self.n):
            left = self.turns * 2 * np.pi - (s["yaw"][i] - self.start_yaw[i])
            if self.state[i] == "spin" and left <= 0.003:
                self.state[i] = "done"
            if self.state[i] == "spin":
                out[i] = wheel_speeds(0.0, min(w_max, math.sqrt(2.0 * alpha * left)))
        return out

    @property
    def finished(self):
        return all(st == "done" for st in self.state)


class Sweep:
    """Each environment drives circles at its own inner/outer wheel ratio (turning left) until it has turned
    360 deg plus 45 deg of run-in, then stops."""

    total = np.radians(405.0)

    def __init__(self, ratios):
        self.ratios = np.asarray(ratios, dtype=float)
        self.n = len(ratios)
        self.start_yaw = None
        self.state = ["turn"] * self.n
        self.segment = np.zeros(self.n, dtype=int)

    def __call__(self, t, s):
        if self.start_yaw is None:
            self.start_yaw = s["yaw"].copy()
        out = np.zeros((self.n, 2))
        for i, k in enumerate(self.ratios):
            if self.state[i] == "turn" and s["yaw"][i] - self.start_yaw[i] >= self.total:
                self.state[i] = "done"
            if self.state[i] == "turn":
                out[i] = (k * args_cli.speed / R, args_cli.speed / R)
        return out

    @property
    def finished(self):
        return all(st == "done" for st in self.state)


class Square:
    """Drive a square (left turns), starting at the origin heading +x, then half a side plus 0.5 m past the start. Corners are taken
    at each environment's ratio: -1 = brake to a stop on the corner and spin 90 deg; otherwise roll an arc at that
    inner/outer ratio, starting it one arc radius before the corner so the arc meets both sides.

    ``segment`` is the corner each logged sample belongs to: from halfway along the side before it to halfway along
    the side after it (-1 outside).
    """

    # straight-line holding: yaw rate per rad of heading error / per m off the line, limit [rad/s]. Critically
    # damped at 0.4 m/s (s^2 + 4 s + 4: settles in ~1 s), so the line after a corner is regained quickly.
    K_HEADING, K_CROSS, W_MAX = 4.0, 10.0, 0.8

    def __init__(self, ratios, side):
        self.ratios = np.asarray(ratios, dtype=float)
        self.n, self.side = len(ratios), side
        corners = [(0, 0), (side, 0), (side, side), (0, side), (0, 0)]
        self.starts = np.array(corners[:4] + [(0, 0)], dtype=float)  # line start of side i
        self.lengths = [side] * 4 + [side / 2 + 0.5]  # run-out: the 4th corner is measured like the others
        self.state = ["straight"] * self.n
        self.leg = np.zeros(self.n, dtype=int)
        self.segment = np.full(self.n, -1)

    def _line(self, i, s):
        leg = self.leg[i]
        h = leg * np.pi / 2
        d = np.array([math.cos(h), math.sin(h)])
        rel = np.array([s["x"][i], s["y"][i]]) - self.starts[leg]
        along = float(rel @ d)
        cross = float(d[0] * rel[1] - d[1] * rel[0])  # left of the line is positive
        return leg, h, along, cross

    def __call__(self, t, s):
        out = np.zeros((self.n, 2))
        v, a = args_cli.speed, args_cli.accel
        for i, k in enumerate(self.ratios):
            leg, h, along, cross = self._line(i, s)
            length, last = self.lengths[leg], leg == 4
            # corner bookkeeping for the corridor-width measurement
            half = 0.5 * self.side
            if self.state[i] == "straight" and along >= half and leg < 4:
                self.segment[i] = leg
            elif self.state[i] == "straight" and along >= half and leg == 4:
                self.segment[i] = -1
            if self.state[i] == "straight":
                rad = 0.0 if (k <= -1.0 or last) else arc_radius(k)
                stop = k <= -1.0 or last
                if stop:
                    speed = min(v, math.sqrt(2.0 * 0.8 * a * max(length - along, 0.0)))
                    arrived = length - along < 0.004 or (speed < 0.03 and abs(s["v"][i]) < 0.01)
                else:
                    speed, arrived = v, along >= length - rad
                yaw_err = wrap(s["yaw"][i] - h)
                w = float(np.clip(-self.K_HEADING * yaw_err - self.K_CROSS * cross, -self.W_MAX, self.W_MAX))
                out[i] = wheel_speeds(speed, w * min(1.0, speed / max(v, 1e-6)) if stop else w)
                if arrived:
                    self.state[i] = "done" if last else ("spin" if k <= -1.0 else "arc")
            if self.state[i] == "spin":
                left = wrap((leg + 1) * np.pi / 2 - s["yaw"][i])
                alpha = 0.8 * a / HALF_TRACK
                w = math.copysign(min(v / HALF_TRACK, math.sqrt(2.0 * alpha * abs(left))), left)
                out[i] = wheel_speeds(0.0, w)
                if abs(left) < np.radians(0.5):  # the straight-line holding trims what's left
                    self.state[i], self.leg[i] = "straight", leg + 1
            elif self.state[i] == "arc":
                left = wrap((leg + 1) * np.pi / 2 - s["yaw"][i])
                w_turn = v * (1.0 - k) / GEO.track
                lead = 0.5 * w_turn * v * (1.0 - k) / a  # yaw still gained while the inner wheel speeds back up
                out[i] = (k * v / R, v / R)
                if left <= lead:
                    self.state[i], self.leg[i] = "straight", leg + 1
        return out

    @property
    def finished(self):
        return all(st == "done" for st in self.state)


# ------------------------------------------------------------------------------------------------------
# Simulation
# ------------------------------------------------------------------------------------------------------


def variants() -> list[dict]:
    loads = {"both": ("empty", "occupied"), "empty": ("empty",), "occupied": ("occupied",)}[args_cli.load]
    if args_cli.test == "spin":
        return [dict(load=ld, ratio=-1.0) for ld in loads]
    ratios = args_cli.ratios or (SWEEP_RATIOS if args_cli.test == "sweep" else SQUARE_RATIOS)
    return [dict(load=ld, ratio=float(k)) for ld in loads for k in ratios]


def make_driver(var):
    ratios = [v["ratio"] for v in var]
    if args_cli.test == "spin":
        return Spin(len(var))
    if args_cli.test == "sweep":
        return Sweep(ratios)
    return Square(ratios, args_cli.side)


def scene_cfg(n: int, spacing: float, motor: MotorCfg):
    cfg = InteractiveSceneCfg(num_envs=n, env_spacing=spacing)
    cfg.floor = AssetBaseCfg(prim_path="/World/floor",
                             spawn=sim_utils.GroundPlaneCfg(physics_material=floor_material(args_cli.mu, args_cli.mu_static)))
    cfg.dome_light = AssetBaseCfg(prim_path="/World/LightDome", spawn=sim_utils.DomeLightCfg(intensity=1500.0))
    cfg.sun = AssetBaseCfg(prim_path="/World/LightSun", spawn=sim_utils.DistantLightCfg(intensity=2500.0, angle=1.0))
    cfg.chair = staxi_cfg(tyre_friction=args_cli.mu, tyre_static_friction=args_cli.mu_static, motor=motor)
    return cfg


def rot(v: torch.Tensor, ang: torch.Tensor) -> torch.Tensor:
    """Rotate 2-D vectors ``v`` (..., 2) by ``ang`` (broadcast to v[..., 0]) [rad]."""
    c, s = torch.cos(ang), torch.sin(ang)
    return torch.stack([c * v[..., 0] - s * v[..., 1], s * v[..., 0] + c * v[..., 1]], -1)


def perp(v: torch.Tensor) -> torch.Tensor:
    """``v`` turned 90 deg left: z x v."""
    return torch.stack([-v[..., 1], v[..., 0]], -1)


def yaw_of(q: torch.Tensor) -> torch.Tensor:
    """Yaw [rad] from xyzw quaternions (N, 4)."""
    x, y, z, w = q.unbind(-1)
    return torch.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def main():
    check_usd()
    var = variants()
    n = len(var)
    spacing = {"spin": 3.0, "sweep": 7.0, "square": args_cli.side + 3.0}[args_cli.test]
    motor = MotorCfg(torque_limit=args_cli.torque, accel_limit=args_cli.accel)
    hz = args_cli.physics_hz
    sim_cfg = sim_utils.SimulationCfg(device=args_cli.device, dt=1.0 / hz, physics=NewtonCfg())
    with launch_simulation(sim_cfg, args_cli):
        solver = getattr(sim_cfg.physics, "solver_cfg", None)  # the launcher swapped in the --physics preset
        if solver is not None and hasattr(solver, "impratio"):
            solver.cone, solver.impratio = args_cli.cone, args_cli.impratio
        sim = SimulationContext(sim_cfg)
        scene = instantiate(scene_cfg(n, spacing, motor))
        chair = scene["chair"]
        origins = scene.env_origins
        span = origins[:, :2].max(0).values - origins[:, :2].min(0).values
        c = (origins[:, :2].max(0).values + origins[:, :2].min(0).values) / 2
        extent = max(float(span.max()) + spacing, 4.0)
        sim.set_camera_view([float(c[0]) - 0.3 * extent, float(c[1]) - 0.6 * extent, 0.8 * extent],
                            [float(c[0]), float(c[1]), 0.0])
        sim.reset()
        dev = sim.device
        dt = sim.get_physics_dt()

        occupied = [i for i, v in enumerate(var) if v["load"] == "occupied"]
        occupant = Occupant(mass=args_cli.occupant_mass)
        add_occupant(chair, occupant, occupied)

        drive_ids = chair.find_joints(DRIVE_JOINTS, preserve_order=True)[0]
        caster_ids = chair.find_joints(CASTER_WHEEL_JOINTS, preserve_order=True)[0]
        swivel_ids = chair.find_joints(CASTER_SWIVEL_JOINTS, preserve_order=True)[0]

        # static wheel loads per environment, for rolling resistance and the report
        loads = []
        for i in range(n):
            mass, com = chair_mass_properties(occupant if i in occupied else None)
            ld = static_wheel_loads(mass, com)
            loads.append(dict(mass=mass, com=com.tolist(), **ld))
            var[i].update(mass=round(mass, 2), com=[round(x, 4) for x in com.tolist()],
                          rear_load=round(ld["rear"], 1), caster_load=round(ld["caster"], 1))
        rear_load = torch.tensor([[ld["rear"]] * 2 for ld in loads], device=dev)
        caster_load = torch.tensor([[ld["caster"]] * 2 for ld in loads], device=dev)
        for i, v in enumerate(var):
            print(f"[INFO] env {i}: {v['load']:8s} ratio {v['ratio']:+.2f}  mass {v['mass']:.1f} kg  "
                  f"CoM x {v['com'][0]:.3f} z {v['com'][2]:.3f} m  load per rear wheel {v['rear_load']:.0f} N, "
                  f"per caster {v['caster_load']:.0f} N")

        # chair-frame points for the hub velocities (computed here: Newton's body_link_lin_vel_w and
        # projected_gravity_b accessors crash the GPU after a few seconds in this setup, see README)
        # root_lin_vel_w is the velocity of base_link's own centre of mass
        com_b = torch.tensor(np.stack([base_com(occupant if i in occupied else None)[:2] for i in range(n)]),
                             dtype=torch.float32, device=dev)  # (n, 2)
        rear_b = torch.tensor(GEO.rear_wheels[:, :2], dtype=torch.float32, device=dev)          # (2, 2)
        swivel_b = torch.tensor(GEO.caster_swivels[:, :2], dtype=torch.float32, device=dev)     # (2, 2)
        axle_b = torch.tensor(GEO.caster_axle[:2], dtype=torch.float32, device=dev)             # (2,)

        ctrl = WheelSpeedController(motor, n, 2, dt, R, rear_wheel_inertia(), dev)
        print(f"[INFO] mu {args_cli.mu}, {hz} Hz physics, motor kp {ctrl.kp:.2f} N·m·s/rad, ki {ctrl.ki:.1f} N·m/rad")
        driver = make_driver(var)
        decim = max(1, round(hz / CONTROL_HZ))
        target = torch.zeros(n, 2, device=dev)
        peak_torque = torch.zeros(n, 2, device=dev)
        rows, step = [], 0
        yaw_unwrapped = None
        prev_yaw = None
        t_end = None
        started = False
        realtime = bool(args_cli.visualizer) and not args_cli.fast
        wall0 = time.perf_counter()
        last_draw = 0.0
        max_t = {"spin": 40.0, "sweep": 90.0, "square": 200.0}[args_cli.test]

        while sim.is_running():
            t = step * dt
            if step % decim == 0:
                d = chair.data
                pos = d.root_pos_w.torch - origins
                quat = d.root_quat_w.torch
                yaw = yaw_of(quat)
                if yaw_unwrapped is None:
                    yaw_unwrapped, prev_yaw = yaw.clone(), yaw.clone()
                dyaw = torch.remainder(yaw - prev_yaw + math.pi, 2 * math.pi) - math.pi
                yaw_unwrapped, prev_yaw = yaw_unwrapped + dyaw, yaw
                fwd = torch.stack([torch.cos(yaw), torch.sin(yaw)], -1)          # (n, 2)
                left = torch.stack([-torch.sin(yaw), torch.cos(yaw)], -1)
                lin_w = d.root_lin_vel_w.torch[:, :2]
                v_fwd = (lin_w * fwd).sum(-1)
                wz = d.root_ang_vel_w.torch[:, 2]
                w_wheel = d.joint_vel.torch[:, drive_ids]
                # point velocities in the floor plane: v = v_com + wz x r (the chair stays level)
                yaw_c = yaw[:, None]
                # rear tyres: rolling slip = tyre surface speed - hub ground speed; side slip = hub speed sideways
                hub = lin_w[:, None] + wz[:, None, None] * perp(rot(rear_b[None] - com_b[:, None], yaw_c))
                slip = w_wheel * R - (hub * fwd[:, None]).sum(-1)
                side = (hub * left[:, None]).sum(-1)
                # casters: sideways scrub along the caster axle; the wheel centre also swings about the swivel
                swivel = d.joint_pos.torch[:, swivel_ids]
                swivel_rate = d.joint_vel.torch[:, swivel_ids]
                offset_b = rot(axle_b.expand(n, 2, 2), swivel)                     # swivel axis -> wheel centre
                c_hub = (lin_w[:, None] + wz[:, None, None] * perp(rot(swivel_b[None] + offset_b - com_b[:, None], yaw_c))
                         + swivel_rate[..., None] * perp(rot(offset_b, yaw_c)))
                ang = yaw_c + swivel
                axle = torch.stack([-torch.sin(ang), torch.cos(ang)], -1)
                scrub = (c_hub * axle).sum(-1)
                qx, qy = quat[:, 0], quat[:, 1]
                tilt = torch.rad2deg(torch.acos(torch.clamp(1 - 2 * (qx * qx + qy * qy), -1, 1)))
                rows.append(torch.cat([
                    torch.full((n, 1), t, device=dev), pos[:, :2], yaw_unwrapped[:, None], v_fwd[:, None], wz[:, None],
                    w_wheel, ctrl.command, ctrl.torque, slip, side, swivel, scrub, tilt[:, None],
                    torch.as_tensor(driver.segment, device=dev, dtype=torch.float32)[:, None],
                ], 1))

                if t >= SETTLE_S:
                    if not started:
                        started, t0 = True, t
                        print(f"[INFO] {args_cli.test}: start")
                    state = dict(x=pos[:, 0].cpu().numpy(), y=pos[:, 1].cpu().numpy(),
                                 yaw=yaw_unwrapped.cpu().numpy().astype(float), v=v_fwd.cpu().numpy(),
                                 wz=wz.cpu().numpy())
                    target = torch.tensor(driver(t - t0, state), dtype=torch.float32, device=dev)
                    if driver.finished and t_end is None:
                        t_end = t
                    if step % (decim * CONTROL_HZ) == 0:
                        print(f"[t={t:5.1f}s wall {time.perf_counter() - wall0:5.1f}s step {step}] " + "  ".join(
                            f"{i}:{getattr(driver, 'state', ['-'] * n)[i][:4]} x{state['x'][i]:+.2f} y{state['y'][i]:+.2f} "
                            f"yaw{math.degrees(state['yaw'][i]):+5.0f}" for i in range(min(n, 4))))
                if (t_end is not None and t >= t_end + STOP_S) or t > max_t:
                    if t > max_t:
                        print(f"[WARN] stopped at the {max_t:.0f} s time limit")
                    break

            w = chair.data.joint_vel.torch[:, drive_ids]
            tau = ctrl(target, w)
            peak_torque = torch.maximum(peak_torque, tau.abs())
            drag = rolling_resistance(w, rear_load, R, args_cli.crr)
            chair.actuators.target_command.set_effort_index(value=tau + drag, joint_ids=drive_ids)
            wc = chair.data.joint_vel.torch[:, caster_ids]
            chair.actuators.target_command.set_effort_index(
                value=rolling_resistance(wc, caster_load, GEO.caster_wheel_radius, args_cli.crr), joint_ids=caster_ids)
            scene.write_data_to_sim()
            sim.step(render=False)
            # redraw after every 50 ms of physics (wall clock): a frame costs ~40 ms in the WSL window, so drawing
            # more often would leave little time for the physics
            if args_cli.visualizer and time.perf_counter() - last_draw >= 0.05:
                sim.render()
                last_draw = time.perf_counter()
                if realtime:
                    ahead = t - (time.perf_counter() - wall0)
                    if ahead > 0:
                        time.sleep(ahead)
            scene.update(dt)
            step += 1

        log = torch.stack(rows, 1).cpu().numpy()  # (n, samples, columns)
        wall = time.perf_counter() - wall0
        print(f"[INFO] simulated {t:.1f} s in {wall:.1f} s")
        save(var, log, peak_torque.cpu().numpy(), occupant)


COLUMNS = ["t", "x", "y", "yaw", "v", "wz", "w_l", "w_r", "cmd_l", "cmd_r", "tau_l", "tau_r", "slip_l", "slip_r",
           "side_l", "side_r", "swivel_l", "swivel_r", "scrub_l", "scrub_r", "tilt", "segment"]


def save(var, log, peak_torque, occupant):
    """Time series to outputs/, then the analysis (report.py) writes the summary and plots to results/."""
    out_dir = HERE / "outputs"
    out_dir.mkdir(exist_ok=True)
    tag = f"{args_cli.test}_mu{args_cli.mu:.2f}"
    if args_cli.mu_static is not None:
        tag += f"_static{args_cli.mu_static:.2f}"
    if args_cli.physics != "newton_mjwarp":
        tag += f"_{args_cli.physics}"
    meta = dict(test=args_cli.test, mu=args_cli.mu, mu_static=args_cli.mu_static, speed=args_cli.speed, accel=args_cli.accel, torque=args_cli.torque,
                crr=args_cli.crr, side=args_cli.side, physics_hz=args_cli.physics_hz, physics=args_cli.physics,
                cone=args_cli.cone, impratio=args_cli.impratio,
                occupant=dict(mass=occupant.mass, com=list(occupant.com), size=list(occupant.size)),
                variants=var, peak_torque=peak_torque.tolist(), columns=COLUMNS)
    path = out_dir / f"{tag}.npz"
    np.savez_compressed(path, log=log, meta=json.dumps(meta))
    print(f"[INFO] time series: {path}")
    from report import analyse  # noqa: PLC0415 - experiments/tank_turn/report.py

    analyse(path, args_cli.results)


if __name__ == "__main__":
    sys.path.insert(0, str(HERE))
    main()
