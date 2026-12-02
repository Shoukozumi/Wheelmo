"""Does the Staxi hold the mannequin in place without a seatbelt? (Isaac Lab 3.0, Newton / MuJoCo-Warp)

    cd Modeling/occupant
    uv run --project ../../Simulations python check_on_chair.py                 # headless, about 2 minutes
    uv run --project ../../Simulations python check_on_chair.py --viz newton_gl # watch it
    uv run --project ../../Simulations python check_on_chair.py --viz newton_gl --scenario push --cruise 10 --follow

The mannequin is a free rigid body: no belt and no joint to the chair. It starts 4 mm above its seated pose and
drops onto the seat. Each scenario runs in its own environment, all at once. Everything settles for 2 s, then:

    settle only         nothing else happens
    push 0.54 m/s^2     an attendant pushes to 1 m/s and stops, at the largest acceleration measured for
                        attendant pushing
    stop 2.45 m/s^2     a hard stop (0.25 g)
    stop 4 / 6 m/s^2    harder than an attendant can stop; looking for where sliding starts
    turn                1 m/s on a 1 m radius (1 m/s^2 sideways)
    tilt back 8 deg     the chair is tipped back 8 deg (short of the anti-tip wheels), held 3 s and lowered
                        (as when mounting a curb; the script prints the handle force this would take)
    ramp 1:12 / 1:8     facing downhill, held still by the attendant (4.8 deg ADA ramp, 7.1 deg older ramps)
    ramp 1:12 up        facing uphill, held still

Two ways to support the body (--brace):
    feet   (default) the feet rest on the footplates. The mannequin is rigid, so its legs brace like a strut;
           a real person's knees bend, so this is optimistic.
    seat   no foot contact: only the seat and backrest hold the body. Pessimistic: real feet do help.
The truth lies between the two.

The ramps are modelled as a uniform slope force on every body (m g sin(slope)) with the chair on level ground,
which is the same thing to within cos(7 deg) = 0.99.

Measured: where the mannequin is relative to the chair (its frame), compared with where it settled. Pass: it
moves less than 20 mm and turns less than 3 deg in every realistic scenario. Writes
review/02_hold_test_<brace>.png and results/hold_test_<brace>.json.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
from pathlib import Path

from isaaclab.app import add_launcher_args, launch_simulation

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
parser = argparse.ArgumentParser(description="Staxi + mannequin hold-in-place test.")
parser.add_argument("--preset", default="obese_180cm_181kg", help="mannequin built by tools/build.py")
parser.add_argument("--brace", choices=("feet", "seat"), default="feet",
                    help="feet on the footplates (rigid legs: optimistic) or seat and backrest only (pessimistic)")
parser.add_argument("--friction", type=float, default=0.55,
                    help="clothing on the vinyl seat, backrest, armrests and footplates (research: 0.55-0.66)")
parser.add_argument("--physics_hz", type=int, default=480)
parser.add_argument("--impratio", type=float, default=100.0,
                    help="MuJoCo friction-to-normal stiffness ratio. At 10 (tank_turn) a seated body creeps ~0.4 mm/s under a steady load below the grip limit, which real friction does not; 100 stops it without changing when sliding starts")
parser.add_argument("--seconds", type=float, default=None,
                    help="simulated time (default: long enough for the push, cruise and stop, at least 16 s)")
parser.add_argument("--cruise", type=float, default=2.0, help="seconds at 1 m/s between speeding up and stopping")
parser.add_argument("--follow", action="store_true", help="the camera follows the first chair (then you can't drag it)")
parser.add_argument("--fast", action="store_true", help="don't slow down to real time when a viewer is open")
parser.add_argument("--scenario", action="append", default=None,
                    help="run only scenarios whose name contains this text (repeatable), e.g. --scenario push")
add_launcher_args(parser)
args_cli = parser.parse_args()

if "microsoft" in Path("/proc/version").read_text().lower():
    os.environ.setdefault("GALLIUM_DRIVER", "d3d12")
    os.environ.setdefault("MESA_D3D12_DEFAULT_ADAPTER_NAME", "NVIDIA")

import numpy as np  # noqa: E402
import torch  # noqa: E402
from isaaclab_newton.physics import NewtonCfg  # noqa: E402

import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.assets import AssetBaseCfg, RigidObjectCfg  # noqa: E402
from isaaclab.scene import InteractiveSceneCfg  # noqa: E402
from isaaclab.sim import SimulationContext  # noqa: E402
from isaaclab.utils import instantiate  # noqa: E402
from isaaclab.utils.math import quat_apply_inverse, quat_conjugate, quat_mul  # noqa: E402

sys.path.insert(0, str(REPO / "Simulations"))
from wheelmo_sim.staxi import check_usd, floor_material, staxi_cfg  # noqa: E402

G = 9.81
HANDLE = (-0.267, 0.0, 0.998)    # push-handle crossbar in the chair frame (Modeling/staxi/isaac_common.py)
T_SETTLE = 4.0
A_PUSH, V_PUSH = 0.54, 1.0
CRUISE = args_cli.cruise
if args_cli.seconds is None:   # settle + speed up + cruise + slowest stop + 3 s parked
    args_cli.seconds = max(16.0, T_SETTLE + 2 * V_PUSH / A_PUSH + CRUISE + 3.0)
TURN_R = 1.0
SCENARIOS = [
    dict(name="settle only", kind="none"),
    dict(name="push and stop 0.54 m/s^2", kind="stop", a_stop=0.54),
    dict(name="hard stop 2.45 m/s^2", kind="stop", a_stop=2.45),
    dict(name="stop 4 m/s^2", kind="stop", a_stop=4.0, extreme=True),
    dict(name="stop 6 m/s^2", kind="stop", a_stop=6.0, extreme=True),
    dict(name="stop 8 m/s^2", kind="stop", a_stop=8.0, extreme=True),
    dict(name="turn 1 m/s, 1 m radius", kind="turn"),
    dict(name="tilt back 8 deg, held, lowered", kind="tilt", deg=8.0),
    dict(name="ramp 1:12 down (4.8 deg), held", kind="ramp", deg=4.8),
    dict(name="ramp 1:8 down (7.1 deg), held", kind="ramp", deg=7.1),
    dict(name="ramp 1:12 up (4.8 deg), held", kind="ramp", deg=-4.8),
]
MAX_SLIDE_M, MAX_TURN_DEG = 0.020, 3.0


def scene_cfg(n: int, usd: Path) -> InteractiveSceneCfg:
    cfg = InteractiveSceneCfg(num_envs=n, env_spacing=6.0)
    cfg.floor = AssetBaseCfg(prim_path="/World/floor", spawn=sim_utils.GroundPlaneCfg(physics_material=floor_material(0.5)))
    cfg.dome_light = AssetBaseCfg(prim_path="/World/LightDome", spawn=sim_utils.DomeLightCfg(intensity=1500.0))
    cfg.sun = AssetBaseCfg(prim_path="/World/LightSun", spawn=sim_utils.DistantLightCfg(intensity=2500.0, angle=1.0))
    cfg.chair = staxi_cfg(tyre_friction=0.5, frame_friction=args_cli.friction)
    cfg.occupant = RigidObjectCfg(prim_path="{ENV_REGEX_NS}/Occupant", spawn=sim_utils.UsdFileCfg(usd_path=str(usd)),
                                  init_state=RigidObjectCfg.InitialStateCfg(pos=(0.0, 0.0, 0.004)))
    return cfg


def stop_profile(t: float, a_stop: float) -> tuple[float, float]:
    """(target speed, target acceleration) for push-cruise-stop, t from the end of settling."""
    t1 = V_PUSH / A_PUSH
    t2 = t1 + CRUISE
    t3 = t2 + V_PUSH / a_stop
    if t < 0:
        return 0.0, 0.0
    if t < t1:
        return A_PUSH * t, A_PUSH
    if t < t2:
        return V_PUSH, 0.0
    if t < t3:
        return V_PUSH - a_stop * (t - t2), -a_stop
    return 0.0, 0.0


def main() -> None:
    check_usd()
    out = HERE / "out"
    suffix = "" if args_cli.brace == "feet" else "_seat_only"
    usd, meta_path = out / f"{args_cli.preset}{suffix}.usda", out / f"{args_cli.preset}.json"
    if not usd.exists():
        raise SystemExit(f"{usd} is missing: run tools/build.py first")
    meta = json.loads(meta_path.read_text())
    if args_cli.scenario:
        keep = [s for s in SCENARIOS if any(k.lower() in s["name"].lower() for k in args_cli.scenario)]
        if not keep:
            raise SystemExit(f"no scenario matches {args_cli.scenario}; names: {[s['name'] for s in SCENARIOS]}")
        SCENARIOS[:] = keep
    n = len(SCENARIOS)
    sim_cfg = sim_utils.SimulationCfg(device=args_cli.device, dt=1.0 / args_cli.physics_hz, physics=NewtonCfg())
    with launch_simulation(sim_cfg, args_cli):
        solver = getattr(sim_cfg.physics, "solver_cfg", None)
        if solver is not None and hasattr(solver, "nconmax"):
            solver.nconmax, solver.njmax = 400, 3200   # a heavy body touching many chair parts: raise the budget
        if solver is not None and hasattr(solver, "impratio"):
            # elliptic friction cone and stiff friction (--impratio), so contacts do not creep below the grip limit
            solver.cone, solver.impratio = "elliptic", args_cli.impratio
        sim = SimulationContext(sim_cfg)
        scene = instantiate(scene_cfg(n, usd))
        origins = scene.env_origins
        c = origins[:, :2].mean(0)
        if n == 1:   # one chair: watch it from the side as it rolls ~3.7 m forward (+x)
            sim.set_camera_view([float(c[0]) + 1.8, float(c[1]) - 5.0, 1.8], [float(c[0]) + 1.8, float(c[1]), 0.7])
        else:
            sim.set_camera_view([float(c[0]) - 4.0, float(c[1]) - 9.0, 5.0], [float(c[0]), float(c[1]), 0.6])
        sim.reset()
        run(sim, scene, meta)


def run(sim, scene, meta) -> None:
    dev, dt = sim.device, sim.get_physics_dt()
    chair, occ = scene["chair"], scene["occupant"]
    n = scene.num_envs
    base = chair.find_bodies("base_link")[0][0]
    m_chair = float(chair.data.body_mass.torch[0].sum())
    m_occ = float(occ.data.body_mass.torch[0].sum())
    m_tot = m_chair + m_occ
    print(f"[INFO] chair {m_chair:.1f} kg + occupant {m_occ:.1f} kg; friction {args_cli.friction}; "
          f"brace: {args_cli.brace}")
    handle = (torch.tensor(HANDLE, device=dev) - chair.data.body_com_pos_b.torch[0, base]).view(1, 1, 3).expand(n, 1, 3)
    body_masses = chair.data.body_mass.torch.clone()               # (n, bodies)
    kinds = [s["kind"] for s in SCENARIOS]
    ramp_a = torch.tensor([G * math.sin(math.radians(s.get("deg", 0.0))) if s["kind"] == "ramp" else 0.0
                           for s in SCENARIOS], device=dev)
    rel_ref = None
    steps = int(round(args_cli.seconds / dt))
    log_every = max(1, int(round(0.02 / dt)))
    log = {k: [] for k in ("t", "dx", "dy", "dz", "dang", "speed", "pitch", "ax", "lat")}
    peak = {k: torch.zeros(n, device=dev) for k in ("ax", "lat", "pitch")}
    prev_v = torch.zeros(n, device=dev)
    realtime = bool(args_cli.visualizer) and not args_cli.fast
    import time  # noqa: PLC0415
    wall0 = time.perf_counter()

    def relative():
        pc, qc = chair.data.root_pos_w.torch, chair.data.root_quat_w.torch
        po, qo = occ.data.root_pos_w.torch, occ.data.root_quat_w.torch
        return quat_apply_inverse(qc, po - pc), quat_mul(quat_conjugate(qc), qo)

    for i in range(steps):
        t = i * dt
        ts = t - T_SETTLE
        v = chair.data.root_lin_vel_b.torch[:, 0]
        w = chair.data.root_ang_vel_b.torch[:, 2]
        g_b = chair.data.projected_gravity_b.torch
        pitch = torch.rad2deg(torch.asin(torch.clamp(-g_b[:, 0], -1, 1)))   # nose up = tilted back
        f = torch.zeros(n, 1, 3, device=dev)
        tq = torch.zeros(n, 1, 3, device=dev)
        for e, s in enumerate(SCENARIOS):
            k = s["kind"]
            if ts < 0 or k == "none":
                continue
            if k == "stop":
                vd, ad = stop_profile(ts, s["a_stop"])
                f[e, 0, 0] = m_tot * ad + 3.0 * m_tot * (vd - v[e])
            elif k == "turn":
                vd = min(V_PUSH, A_PUSH * ts)
                ad = A_PUSH if vd < V_PUSH else 0.0
                f[e, 0, 0] = m_tot * ad + 3.0 * m_tot * (vd - v[e])
                tq[e, 0, 2] = 400.0 * (vd / TURN_R - w[e])
            elif k == "tilt":
                # tip the chair back with a torque on its frame: up over 2 s, hold 3 s, down over 2 s
                th = s["deg"] * min(1.0, max(0.0, min(ts / 2.0, (7.0 - ts) / 2.0)))
                rate = -chair.data.root_ang_vel_b.torch[e, 1]           # nose-up rate
                tq[e, 0, 1] = -(20000.0 * math.radians(th - float(pitch[e])) - 3000.0 * float(rate))
                f[e, 0, 0] = -3.0 * m_tot * v[e]
            elif k == "ramp":
                f[e, 0, 0] = -m_tot * float(ramp_a[e]) - 3.0 * m_tot * v[e]   # the attendant holds the chair
        chair.permanent_wrench_composer.set_forces_and_torques_index(forces=f, torques=tq, positions=handle,
                                                                     body_ids=[base], is_global=False)
        if ts >= 0:  # slope force on every body of the ramp environments (world +x = downhill)
            fc = torch.zeros(n, body_masses.shape[1], 3, device=dev)
            fc[:, :, 0] = body_masses * ramp_a[:, None]
            chair.permanent_wrench_composer.add_forces_and_torques_index(forces=fc, is_global=True)
            fo = torch.zeros(n, 1, 3, device=dev)
            fo[:, 0, 0] = m_occ * ramp_a
            occ.permanent_wrench_composer.set_forces_and_torques_index(forces=fo, body_ids=[0], is_global=True)
        scene.write_data_to_sim()
        render = bool(args_cli.visualizer) and i % max(1, int(round(1 / (30 * dt)))) == 0
        if render and args_cli.follow:
            follow(sim, chair)
        sim.step(render=render)
        scene.update(dt)
        if realtime:
            lag = (i + 1) * dt - (time.perf_counter() - wall0)
            if lag > 0:
                time.sleep(lag)

        if rel_ref is None and t + dt >= T_SETTLE:
            rel_ref = relative()
            # handle force an attendant would need to lift the casters (moment about the rear axle)
            bm = chair.data.body_mass.torch[0]
            com_w = (bm[:, None] * chair.data.body_com_pos_w.torch[0]).sum(0) + m_occ * occ.data.body_com_pos_w.torch[0, 0]
            com_c = quat_apply_inverse(chair.data.root_quat_w.torch[:1], (com_w / m_tot - chair.data.root_pos_w.torch[0])[None])[0]
            f_tip = m_tot * G * float(com_c[0]) / (0.0005 - HANDLE[0])
            print(f"[INFO] chair + occupant centre of mass {float(com_c[0]):.3f} m ahead of the rear axle: lifting "
                  f"the casters takes {f_tip:.0f} N ({f_tip / G:.0f} kg) pushed down on the handle")
            vo =occ.data.root_lin_vel_w.torch - chair.data.root_lin_vel_w.torch
            print(f"[INFO] settled: occupant moving {vo.norm(dim=1).max():.4f} m/s relative to the chair; "
                  f"dropped {(-(rel_ref[0][:, 2]) * 1e3).mean():.1f} mm from its spawn pose")
        if rel_ref is not None and i % log_every == 0:
            p, q = relative()
            d = p - rel_ref[0]
            dq = quat_mul(quat_conjugate(rel_ref[1]), q)
            ang = torch.rad2deg(2 * torch.acos(torch.clamp(dq[:, 3].abs(), max=1.0)))
            v_new = chair.data.root_lin_vel_b.torch[:, 0]
            ax = (v_new - prev_v) / (log_every * dt)
            prev_v = v_new.clone()
            lat = (chair.data.root_lin_vel_b.torch[:, 0] * chair.data.root_ang_vel_b.torch[:, 2]).abs()
            peak["ax"] = torch.maximum(peak["ax"], ax.abs())
            peak["lat"] = torch.maximum(peak["lat"], lat)
            peak["pitch"] = torch.maximum(peak["pitch"], pitch)
            for key, val in (("dx", d[:, 0]), ("dy", d[:, 1]), ("dz", d[:, 2]), ("dang", ang), ("speed", v_new),
                             ("pitch", pitch), ("ax", ax), ("lat", lat)):
                log[key].append(val.cpu().numpy().copy())
            log["t"].append(t)
        if not sim.is_running():
            break
    report(log, peak)
    if args_cli.visualizer and sim.is_running():
        # keep the window open, chair parked, until it is closed
        print("[INFO] done: close the viewer window to exit")
        zero = torch.zeros(n, 1, 3, device=dev)
        chair.permanent_wrench_composer.set_forces_and_torques_index(forces=zero, torques=zero, body_ids=[base])
        occ.permanent_wrench_composer.set_forces_and_torques_index(forces=zero, torques=zero, body_ids=[0])
        frame = max(1, int(round(1 / (30 * dt))))
        while sim.is_running():
            t0 = time.perf_counter()
            for _ in range(frame):
                hold = (-3.0 * m_tot * chair.data.root_lin_vel_b.torch[:, 0]).view(n, 1, 1) * torch.tensor([1.0, 0, 0], device=dev)
                chair.permanent_wrench_composer.set_forces_and_torques_index(forces=hold, positions=handle,
                                                                             body_ids=[base], is_global=False)
                scene.write_data_to_sim()
                sim.step(render=False)
                scene.update(dt)
            if args_cli.follow:
                follow(sim, chair)
            sim.render()
            if not args_cli.fast:
                time.sleep(max(0.0, frame * dt - (time.perf_counter() - t0)))


def follow(sim, chair) -> None:
    """Point the camera at the first chair from its right-hand side."""
    p = chair.data.root_pos_w.torch[0].tolist()
    sim.set_camera_view([p[0] + 0.3, p[1] - 4.5, 1.8], [p[0] + 0.3, p[1], 0.7])


def report(log, peak) -> None:
    arr = {k: np.array(v) for k, v in log.items()}
    rows, fails = [], 0
    print(f"\n{'scenario':38s} {'peak decel/accel':>16s} {'sideways':>9s} {'tilt':>6s} {'fwd':>7s} {'side':>7s} "
          f"{'up':>7s} {'turn':>6s}")
    for e, s in enumerate(SCENARIOS):
        dx, dy, dz, da = (np.abs(arr[k][:, e]).max() for k in ("dx", "dy", "dz", "dang"))
        slide = float(np.sqrt(arr["dx"][:, e] ** 2 + arr["dy"][:, e] ** 2 + arr["dz"][:, e] ** 2).max())
        ok = slide < MAX_SLIDE_M and da < MAX_TURN_DEG
        extreme = s.get("extreme", False)
        fails += (not ok) and not extreme
        verdict = ("PASS" if ok else "FAIL") if not extreme else ("holds" if ok else "slides")
        print(f"{s['name']:38s} {float(peak['ax'][e]):13.2f} m/s2 {float(peak['lat'][e]):6.2f} m/s2 "
              f"{float(peak['pitch'][e]):5.1f}° {dx * 1e3:5.1f}mm {dy * 1e3:5.1f}mm {dz * 1e3:5.1f}mm {da:5.2f}° "
              f"{verdict}")
        rows.append(dict(name=s["name"], extreme=extreme, verdict=verdict, peak_accel=float(peak["ax"][e]),
                         peak_lateral=float(peak["lat"][e]), peak_pitch=float(peak["pitch"][e]),
                         max_fwd_mm=float(dx * 1e3), max_side_mm=float(dy * 1e3), max_up_mm=float(dz * 1e3),
                         max_slide_mm=slide * 1e3, max_turn_deg=float(da)))
    print(f"\n[INFO] {fails} realistic scenario(s) failed (limit {MAX_SLIDE_M * 1e3:.0f} mm, {MAX_TURN_DEG:.0f} deg)")
    if args_cli.scenario:  # a partial run: keep the full run's results and plot
        return
    (HERE / "results").mkdir(exist_ok=True)
    (HERE / "results" / f"hold_test_{args_cli.brace}.json").write_text(
        json.dumps(dict(friction=args_cli.friction, brace=args_cli.brace, scenarios=rows), indent=2))
    plot(arr)


def plot(arr) -> None:
    import matplotlib  # noqa: PLC0415

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt  # noqa: PLC0415

    t = arr["t"] - T_SETTLE
    fig, axes = plt.subplots(2, 1, figsize=(13, 8), sharex=True, constrained_layout=True)
    for e, s in enumerate(SCENARIOS):
        style = "--" if s.get("extreme") else "-"
        slide = np.sqrt(arr["dx"][:, e] ** 2 + arr["dy"][:, e] ** 2 + arr["dz"][:, e] ** 2) * 1e3
        axes[0].plot(t, slide, style, label=s["name"])
        axes[1].plot(t, arr["speed"][:, e], style, label=s["name"])
    axes[0].axhline(MAX_SLIDE_M * 1e3, color="k", lw=0.8, ls=":")
    axes[0].set_ylabel("mannequin movement on the seat [mm]")
    axes[0].set_yscale("symlog", linthresh=1.0)
    axes[0].legend(fontsize=8, ncol=2)
    support = "feet on the footplates (rigid legs)" if args_cli.brace == "feet" else "seat and backrest only"
    axes[0].set_title(f"Hold-in-place test: no seatbelt, friction {args_cli.friction}, held by {support} "
                      "(dotted: 20 mm pass limit)")
    axes[1].set_ylabel("chair speed [m/s]")
    axes[1].set_xlabel("time after settling [s]")
    (HERE / "review").mkdir(exist_ok=True)
    path = HERE / "review" / f"02_hold_test_{args_cli.brace}.png"
    fig.savefig(path, dpi=110)
    plt.close(fig)
    print(f"[INFO] wrote {path}")


if __name__ == "__main__":
    main()
