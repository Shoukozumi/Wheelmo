"""Check the Livox Mid-360S twin in Isaac Lab 3.0, time it, and draw what it sees.

    cd Modeling/livox_mid360s
    uv run --project ../../Simulations python check_sensor.py                 # headless, about a minute
    uv run --project ../../Simulations python check_sensor.py --viz newton_gl # with a viewer window

The scene is a closed room, 10 x 8 x 3 m, with a box (moved during the test), a standing person (a cylinder)
and a 3 cm cube 6 cm from the sensor, inside its blind zone. Five copies of the sensor sit at the same point,
1.05 m above the floor, on a small kinematic mount 0.3 m below them (out of the rays' way):

    noisy      the default twin (noise on)
    upright    noise off; the geometry checks compare it with the room
    stream     noise off, streaming mode (1,000 rays per 5 ms physics step)
    inverted   noise off, upside down
    tilted     noise off, pitched 30 deg nose-down

Each check prints PASS or FAIL; the exit code is the number of failures. Pictures go to review/.
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

from isaaclab.app import add_launcher_args, launch_simulation

HERE = Path(__file__).resolve().parent
parser = argparse.ArgumentParser(description="Check the Livox Mid-360S twin.")
parser.add_argument("--review", type=Path, default=HERE / "review", help="where to write the pictures")
parser.add_argument("--seconds", type=float, default=1.0, help="how long to scan before the checks [s]")
add_launcher_args(parser)
args_cli = parser.parse_args()

import numpy as np  # noqa: E402
import torch  # noqa: E402

import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.assets import AssetBaseCfg, RigidObjectCfg  # noqa: E402
from isaaclab.scene import InteractiveScene, InteractiveSceneCfg  # noqa: E402
from isaaclab.utils import configclass  # noqa: E402
from isaaclab_newton.physics import MJWarpSolverCfg, NewtonCfg  # noqa: E402

sys.path.insert(0, str(HERE))
from livox_mid360s import pattern, specs  # noqa: E402
from livox_mid360s.isaac import LivoxMid360SCfg  # noqa: E402

PHYSICS_DT = 1.0 / 200.0
MOUNT_Z, SENSOR_ABOVE_MOUNT = 0.75, 0.30
SENSOR = np.array([0.0, 0.0, MOUNT_Z + SENSOR_ABOVE_MOUNT])
ROOM_X, ROOM_Y, ROOM_H, WALL = (-4.0, 6.0), (-4.0, 4.0), 3.0, 0.1
BOX_SIZE, BOX_X, BOX_X_MOVED = (0.5, 0.5, 1.0), 2.5, 3.5
PERSON_XY, PERSON_R, PERSON_H = (-1.5, 1.2), 0.2, 1.7
CUBE_SIZE, CUBE_DIST, CUBE_ELEV = 0.03, 0.06, 30.0  # toward +y
TILT_DEG = 30.0
FRAME_SENSORS = ("noisy", "upright", "inverted", "tilted")
GREY, WOOD, SKIN, RED = (0.7, 0.7, 0.72), (0.6, 0.45, 0.3), (0.8, 0.6, 0.5), (0.9, 0.1, 0.1)


@configclass
class LaunchCfg:
    sim: sim_utils.SimulationCfg = None
    scene: InteractiveSceneCfg = None


def static_box(name: str, center, size, color) -> AssetBaseCfg:
    return AssetBaseCfg(
        prim_path=f"{{ENV_REGEX_NS}}/{name}",
        spawn=sim_utils.CuboidCfg(size=tuple(size), collision_props=sim_utils.CollisionPropertiesCfg(),
                                  visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=color)),
        init_state=AssetBaseCfg.InitialStateCfg(pos=tuple(center)),
    )


def lidar(name: str, rot=(0.0, 0.0, 0.0, 1.0), **kwargs) -> LivoxMid360SCfg:
    # prim_path must be the rigid body itself: the stock sensor registers its Newton site on that body
    return LivoxMid360SCfg(prim_path="{ENV_REGEX_NS}/Mount",
                           offset=LivoxMid360SCfg.OffsetCfg(pos=(0.0, 0.0, SENSOR_ABOVE_MOUNT), rot=rot), **kwargs)


def make_scene_cfg() -> InteractiveSceneCfg:
    cfg = InteractiveSceneCfg(num_envs=1, env_spacing=20.0)
    cfg.ground = AssetBaseCfg(prim_path="/World/ground", spawn=sim_utils.GroundPlaneCfg())
    cfg.light = AssetBaseCfg(prim_path="/World/light", spawn=sim_utils.DomeLightCfg(intensity=2000.0))
    (x0, x1), (y0, y1), h, w = ROOM_X, ROOM_Y, ROOM_H, WALL
    cx, sx, sy = 0.5 * (x0 + x1), x1 - x0 + 2 * w, y1 - y0 + 2 * w
    cfg.wall_px = static_box("WallPX", (x1 + w / 2, 0, h / 2), (w, sy, h), GREY)
    cfg.wall_nx = static_box("WallNX", (x0 - w / 2, 0, h / 2), (w, sy, h), GREY)
    cfg.wall_py = static_box("WallPY", (cx, y1 + w / 2, h / 2), (sx, w, h), GREY)
    cfg.wall_ny = static_box("WallNY", (cx, y0 - w / 2, h / 2), (sx, w, h), GREY)
    cfg.ceiling = static_box("Ceiling", (cx, 0, h + w / 2), (sx, sy, w), GREY)
    e = math.radians(CUBE_ELEV)
    cfg.blind_cube = static_box("BlindCube", SENSOR + CUBE_DIST * np.array([0, math.cos(e), math.sin(e)]),
                                (CUBE_SIZE,) * 3, RED)
    cfg.person = AssetBaseCfg(
        prim_path="{ENV_REGEX_NS}/Person",
        spawn=sim_utils.CylinderCfg(radius=PERSON_R, height=PERSON_H, collision_props=sim_utils.CollisionPropertiesCfg(),
                                    visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=SKIN)),
        init_state=AssetBaseCfg.InitialStateCfg(pos=(*PERSON_XY, PERSON_H / 2)),
    )
    cfg.box = RigidObjectCfg(
        prim_path="{ENV_REGEX_NS}/Box",
        spawn=sim_utils.CuboidCfg(size=BOX_SIZE, rigid_props=sim_utils.RigidBodyPropertiesCfg(),
                                  mass_props=sim_utils.MassPropertiesCfg(mass=10.0),
                                  collision_props=sim_utils.CollisionPropertiesCfg(),
                                  visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=WOOD)),
        init_state=RigidObjectCfg.InitialStateCfg(pos=(BOX_X, 0.0, BOX_SIZE[2] / 2)),
    )
    cfg.mount = RigidObjectCfg(
        prim_path="{ENV_REGEX_NS}/Mount",
        spawn=sim_utils.CuboidCfg(size=(0.04, 0.04, 0.04),
                                  rigid_props=sim_utils.RigidBodyPropertiesCfg(kinematic_enabled=True),
                                  mass_props=sim_utils.MassPropertiesCfg(mass=0.5),
                                  collision_props=sim_utils.CollisionPropertiesCfg(collision_enabled=False),
                                  visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.1, 0.1, 0.1))),
        init_state=RigidObjectCfg.InitialStateCfg(pos=(0.0, 0.0, MOUNT_Z)),
    )
    half = math.radians(TILT_DEG) / 2
    cfg.noisy = lidar("noisy")
    cfg.upright = lidar("upright", noise=False, wrap_yaw_jitter=False)
    cfg.stream = lidar("stream", noise=False, wrap_yaw_jitter=False).streaming(PHYSICS_DT)
    cfg.inverted = lidar("inverted", rot=(1.0, 0.0, 0.0, 0.0), noise=False)
    cfg.tilted = lidar("tilted", rot=(0.0, math.sin(half), 0.0, math.cos(half)), noise=False)
    return cfg


# ------------------------------------------------------------------------------------------------------


def snapshot(sensor) -> dict[str, np.ndarray]:
    d = sensor.data
    out = {k: getattr(d, k).torch[0].detach().cpu().numpy().copy() for k in
           ("points_sensor", "ray_directions_sensor", "ray_distances", "true_distances", "hit_shape_ids", "ray_hits_w")}
    out["pattern_index"] = int(d.pattern_index.torch[0])
    out["pos_w"] = d.pos_w.torch[0].cpu().numpy().copy()
    out["cast_dirs"] = sensor.ray_directions.torch[0].detach().cpu().numpy().copy()
    return out


def cat(frames: list[dict], key: str) -> np.ndarray:
    return np.concatenate([f[key] for f in frames])


class Checks:
    def __init__(self):
        self.failures = 0

    def __call__(self, name: str, ok: bool, detail: str) -> None:
        self.failures += not ok
        print(f"[{'PASS' if ok else 'FAIL'}] {name}: {detail}", flush=True)


def main() -> int:
    sim_cfg = sim_utils.SimulationCfg(dt=PHYSICS_DT, device=args_cli.device,
                                      physics=NewtonCfg(solver_cfg=MJWarpSolverCfg(integrator="implicitfast")))
    scene_cfg = make_scene_cfg()
    with launch_simulation(LaunchCfg(sim=sim_cfg, scene=scene_cfg), args_cli):
        sim = sim_utils.SimulationContext(sim_cfg)
        scene = InteractiveScene(scene_cfg)
        sim.set_camera_view((-3.5, -5.0, 4.0), (1.0, 0.0, 0.8))
        sim.reset()
        return run(sim, scene)


def step(sim, scene) -> None:
    scene.write_data_to_sim()
    sim.step()
    scene.update(PHYSICS_DT)


def collect(sim, scene, seconds: float):
    """Step for ``seconds``; return each frame sensor's new frames and every streaming chunk."""
    frames = {k: [] for k in FRAME_SENSORS}
    chunks = []
    # Don't read .data before stepping: reading casts a pending frame, which would then go unrecorded.
    last = {k: None for k in FRAME_SENSORS}
    for _ in range(int(round(seconds / PHYSICS_DT))):
        step(sim, scene)
        for k in FRAME_SENSORS:
            idx = int(scene[k].data.pattern_index.torch[0])
            if idx != last[k]:
                frames[k].append(snapshot(scene[k]))
                last[k] = idx
        chunks.append(snapshot(scene["stream"]))
    return frames, chunks


def run(sim, scene) -> int:
    check = Checks()
    up = scene["upright"]
    labels, body_labels = up.shape_labels(), up.shape_body_labels()

    def shapes(regex: str) -> np.ndarray:
        import re  # noqa: PLC0415
        return np.array([i for i, s in enumerate(labels) if re.search(regex, s)], dtype=np.int64)

    walls_px, cube, box, person = shapes("WallPX"), shapes("BlindCube"), shapes("/Box"), shapes("Person")
    walls = shapes("Wall|Ceiling")
    print(f"[INFO] {len(labels)} Newton shapes; box shapes {box.tolist()} on body {[body_labels[i] for i in box]}")

    frames, chunks = collect(sim, scene, args_cli.seconds)
    tab = pattern.load()
    table_dirs = tab.directions()
    n_frame = specs.POINTS_PER_FRAME

    # ---- the pattern: replayed exactly, 20,000 rays per 0.1 s frame, consecutive chunks ----------------------
    f_up = frames["upright"]
    starts = [f["pattern_index"] for f in f_up]
    steps_ok = all((b - a) % len(tab) == n_frame for a, b in zip(starts, starts[1:]))
    want = table_dirs[(starts[0] + np.arange(n_frame * len(f_up))) % len(tab)]
    err = np.degrees(np.linalg.norm(cat(f_up, "ray_directions_sensor").astype(np.float64) - want, axis=1)).max()
    check("pattern replay", steps_ok and err < 1e-3 and len(f_up) >= 9,
          f"{len(f_up)} frames of {f_up[0]['ray_distances'].size} rays in {args_cli.seconds:.1f} s, each starting "
          f"{n_frame} pattern rows after the last; max direction error vs the pattern file {err:.1e} deg")
    el = np.degrees(np.arcsin(cat(f_up, "ray_directions_sensor")[:, 2]))
    p_lo, p_hi = tab.elevation_deg.min(), tab.elevation_deg.max()
    check("vertical FOV", p_lo - 0.01 <= el.min() < -7.0 and 52.0 < el.max() <= p_hi + 0.01,
          f"elevation {el.min():.2f} .. {el.max():.2f} deg in {args_cli.seconds:.1f} s (pattern file "
          f"{p_lo:.2f} .. {p_hi:.2f}; datasheet -7 .. +52)")

    # ---- streaming: 20 chunks of 1,000 rays = one frame ----------------------------------------------------
    c_idx = [c["pattern_index"] for c in chunks]
    c_ok = c_idx[0] == starts[0] and all((b - a) % len(tab) == 1000 for a, b in zip(c_idx, c_idx[1:]))
    s_err = np.abs(cat(chunks[:20], "ray_directions_sensor") - f_up[0]["ray_directions_sensor"]).max()
    check("streaming mode", c_ok and s_err < 1e-6,
          f"{len(chunks)} chunks of {chunks[0]['ray_distances'].size} rays, one per physics step; "
          f"the first 20 match the first frame (max diff {s_err:.1e})")

    # ---- geometry, noise off ---------------------------------------------------------------------------------
    f0 = f_up[0]
    on_px = np.isin(f0["hit_shape_ids"], walls_px) & np.isfinite(f0["ray_distances"])
    x_err = np.abs(f0["ray_hits_w"][on_px, 0] - ROOM_X[1]).max()
    same = np.array_equal(np.isfinite(f0["ray_distances"]), np.isfinite(f0["true_distances"]) &
                          (f0["true_distances"] >= specs.BLIND_ZONE_M))
    check("range, noise off", x_err < 2e-3 and same,
          f"{on_px.sum()} hits on the far wall land {x_err * 1e3:.2f} mm or less from its face (x = {ROOM_X[1]} m)")

    in_cube = np.isin(cat(f_up, "hit_shape_ids"), cube)
    d_cube, t_cube = cat(f_up, "ray_distances")[in_cube], cat(f_up, "true_distances")[in_cube]
    near = np.isfinite(cat(f_up, "ray_distances")) & (cat(f_up, "ray_distances") < specs.BLIND_ZONE_M)
    check("blind zone", in_cube.sum() > 0 and np.all(~np.isfinite(d_cube)) and np.all(t_cube < 0.1) and not near.any(),
          f"{in_cube.sum()} rays stop on the cube {t_cube.min() * 100:.1f}-{t_cube.max() * 100:.1f} cm away and "
          f"return nothing; no point anywhere closer than {specs.BLIND_ZONE_M} m")

    # ---- noise ------------------------------------------------------------------------------------------------
    f_n = frames["noisy"]
    d, t = cat(f_n, "ray_distances"), cat(f_n, "true_distances")
    ok_ray = np.isfinite(d) & np.isfinite(t) & np.isin(cat(f_n, "hit_shape_ids"), walls)
    sigma = np.interp(t[ok_ray], *zip(*specs.RANGE_SIGMA_M))
    z = (d[ok_ray] - t[ok_ray]) / sigma
    z_core = z[np.abs(z) < 6]
    check("range noise", abs(z_core.std() - 1) < 0.05 and abs(z_core.mean()) < 0.02,
          f"(measured - true) / sigma(d) over {z_core.size} wall hits: mean {z_core.mean():+.3f}, std "
          f"{z_core.std():.3f} (want 0, 1); sigma {specs.RANGE_SIGMA_M[0][1] * 100:.0f} cm at 0.2 m .. "
          f"{specs.RANGE_SIGMA_M[1][1] * 100:.0f} cm at 10 m")
    chord = np.linalg.norm(cat(f_n, "cast_dirs").astype(np.float64) - cat(f_n, "ray_directions_sensor"), axis=1)
    angle = 2.0 * np.arcsin(np.clip(chord / 2.0, 0.0, 1.0))  # exact for unit vectors, precise for small angles
    per_axis = np.degrees(np.sqrt(np.mean(angle**2) / 2))
    check("angular noise", abs(per_axis - specs.ANGULAR_SIGMA_DEG) < 0.015,
          f"cast vs reported direction: {per_axis:.3f} deg per axis (spec < {specs.ANGULAR_SIGMA_DEG})")
    n_rays = d.size
    false = int(np.sum(z < -6)) + int(np.sum(np.isfinite(d) & ~np.isfinite(t)))
    expect = specs.FALSE_ALARM_RATE * n_rays
    check("false returns", 0.25 * expect <= false <= 2.5 * expect,
          f"{false} spurious points in {n_rays} rays (expected about {expect:.0f} at {specs.FALSE_ALARM_RATE:.0e})")

    # ---- moving bodies are hit where they are now ----------------------------------------------------------
    def box_front(frame) -> float:
        on = np.isin(frame["hit_shape_ids"], box) & np.isfinite(frame["ray_distances"])
        return float(frame["ray_hits_w"][on, 0].min()) if on.any() else math.nan

    before = box_front(f_up[-1])
    rigid = scene["box"]
    pose = rigid.data.root_pose_w.torch.clone() if hasattr(rigid.data, "root_pose_w") else None
    if pose is None:
        pose = torch.cat([rigid.data.root_pos_w.torch, rigid.data.root_quat_w.torch], -1).clone()
    pose[:, 0] += BOX_X_MOVED - BOX_X
    env_ids = torch.arange(scene.num_envs, device=sim.device)
    rigid.write_root_pose_to_sim_index(root_pose=pose, env_ids=env_ids)
    moved, _ = collect(sim, scene, 0.25)
    after = box_front(moved["upright"][-1])
    check("moving body", abs(before - (BOX_X - 0.25)) < 0.01 and abs(after - (BOX_X_MOVED - 0.25)) < 0.01,
          f"box front face seen at x = {before:.3f} m, then at {after:.3f} m after moving it 1 m")
    check("which body blocked the ray", all("Box" in body_labels[i] for i in box) and len(box) > 0,
          f"box shapes belong to body {sorted({body_labels[i] for i in box})}")

    # ---- mount orientation: where the floor first shows up --------------------------------------------------
    floor_rows = []
    # the pattern's own edges: its lowest and highest rays, and its lowest ray toward +X (the tilted mount's
    # steepest-down direction)
    fov = (p_lo, p_hi)
    fov_x = (pattern.lowest_toward(tab, 0.0, percentile=0.0), p_hi)
    for name, kw in (("upright", {"fov_deg": fov}), ("inverted", {"inverted": True, "fov_deg": fov}),
                     ("tilted", {"pitch_deg": TILT_DEG, "fov_deg": fov_x})):
        pts = cat(frames[name], "ray_hits_w")
        fin = np.isfinite(pts).all(1)
        on_floor = fin & (pts[:, 2] < 0.005)
        r = np.hypot(pts[on_floor, 0] - SENSOR[0], pts[on_floor, 1] - SENSOR[1])
        nearest = float(r.min()) if r.size else math.inf
        expect = specs.floor_visible_from(SENSOR[2], **kw)
        floor_rows.append((name, nearest, expect, int(on_floor.sum())))
        far_corner = math.hypot(ROOM_X[1], ROOM_Y[1])
        ok = r.size == 0 if expect > far_corner else (expect * 0.97 < nearest < expect * 1.1)
        check(f"floor, {name}", ok, f"nearest floor point {nearest:.2f} m away (geometry says "
              f"{expect:.2f} m), {on_floor.sum()} floor points in {args_cli.seconds:.1f} s")

    # ---- per-environment mounts: raise the upright sensor 0.25 m with set_mounts, check it casts from there -----
    s = scene["upright"]
    z0 = float(s.data.pos_w.torch[0, 2])
    s.set_mounts([[0.0, 0.0, SENSOR_ABOVE_MOUNT + 0.25]], [[0.0, 0.0, 0.0, 1.0]])
    for _ in range(int(round(0.1 / PHYSICS_DT)) + 1):
        step(sim, scene)
    pos = s.data.pos_w.torch[0]
    d = s.data.ray_distances.torch[0]
    fin = torch.isfinite(d)
    span = (s.data.ray_hits_w.torch[0][fin] - pos).norm(dim=-1)
    z1 = float(pos[2])
    s.set_mounts([[0.0, 0.0, SENSOR_ABOVE_MOUNT]], [[0.0, 0.0, 0.0, 1.0]])
    check("per-environment mount", abs(z1 - z0 - 0.25) < 1e-4 and bool(torch.allclose(span, d[fin], atol=1e-3)),
          f"set_mounts raised the sensor {z1 - z0:.3f} m (asked 0.250); its {int(fin.sum())} hits are cast from there")

    # ---- speed ---------------------------------------------------------------------------------------------
    timing = {}
    for name, dt_upd, n in (("upright", 0.1, 50), ("noisy", 0.1, 50), ("stream", PHYSICS_DT, 200)):
        s = scene[name]
        torch.cuda.synchronize()
        t0 = time.perf_counter()
        for _ in range(n):
            s.update(dt_upd, force_recompute=True)
        torch.cuda.synchronize()
        timing[name] = (time.perf_counter() - t0) / n * 1e3
    print(f"[INFO] time per update: frame (20,000 rays) {timing['upright']:.2f} ms noise off, "
          f"{timing['noisy']:.2f} ms noise on; streaming (1,000 rays) {timing['stream']:.3f} ms "
          f"= {timing['stream'] * 200 / 1e3 * 100:.1f} % of real time at 200 Hz")

    args_cli.review.mkdir(parents=True, exist_ok=True)
    draw_room(frames, floor_rows, args_cli.review / "02_room_check.png")
    draw_shadow_mask(f_up[:5], labels, args_cli.review / "03_what_blocks_each_ray.png")
    print(f"[INFO] {check.failures} check(s) failed")
    return check.failures


# ------------------------------------------------------------------------------------------------------
# pictures
# ------------------------------------------------------------------------------------------------------


def draw_room(frames, floor_rows, path: Path) -> None:
    import matplotlib  # noqa: PLC0415

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt  # noqa: PLC0415
    from matplotlib.patches import Circle, Rectangle  # noqa: PLC0415

    titles = {"upright": "Upright", "inverted": "Upside down", "tilted": f"Tilted {TILT_DEG:.0f} deg nose-down (+x)"}
    fig, axes = plt.subplots(1, 3, figsize=(18, 6.4), constrained_layout=True)
    for ax, (name, nearest, expect, n_floor) in zip(axes, floor_rows):
        pts = cat(frames[name], "ray_hits_w")
        pts = pts[np.isfinite(pts).all(1)]
        order = np.argsort(pts[:, 2])
        sc = ax.scatter(pts[order, 0], pts[order, 1], c=pts[order, 2], s=0.3, cmap="viridis", vmin=0, vmax=ROOM_H)
        ax.add_patch(Rectangle((ROOM_X[0], ROOM_Y[0]), ROOM_X[1] - ROOM_X[0], ROOM_Y[1] - ROOM_Y[0], fill=False, lw=1))
        if math.isfinite(expect):
            ax.add_patch(Circle(SENSOR[:2], expect, fill=False, ls="--", color="tab:red", lw=1.2))
        ax.plot(*SENSOR[:2], "r+", ms=12)
        floor_txt = f"floor from {nearest:.2f} m" if math.isfinite(nearest) else f"no floor within the room (from {expect:.1f} m)"
        ax.set_title(f"{titles[name]}, 1.05 m high: {floor_txt}\n{n_floor} floor points in 1 s (red dashes: "
                     "where geometry says the floor starts)", fontsize=10)
        ax.set_aspect("equal")
        ax.set_xlim(ROOM_X[0] - 0.3, ROOM_X[1] + 0.3)
        ax.set_ylim(ROOM_Y[0] - 0.3, ROOM_Y[1] + 0.3)
        ax.set_xlabel("x [m]")
    axes[0].set_ylabel("y [m]")
    fig.colorbar(sc, ax=axes, shrink=0.8, label="height of the point [m]")
    fig.suptitle("Mid-360S twin in a 10 x 8 x 3 m room, 1 s of points seen from above (box at x 3.5, person at "
                 "(-1.5, 1.2))", fontsize=12)
    fig.savefig(path, dpi=110)
    plt.close(fig)
    print(f"[INFO] wrote {path}")


def draw_shadow_mask(frames, labels, path: Path) -> None:
    import matplotlib  # noqa: PLC0415

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt  # noqa: PLC0415

    dirs, ids = cat(frames, "ray_directions_sensor"), cat(frames, "hit_shape_ids")
    az = np.degrees(np.arctan2(dirs[:, 1], dirs[:, 0]))
    el = np.degrees(np.arcsin(dirs[:, 2]))
    names = np.array(["nothing" if i < 0 else labels[i] for i in ids])
    groups = [("walls and ceiling", r"Wall|Ceiling", "0.8"), ("floor", r"ground|Ground", "tab:green"),
              ("box", r"/Box", "tab:brown"), ("person", r"Person", "tab:orange"),
              ("cube in the blind zone (blocks, returns nothing)", r"BlindCube", "tab:red")]
    fig, ax = plt.subplots(figsize=(14, 4.6), constrained_layout=True)
    import re  # noqa: PLC0415
    for label, rx, color in groups:
        m = np.array([bool(re.search(rx, s)) for s in names])
        ax.scatter(az[m], el[m], s=0.4, c=color, label=f"{label} ({m.mean() * 100:.1f} %)")
    ax.set_xlim(180, -180)
    ax.set_ylim(-10, 55)
    ax.set_xlabel("azimuth in the sensor frame [deg] (+x = 0, +y = 90)")
    ax.set_ylabel("elevation [deg]")
    ax.set_title("What stopped each ray: 0.5 s of the upright sensor (this map, per body, is what the mounting "
                 "study scores)")
    ax.legend(loc="upper right", markerscale=12, fontsize=8)
    fig.savefig(path, dpi=110)
    plt.close(fig)
    print(f"[INFO] wrote {path}")


if __name__ == "__main__":
    sys.exit(main())
