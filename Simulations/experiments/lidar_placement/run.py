"""LiDAR placement search: the Livox Mid-360S twin on a pole at the Staxi's push handle, ~4,300 candidate mounts.

    uv run python experiments/lidar_placement/run.py                    # occupant + empty chair, then the report
    uv run python experiments/lidar_placement/run.py --occupant yes     # one case
    uv run python experiments/lidar_placement/run.py --occupant yes --sites right --limit 512   # quick look

Every environment holds the same still scene (floor, Staxi, the 400 lb occupant) and carries a different candidate
mount (``LivoxMid360S.set_mounts``). Nothing moves, so physics isn't stepped: each 0.1 s update just casts the
next 20,000-ray frame of the recorded pattern from every candidate at once. A round = ``--seconds`` of frames for
``--envs`` candidates; ``scoring.Scorer`` turns them into floor-coverage and test-piece maps. Then the next round
re-mounts the same scene. Raw maps go to ``outputs/``; ``report.py`` turns them into ``results/``.
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
import time
from pathlib import Path

from isaaclab.app import add_launcher_args, launch_simulation

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))                       # Simulations/: wheelmo_sim
sys.path.insert(0, str(HERE))                                  # placement, scoring
sys.path.insert(0, str(HERE.parents[2] / "Modeling" / "livox_mid360s"))  # the twin

parser = argparse.ArgumentParser(description="LiDAR placement search on the Staxi.")
parser.add_argument("--occupant", choices=("both", "yes", "no"), default="both")
parser.add_argument("--sites", nargs="+", choices=("right", "centre"), default=["right", "centre"])
parser.add_argument("--envs", type=int, default=256, help="candidates per round (default 256)")
parser.add_argument("--seconds", type=float, default=2.0, help="scan time per candidate (default 2 s = 10 windows)")
parser.add_argument("--limit", type=int, default=None, help="only the first N candidates (quick looks)")
parser.add_argument("--seed", type=int, default=0,
                    help="where each candidate's scan starts in the pattern; report.py pools every seed it finds")
parser.add_argument("--out", type=Path, default=HERE / "outputs")
parser.add_argument("--no-report", action="store_true")
add_launcher_args(parser)
args_cli = parser.parse_args()

if args_cli.occupant == "both":  # one process per case (a process runs one simulation)
    for occ in ("yes", "no"):
        cmd = [sys.executable, __file__, "--occupant", occ, "--sites", *args_cli.sites, "--envs", str(args_cli.envs),
               "--seconds", str(args_cli.seconds), "--out", str(args_cli.out), "--seed", str(args_cli.seed),
               "--no-report"]
        if args_cli.limit:
            cmd += ["--limit", str(args_cli.limit)]
        print(f"\n===== occupant: {occ} =====", flush=True)
        subprocess.run(cmd, check=True)
    if not args_cli.no_report:
        subprocess.run([sys.executable, str(HERE / "report.py"), "--out", str(args_cli.out)], check=True)
    sys.exit(0)

import numpy as np  # noqa: E402
import torch  # noqa: E402
from isaaclab_newton.physics import NewtonCfg  # noqa: E402

import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.assets import AssetBaseCfg, RigidObjectCfg  # noqa: E402
from isaaclab.scene import InteractiveSceneCfg  # noqa: E402
from isaaclab.sim import SimulationContext  # noqa: E402
from isaaclab.utils import instantiate  # noqa: E402

import placement as pl  # noqa: E402
import scoring as sc  # noqa: E402
from livox_mid360s.isaac import LivoxMid360SCfg  # noqa: E402
from wheelmo_sim.staxi import check_usd, staxi_cfg  # noqa: E402

FRAME_S = 0.1


def scene_cfg(n: int, occupant: bool, seed: int) -> InteractiveSceneCfg:
    cfg = InteractiveSceneCfg(num_envs=n, env_spacing=4.0)
    cfg.floor = AssetBaseCfg(prim_path="/World/floor", spawn=sim_utils.GroundPlaneCfg())
    cfg.chair = staxi_cfg(pos=(0.0, 0.0, sc.CHAIR_Z))
    if occupant:  # its frame is the chair frame
        cfg.occupant = RigidObjectCfg(prim_path="{ENV_REGEX_NS}/Occupant",
                                      spawn=sim_utils.UsdFileCfg(usd_path=str(pl.OCCUPANT_USD)),
                                      init_state=RigidObjectCfg.InitialStateCfg(pos=(0.0, 0.0, sc.CHAIR_Z)))
    # noise off: geometry metrics (range noise and angular jitter only add scatter); the recorded pattern
    cfg.lidar = LivoxMid360SCfg(prim_path="{ENV_REGEX_NS}/Staxi/Geometry/base_link", noise=False, seed=seed)
    return cfg


def shape_classes(lidar) -> np.ndarray:
    out = []
    for label in lidar.shape_labels():
        if label.startswith("/World/floor"):
            out.append(sc.STOP_FLOOR)
        elif "/Occupant" in label:
            out.append(sc.STOP_OCCUPANT)
        elif "/Staxi/" in label:
            out.append(sc.STOP_CHAIR)
        else:
            out.append(sc.STOP_OTHER)
    return np.array(out, np.int32)


def main() -> None:
    check_usd()
    occupant = args_cli.occupant == "yes"
    cands = pl.candidates(tuple(args_cli.sites))
    if args_cli.limit:
        cands = cands[:args_cli.limit]
    n_env = min(args_cli.envs, len(cands))
    t0 = time.perf_counter()
    feas = [pl.feasibility(c) for c in cands]
    print(f"[INFO] {len(cands)} candidates ({sum(f['feasible'] for f in feas)} fit under {pl.TOP_LIMIT} m and clear "
          f"the occupant by {pl.HEAD_CLEARANCE} m), checked in {time.perf_counter() - t0:.0f} s")

    sim_cfg = sim_utils.SimulationCfg(device=args_cli.device, dt=FRAME_S, gravity=(0.0, 0.0, 0.0),
                                      physics=NewtonCfg())
    with launch_simulation(sim_cfg, args_cli):
        sim = SimulationContext(sim_cfg)
        scene = instantiate(scene_cfg(n_env, occupant, args_cli.seed))
        sim.reset()
        lidar = scene["lidar"]
        scorer = sc.Scorer(n_env, shape_classes(lidar), lidar.device)
        origins = scene.env_origins
        n_frames = int(round(args_cli.seconds / FRAME_S))
        keys = ("floor_0.2s", "floor_1s", "pieces_3", "pieces_5")
        maps = {k: [] for k in keys}
        stops, ring = [], []
        t0 = time.perf_counter()
        for start in range(0, len(cands), n_env):
            chunk = cands[start:start + n_env]
            padded = chunk + [chunk[-1]] * (n_env - len(chunk))  # last round: repeat the last candidate
            lidar.set_mounts(np.array([pl.mount_pos(c) for c in padded]), np.array([pl.mount_quat(c) for c in padded]))
            scorer.reset_round(padded)
            for _ in range(n_frames):
                scene.update(FRAME_S)          # no physics step: the scene is still; the sensor casts its next frame
                scorer.add_frame(lidar.data, origins)
            m = scorer.maps()
            k = len(chunk)
            for key in keys:
                maps[key].append(m[key][:k].astype(np.float16))
            stops.append(m["stops"][:k])
            ring.append(m["ring"][:k])
            done = start + k
            el = time.perf_counter() - t0
            print(f"[INFO] {done}/{len(cands)} candidates, {el:.0f} s ({el / done * 1000:.0f} ms per candidate)",
                  flush=True)
        args_cli.out.mkdir(parents=True, exist_ok=True)
        tag = ("occupant" if occupant else "empty") + (f"_seed{args_cli.seed}" if args_cli.seed else "")
        np.savez_compressed(args_cli.out / f"maps_{tag}.npz", **{k: np.concatenate(v) for k, v in maps.items()},
                            stops=np.concatenate(stops), ring=np.concatenate(ring), seconds=args_cli.seconds,
                            frames=n_frames)
        (args_cli.out / f"candidates_{tag}.json").write_text(json.dumps(
            [row | f for row, f in zip(pl.candidate_table(cands), feas)], indent=1))
        print(f"[INFO] wrote {args_cli.out / f'maps_{tag}.npz'}")


if __name__ == "__main__":
    main()
