# Wheelmo simulations (Isaac Lab 3.0)

Simulation experiments for the Wheelmo autonomy kit. Each experiment is its own folder under `experiments/`,
and all of them share one Python environment and one package of shared code.

## Layout

```
Simulations/
  pyproject.toml, uv.lock     ONE shared environment for every experiment (Isaac Lab 3.0, PyTorch, Newton, Warp)
  wheelmo_sim/                shared code, imported by the experiments
  tests/                      fast checks of wheelmo_sim that don't need the simulator (uv run pytest)
  experiments/
    corridor/                 placeholder power chair + LiDAR + 2 cameras in a cluttered corridor (working)
    tank_turn/                Staxi with direct-drive rear wheels: spin-in-place, turning radius, square course (working)
    lidar_placement/          where to mount the LiDAR on the Staxi: search over 4,320 pole mounts (working)
```

Why one environment and not one per experiment: an Isaac Lab environment is ~5 GB and slow to install, and the
experiments share most of their code (the chair, floors and walls, the run loop, plotting).

## Rules for experiments

- **One folder per experiment** under `experiments/`, containing:
  - `README.md`: the question it answers, how to run it, assumptions, and the latest results;
  - one or more run scripts (`run.py` or descriptive names);
  - `results/`: small outputs worth keeping in git (plots, CSV/JSON of the numbers);
  - `outputs/`: bulky or throw-away outputs (image dumps); git-ignored.
- **Run from `Simulations/`**, e.g. `uv run python experiments/tank_turn/run.py`. Scripts add `Simulations/`
  to `sys.path` so they can import `wheelmo_sim`.
- **Shared code goes in `wheelmo_sim/`** once a second experiment needs it; until then keep it in the
  experiment's folder.
- **The Staxi chair** comes from the CAD project: `../Modeling/staxi/out/usd/` (built by
  `Modeling/staxi/build.py` then `Modeling/staxi/make_usd.sh`, see `../Modeling/staxi/README.md`). Experiments load
  that USD; they never copy it, so a CAD update reaches every experiment after one `make_usd.sh`.
- Record each experiment's assumptions (friction, masses, motor limits) in its README next to its results.

## Setup

Requirements: Linux x86_64 (WSL2 works) with GLIBC ≥ 2.35, an NVIDIA GPU and driver ≥ 580.65 (Linux) / ≥ 580.88
(Windows host for WSL2), and [`uv`](https://docs.astral.sh/uv/). Python 3.12 is fetched by uv.

```bash
cd Simulations
uv sync              # ~5 GB: Isaac Lab 3.0.0, PyTorch 2.11 (CUDA 13.0), Newton, Warp
uv run pytest        # fast checks that don't need the simulator
```

This environment has Isaac Lab 3.0.0 from pip. It does not have the URDF importer or the Viser browser viewer:
URDF → USD conversion runs in the Isaac Lab checkout used by `Modeling/staxi/make_usd.sh`. Viewers here:
`--viz newton_gl` (desktop window) or headless. WSL2 viewer notes: `experiments/corridor/README.md`.

## Shared package `wheelmo_sim/`

The Staxi (used by `tank_turn`, and next by `lidar_placement`):

```
staxi_geometry.py      paths to the Staxi CAD output, numbers read from its URDF, plan-view outline (pure Python)
staxi.py               Staxi articulation: tyre friction, passive or torque-driven rear wheels, occupant, loads
motor.py               wheel motors: PI speed control with ramp and torque limit, rolling resistance (torch)
footprint.py           swept floor area, turning circle, narrowest L-corridor for a manoeuvre (shapely)
```

The corridor demo's placeholder chair, sensors, corridor generator and planner:

```
wheelchair_spec.py     placeholder chair dimensions, masses, sensor mounts (pure Python)
corridor_layout.py     procedural corridor generator + feasibility helpers (pure Python)
wheelchair_model.py    placeholder chair geometry: visual meshes/tubes, hidden collision proxies, joints
meshes.py              procedural meshes (pure numpy)
usd_utils.py           low-level USD authoring helpers
assets.py              Isaac Lab asset configs for the placeholder chair and the corridor
scene.py               corridor scene: chair, LiDAR, two cameras
controller.py          baseline LiDAR obstacle memory + dynamic-window local planner
sensor_io.py           PNG writers for camera frames and LiDAR bird's-eye views
```

## Isaac Lab 3.0 notes for this environment

- **Newton (the default engine) uses one friction coefficient per contact: the material's *dynamic* friction**
  (`newton/_src/utils/import_usd.py`), and MuJoCo combines two surfaces by taking the larger. Give the floor and
  the tyres the same value (`staxi.floor_material`).
- **Don't read `body_link_lin_vel_w` or `projected_gravity_b` every step** on the Staxi: within a few seconds
  the GPU faults with "CUDA error: unknown error" (code 999 under WSL2, at a random later call). Root pose and
  velocity, joint states and the mass setters are fine; compute point velocities from the root's
  (`experiments/tank_turn/run.py`).
- **Torque-limited velocity drives limit-cycle.** An implicit actuator with a damping gain and an effort limit
  flips between ±limit once it saturates. Use torque control with gains sized for the step
  (`motor.WheelSpeedController`).
- The launcher replaces `sim_cfg.physics` with the `--physics` preset: change solver settings (friction cone,
  `impratio`, contact buffers) inside the `with launch_simulation(...)` block, before `SimulationContext`.
