# Handoff: build the tank-turn experiment

Paste this into a fresh Claude Code session (or point it at this file) to pick up where the 2026-11-28 session
stopped. Everything below was decided or measured already; don't re-derive it.

## The task

Build `Simulations/experiments/tank_turn/` as specified in `README.md` in this folder (read it first: it is
the agreed spec). In short: the Staxi wheelchair with its two rear wheels driven directly (ideal motors, one per
wheel), urethane tyres on airport vinyl (finite friction, so the wheels can slip), and three tests: spin in
place, turning-radius sweep, square course with the sharpest possible corners. Answer: what's the tightest
turn, how much floor does it sweep, how much do the wheels slip, and how awkward is a tank turn given the
chair's long front overhang.

## Project context

- **Wheelmo**: an autonomy kit for the **standard Staxi medical wheelchair** (attendant-pushed, stacks
  rather than folds). Repo `~/Development/Wheelmo` (git; the user commits themselves, never commit unless asked):
  - `Modeling/`: the Staxi CAD, rebuilt from a phone scan with build123d (93.9% of the scan within 12 mm).
    `Modeling/staxi/README.md` is the full documentation (dimensions, how each part was measured, known estimates).
  - `Simulations/`: Isaac Lab 3.0 experiments, one folder each under `experiments/` (layout rules in
    `Simulations/README.md`). `experiments/corridor/` is a working demo with a *placeholder* power chair (not
    the Staxi). `tank_turn/` and `lidar_placement/` are planned.
  - `sensor_placement_strategy.md`: LiDAR/camera placement notes.
- Staxi's official CAD is coming later; the scanned model is "good enough for now".

## The Staxi model (what tank_turn loads)

- Source of truth: `Modeling/staxi/params.py` (every dimension, tagged [scan]/[spec]/[user]/[est]) and
  `Modeling/staxi/model.py`. Build: `~/.venvs/wheelchair/bin/python Modeling/staxi/build.py` writes
  `Modeling/staxi/out/` (URDF + meshes, STEP, `assembly_mm.stl`, `overlay_scan_pose_mm.stl`). Then
  `bash Modeling/staxi/make_usd.sh` converts URDF → USD at
  `Modeling/staxi/out/usd/staxi_wheelchair/staxi_wheelchair.usda` (runs in the Isaac Lab *checkout*
  `~/Development/Learning/Robo/IsaacLab`, which has the URDF importer). Experiments load that USD; never copy it.
- Frame: mm in CAD (m in the sim). Origin on the floor midway between the rear wheels, under the rear axle;
  X forward, Y left, Z up.
- Key numbers: rear axle at x 0.5, z 97.5, wheels at |y| 318 (track 636 mm); rear tyre crown radius 101.0 mm,
  55 mm wide (collision cylinder r 101, 42 mm wide); caster swivel axes at (569.3, ±173.6), caster wheel
  r 64, trail 37 mm; anti-tip wheels at (−217, ±259, 55), Ø 38. Chair x-extent +721 (footrests) to −304 mm
  (brake bar), so 1,025 mm long; tyres reach |y| 346. Total mass 25.9 kg (Staxi spec 57 lb); base_link 20.6 kg
  with its mass spread over the tube *surfaces* (thin-walled) plus a 3.5 kg cushion; rear wheels 1.2 kg each.
  The scan's floor is 3.5 mm above the tyre bottoms, so in sim the chair rides 3.5 mm high at the back (0.4°).
- Default build: brake bar zip-tied squeezed, so the parking-brake pawls are lifted and the rear wheels turn
  freely.
- Joints (all passive in the URDF): `rear_wheel_l_joint`, `rear_wheel_r_joint` (axis +Y; positive should
  roll the chair forward: check the sign), `caster_fork_l/r_joint` (swivel, Z), `caster_wheel_l/r_joint`,
  `anti_tip_wheel_l/r_joint`, `armrest_l/r_joint` (revolute 0–110°). Root body `base_link`.
- Collision shapes are primitives: wheel cylinders, paired capsules along the oval tubes, round capsules on
  round tubes, boxes for the cushion.

## Existing Isaac Lab code to reuse

- `Modeling/staxi/isaac_common.py`: `STAXI_CFG` (ArticulationCfg from the USD, passive implicit actuators:
  wheels damping 1e-4, casters 0.002, anti-tip 1e-5, armrests 0.5; self-collision off), `spawn_chair()`
  (binds a rubber material to every wheel collider: currently μ 1.2/1.0; tank_turn needs its own urethane
  values, so make the material a parameter rather than changing the hallway's), `HANDLE`, `check_usd()`.
- `Modeling/staxi/isaac_hallway.py` (attendant pushes the chair down a hallway) and `isaac_stack.py`
  (10 chairs nested; all chairs in ONE env; raises the contact budget) show the working patterns: launcher,
  realtime loop, wrench API, ground plane, lights, camera.
- `Simulations/experiments/corridor/run_corridor.py` + `Simulations/wheelmo_sim/assets.py`: a working
  **velocity-controlled drive in this pip environment**: `ImplicitActuatorCfg(stiffness=0.0, damping=200.0,
  armature=0.05, joint_effort_limit=..., actuator_velocity_limit=...)` (torque = damping·(ω_target − ω),
  clipped), targets set each step with `robot.actuators.target_command.set_velocity_index(value=..., joint_ids=...)`.

## Isaac Lab 3.0 facts learned the hard way

- Two environments: `Simulations/` (uv, pip `isaaclab==3.0.0`, viewer `--viz newton_gl` only, no Viser, no
  URDF importer) and the checkout `~/Development/Learning/Robo/IsaacLab` (run via `uv run --project`, has Viser
  and the URDF importer; the Modeling scripts' `run_*.sh` use it). **First step: confirm the Staxi USD loads
  and drives in the `Simulations` environment.** The README says it can run the hallway with Newton GL, but
  re-check.
- Launch pattern: `add_launcher_args(parser)`, `with launch_simulation(sim_cfg, args_cli): sim =
  SimulationContext(sim_cfg); scene = instantiate(scene_cfg)`. Isaac Lab imports go after argument parsing.
- `--physics` defaults to `newton_mjwarp` in our scripts. In the checkout (2026-10-14) every PhysX articulation
  crashes (`articulation_data.joint_acc` passes `self.joint_vel` without `.warp`); the pip 3.0.0 release may
  differ, so test PhysX there: it's the only way to get separate static and dynamic friction.
- **Newton uses ONE friction coefficient** (`static_friction`; `dynamic_friction` is ignored). Hence the
  plan's runs at μ 0.5, 0.4 and 0.25.
- The launcher *replaces* `sim_cfg.physics` with the `--physics` preset. To change solver settings (e.g.
  `solver_cfg.nconmax`, `njmax`), edit `sim_cfg.physics.solver_cfg` *inside* the `with launch_simulation` block,
  before `SimulationContext(sim_cfg)`. A contact-buffer overflow prints "narrowphase overflow" and silently
  drops contacts.
- Environments don't collide with each other (Newton worlds): put interacting bodies in one env.
- Floors must be `GroundPlaneCfg`: wheel cylinders on a box floor jitter sideways.
- Step physics with `sim.step(render=False)` and call `sim.render()` at ≤ 60 Hz, or the viewer floods.
- Data accessors return wrappers: use `.torch` (e.g. `chair.data.root_pos_w.torch`). Quaternions are xyzw.
  `chair.data.projected_gravity_b`, `root_lin_vel_b`, `body_com_pos_b` exist.
- Push forces: `chair.permanent_wrench_composer.set_forces_and_torques_index(forces=..., positions=...,
  body_ids=[base], is_global=False)`; positions are relative to the body's centre of mass.
- The USD importer drops the URDF's joint damping and friction: set them in the actuator config and materials
  in the script.
- WSL2: set `GALLIUM_DRIVER=d3d12` and `MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA` before the GL window exists;
  ignore `LIBGL_ALWAYS_SOFTWARE`. Visual meshes load only with a viewer open (headless = collision only).
- Hardware: RTX 4060 Laptop (8 GB), WSL2 Ubuntu.

## Agreed numbers for tank_turn (sources in the chat; summary in README.md)

- Friction, urethane on vinyl: baseline static 0.5 / sliding 0.4; polished or dusty floor 0.35 / 0.25; wet
  0.1–0.2 (optional). Apply to all wheels (drive, casters, anti-tip). Floor material same μ.
- Rolling resistance 0.015 × wheel load (drag torque on each wheel); the sim has none today.
- Motors: speed-controlled, top speed 6 km/h (1.67 m/s → 16.5 rad/s at r 0.101 m), ≤ 40 N·m per wheel,
  acceleration ramp.
- Occupant: empty and 80 kg runs (add mass/CoM to the seat; pick a method that works in Newton, e.g. a
  rigid body fixed to base_link or editing base mass and CoM at runtime; document which).
- Expected: grip-limited. With an occupant a rear wheel carries ~340 N, so at μ 0.5 traction ≈ 170 N ≈ 17 N·m
  at the wheel. Spin-in-place sweeps a circle ~1.5 m across (footrests 0.74 m ahead of the pivot).
- Log per drive wheel: slip (ω·r vs contact-point ground speed); per caster: sideways scrub. Report the
  swept-footprint radius from the chair's outline (use `Modeling/staxi/out/assembly_mm.stl` x/y extents or
  the outline polygon).

## Suggested build order

1. In `Simulations/`: a minimal script that loads the Staxi USD, drives both rear wheels at a fixed speed
   with velocity actuators, and prints pose. Confirm it works (the `Simulations` env vs the checkout).
2. Move the Staxi asset into `wheelmo_sim/staxi.py` (passive or driven variants; wheel material as a parameter;
   optional occupant mass), reusing `isaac_common.py`'s logic.
3. `experiments/tank_turn/run.py` with `--test spin|sweep|square`, `--mu`, `--occupant`, `--viz`.
4. Plots and CSV/JSON to `experiments/tank_turn/results/`; write the findings into its README.

## Working with this user

- Answers short and in plain language. They lose patience with long text. Lead with the answer.
- For new projects or bigger changes: propose a plan and wait for approval.
- Don't commit or push unless asked. Use the scratchpad for temporary files.
- Keep their email private (never in external requests).

## Open items elsewhere (not part of this task)

- `Modeling/staxi/README.md` → "Known estimates" and "Not resolved": unexplained plate inside the left rear wheel;
  rod-to-brake-bar linkage (13 mm lift estimated); footrest bend measured 66° (user said 90°); seat rail
  section hidden under the cushion; stacking pitch 462 mm in sim, not yet checked on real chairs.
- `Modeling/staxi/out/staxi_wheelchair_final.step` is an older manual copy; `staxi_wheelchair.step` is
  current.
