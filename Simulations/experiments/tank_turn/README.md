# Tank turn

**Question:** with the Staxi's two rear wheels driven directly (one motor per wheel), how tightly can the chair
turn, and how awkward is a tank turn given its long front overhang (casters and footrests far ahead of the rear
axle)? Urethane tyres on airport vinyl, so the wheels can slip.

## Answers (2026-11-28)

- **Spinning on the spot needs a 1.48 m circle** (1.47 m for the rigid outline, plus 1–4 cm of pivot wander).
  The footrest corners set it: they are 0.74 m from the rear-axle midpoint. That just fits the US ADA 60 in
  (1.52 m) turning space.
- **For a 90° corner in a corridor, spinning is the worst way to turn.** The narrowest L-shaped corridor
  (equal legs) the chair gets round (Newton, every friction value, empty and occupied; PhysX within 3 cm):

  | How the corner is taken | Corridor needed |
  |---|---|
  | Stop on the corner, spin 90° | 1.11–1.12 m |
  | Roll, inner wheel backwards at half speed | 1.13–1.16 m |
  | Roll, inner wheel stopped (pivot on it) | 0.98–1.00 m |
  | **Roll, inner wheel at a quarter of the outer's speed** | **0.88–0.91 m** |
  | Roll, inner wheel at half the outer's speed | 0.90–0.92 m |

  Spinning about the rear axle swings the footrests 0.74 m ahead while the other side still needs the chair's
  half-width (0.35 m), so the far wall must be ~1.1 m away. Rolling round a small arc moves the turning centre
  to the inside and the front swings less. The gentle arcs (inner wheel at a quarter to half speed) need
  0.88–0.94 m, right around the ADA minimum corridor of 36 in (0.91 m); spinning needs ~1.1 m. The arcs are
  also faster: 7.9–8.5 s per corner vs 9.3–9.5 s for stop-and-spin (time from mid-side to mid-side, 3 m of
  path).
- **Grip is not the limit at these speeds.** Turning circles and corridor widths change by under 3 cm between
  μ 0.5 and 0.25. Grip only shows when starting off with an 80 kg occupant at μ 0.25: peak wheel torque drops
  from 13–16 N·m to 9–11 N·m because the tyre slips at its grip limit (0.25 × 400 N × 0.101 m ≈ 10 N·m). Motor
  torque never exceeds 16 N·m, so the 40 N·m motors have plenty of margin on a flat floor.
- **Slip:** in a spin the chair turns 0.5–2.6 % less than the wheel rotation says (more with an occupant and on
  grippier floor), and rolling arcs come out 2–7 % (1–6 cm) wider than the no-slip geometry. Wheel odometry
  alone will over-count rotation by a few percent: correct heading with the IMU. The per-tyre slip percentages
  in the tables (0.5–11 %) are mostly the simulator's contact softness, not real sliding: they differ between
  physics engines and even drop on the more slippery floor. Don't design to them.

All numbers are at a 0.4 m/s outer-tyre speed (a spin at 72°/s) with a 1 m/s² acceleration ramp. Full tables:
[results/summary.md](results/summary.md); plots below.

## How to run

From `Simulations/`:

```bash
uv run python experiments/tank_turn/run.py --test spin                # spin on the spot, empty + occupied
uv run python experiments/tank_turn/run.py --test sweep --mu 0.25     # turning-radius sweep on a slippery floor
uv run python experiments/tank_turn/run.py --test square --viz newton_gl   # square course in a viewer window
uv run python experiments/tank_turn/run.py --test all                 # everything at mu 0.5, 0.4, 0.25 (~15 min)
uv run python experiments/tank_turn/report.py outputs/spin_mu0.50.npz # redo the analysis/plots without simulating
```

Options: `--load empty|occupied|both`, `--speed` (outer tyre, m/s), `--accel`, `--torque`, `--crr`, `--side`
(square, m), `--ratios` (sweep ratios or square corner ratios; −1 = stop and spin), `--physics physx` (see
below). Every variant (load × ratio) runs as its own environment in one simulation; they don't touch each other.
Headless, a run takes ~1.5× its simulated time; with the viewer window, ~4× (WSL draws slowly).

Outputs: `results/<test>_mu<μ>.json/.csv/.png` (kept in git) and the full time series in
`outputs/<test>_mu<μ>.npz` (git-ignored).

## The model

| What | Value | Source |
|---|---|---|
| Chair | the Staxi CAD from `Modeling/staxi` (25.9 kg), brake bar zip-tied so the pawls are lifted | [scan] / [spec] |
| Drive | one speed-controlled motor per rear wheel: PI loop every physics step, ≤ 40 N·m, ≤ 16.5 rad/s (6 km/h), command ramp 1 m/s² | agreed plan |
| Motor rotor inertia | 0.02 kg·m² per wheel (added to the wheel's 0.0052) | [est] hub motor |
| Casters, anti-tip wheels | passive; light bearing damping | as `Modeling/staxi` |
| Tyre–floor friction | one coefficient μ on every wheel and the floor: 0.5 (grippy vinyl), 0.4 (once sliding), 0.25 (polished/dusty) | literature estimate, see below |
| Contact | MuJoCo-Warp (Newton), elliptic friction cone, `impratio` 10, 480 Hz | |
| Rolling resistance | 0.015 × static wheel load, as a drag torque on every wheel | [est] published 0.001–0.03 for hard wheels on hard floors |
| Occupant | 80 kg box (0.50 × 0.40 × 0.80 m) fixed to the seat, centre of mass at x 0.12, z 0.71 m | [est] body-segment fractions on the Staxi seat |
| Static wheel loads | empty: 96 N per rear wheel, 31 N per caster; occupied: 400 N and 119 N | computed |
| Outline (for swept areas) | top view of the CAD meshes, each part's convex hull merged (≤ 13 mm larger than exact); casters at their simulated swivel angle | CAD |

**Friction, urethane on vinyl:** no published measurement for this pair. Nearest data: a robot tyre on vinyl
0.50 ± 0.04; textured vinyl 0.34–0.36; polyurethane wheels on smooth floors < 0.65; wet hard floors 0.08–0.2;
sliding friction 57–108 % of static on vinyl. Baseline static 0.5 / sliding 0.4, polished or dusty 0.35 / 0.25.
Newton uses one coefficient per contact (it reads the material's *dynamic* friction), hence the runs at 0.5, 0.4
and 0.25.

**Measures:**
- *Turning circle:* the smallest circle holding all the floor the chair covered.
- *Narrowest L-corridor:* both legs the same width, walls placed as tightly as the swept area allows (like
  ISO 7176-5's "required width of angled corridor", for this manoeuvre).
- *Tyre slip:* tyre surface speed minus the hub's ground speed.
- *Caster scrub:* the caster wheel's sideways speed.
- *Yaw shortfall:* actual yaw rate vs what the wheel speeds imply with no slip.

## Results

### Spin on the spot

![spin](results/spin_mu0.50.png)

| μ | load | turning circle | pivot wander | yaw shortfall | caster flip | busier wheel's torque, mean / peak |
|---|---|---|---|---|---|---|
| 0.5 | empty | 1.476 m | 1.8 cm | 1.4 % | 0.35 s | 1.4 / 4.2 N·m |
| 0.5 | occupied | 1.479 m | 3.8 cm | 2.6 % | 0.41 s | 6.1 / 12.9 N·m |
| 0.25 | empty | 1.473 m | 1.3 cm | 0.5 % | 0.39 s | 1.0 / 3.3 N·m |
| 0.25 | occupied | 1.473 m | 1.4 cm | 1.0 % | 0.40 s | 4.1 / 9.1 N·m |

The casters swing round within 0.4 s (to 102° and 69°, trailing the spin) and then just roll. The torque is
lopsided: the backward-turning wheel does almost all the work because the centre of mass sits 12 cm ahead of
the axle and has to be pulled round the circle.

### Turning-radius sweep

![sweep](results/sweep_mu0.50.png)

Occupied, μ 0.5 (empty and other μ within a few cm, see `results/summary.md`):

| inner / outer wheel speed | axle-midpoint radius (no-slip) | turning circle | width of floor swept |
|---|---|---|---|
| 0.75 | 2.36 m (2.23) | 5.42 m | 0.69 m |
| 0.5 | 1.00 m (0.95) | 2.73 m | 0.71 m |
| 0.25 | 0.55 m (0.53) | 2.01 m | 0.80 m |
| 0 (pivot on inner wheel) | 0.33 m (0.32) | 1.73 m | 0.86 m |
| −0.25 | 0.20 m (0.19) | 1.60 m | 0.80 m |
| −0.5 | 0.12 m (0.11) | 1.54 m | 0.77 m |
| −0.75 | 0.06 m (0.05) | 1.50 m | 0.75 m |
| −1 (spin) | 0.02 m (0) | 1.48 m | 0.74 m |

### Square course (3 m sides)

![square](results/square_mu0.50.png)

Corridor widths per corner style are in the answer above; each of the four corners agrees within 2 cm.

## Cross-check with PhysX

PhysX (the other engine in Isaac Lab) has separate static and sliding friction, so it ran the agreed baseline
directly: static 0.5, sliding 0.4. It needs NVIDIA's `ovphysx` runtime, which isn't in this environment; this
runs it without changing the project's dependencies (about 4× slower than Newton):

```bash
uv run --with "ovphysx==0.6.4.72118723" --with "ovstage==0.2.1.385922" python experiments/tank_turn/run.py \
    --test square --physics physx --mu 0.4 --mu_static 0.5 --results experiments/tank_turn/results/physx
```

| | Newton, μ 0.4 | PhysX, μ 0.5 / 0.4 |
|---|---|---|
| Spin, turning circle (empty / occupied) | 1.475 / 1.476 m | 1.480 / 1.480 m |
| Spin, yaw shortfall | 1.1 / 1.5 % | 1.4 / 2.7 % |
| Corridor, stop and spin | 1.11 / 1.11 m | 1.11 / 1.12 m |
| Corridor, inner wheel −0.5× | 1.13 / 1.15 m | 1.16 / 1.17 m |
| Corridor, inner wheel stopped | 0.98 / 1.00 m | 1.00 / 1.02 m |
| Corridor, inner wheel +0.25× | 0.89 / 0.90 m | 0.91 / 0.93 m |
| Corridor, inner wheel +0.5× | 0.90 / 0.91 m | 0.92 / 0.94 m |
| Peak motor torque, occupied | 11–14 N·m | 12–14 N·m |

Same ranking, numbers within 3 cm. Differences: PhysX tyres creep more (per-tyre slip 4–9 % in a spin vs 1–5 %),
and its right caster settles at 101° instead of the ~70° that trails the spin. Results in `results/physx/`.

## Limits of this model

- Flat, level floor only; no ramps, thresholds or carpet.
- The occupant is rigid (no sway) and centred.
- Contact slip below the grip limit is the solver's soft contact, not a calibrated tyre model (see Answers).
- The collision tyres are cylinders touching the floor along their 42 mm width, which already resists twisting
  on the spot; the real crowned tyre has a narrower contact patch, so twisting is slightly overstated.
- Rotor inertia, bearing damping and rolling resistance are estimates; at these speeds they barely affect the
  space numbers.
- Corridor widths are for the path this script drives (fixed corner ratio, line-following after the corner); a
  smarter path could do a little better.

## Files

- `run.py`: the simulation: scene, motor control, the three test drivers, logging.
- `report.py`: analysis and plots (no Isaac Lab needed); `--summary` rebuilds `results/summary.md`.
- Shared code in `../../wheelmo_sim/`: `staxi.py` (the articulation, tyre material, occupant, loads),
  `staxi_geometry.py` (numbers and outline from the CAD), `motor.py` (speed controller, rolling resistance),
  `footprint.py` (swept area, turning circle, L-corridor width). Tests: `../../tests/test_tank_turn_parts.py`.
