# LiDAR placement

**Question:** the first prototype carries its one Livox Mid-360S on a pole clamped to the Staxi's **right push
handle**. How high must the sensor go, which way should it point, and what can't it see? The chair must keep
stacking, drive up to 6 km/h with nobody pushing, and carry a 400 lb (181 kg), 180 cm occupant.

## Answer (2026-12-02)

**Mount it upside down, 1.60 m up, tilted 5° forward and 10° toward the outside (the right), cable to the back.**

![the recommended mount](results/mount_recommended.png)

| | |
|---|---|
| Sensor centre | 1.60 m above the floor (top of the bracket 1.66 m: under the 1.8 m aircraft-door and 1.98 m door-closer limits) |
| Pole | vertical from the right push-handle corner (1.00 m) up 0.65 m, 25 mm tube |
| Arm | 8.5 cm forward from the pole top to a 100 × 100 × 4 mm aluminium plate (Livox's heat-sink minimum); the sensor hangs under the plate, dome down |
| Tilt | plate 5° down at the front (anything from 0° to 10° passes) and 10° down on the outer (right) side |
| Facing | the sensor's cable connector points backwards, toward the pole |
| Clearances | pole 12 cm from the back of the occupant's right shoulder; 32 cm from the next chair's sensor when stacked (462 mm stacking pitch) |

- **The lowest that works is 1.40 m**, but only in a few exact orientations. It passes robustly from **1.55 m**
  (1.50 m at 1 m/s). **1.60 m** is the lowest height that also tolerates ±5 cm of height and ±5° of tilt
  error, so it's the recommended ("comfortable") height. Between 1.55 and 1.65 m the same orientation passes.
- **Ahead, it sees everything** out to 2.5 m past the occupant's toes (stopping distance at 6 km/h plus margins).
  - Every test piece, from a lying person to an edge at head height, gets ≥ 3 points in **every** 0.2 s window.
  - 90.5 % of the floor's 10 cm cells get a point every 0.2 s (94 % in the 1 m/s zone).
  - The floor is seen from 5 cm past the toes.
- **All around, it sees the walls** 1–10 m away in every 10° direction (for localisation). The occupant blocks
  only 0.7 % of its rays, the bracket 5.2 %. With the chair empty the view ahead is the same.
- **It can't see the floor right beside and behind the chair.**
  - Low obstacles beside the chair are seen in 43 % (left) and 54 % (right) of 0.2 s windows; behind, 21 %.
  - The floor itself, beside and behind, almost never.
  - Why: upside down, the sensor sees nothing steeper than 53° down, so a circle about 0.75 × its height
    (1.2 m) under it is blind. That circle covers the right side and the back; the occupant shadows the left.
  - So turning in tight spaces, reversing and doorways (6 cm per side in a 32 in door, under the sensor's 10 cm
    blind zone anyway) need the cameras or short-range sensors, plus the map built while approaching.
- **Upright is worse.** It passes ahead only when tilted 45–50° forward, from 1.50 m. It then sees almost nothing
  beside the chair (16–32 %) or behind (0 %) and loses a third of the all-round view.
- **The middle of the crossbar is out:** a pole there passes within 5 cm of the occupant's head, and it sees no
  better ahead.
- **Don't tilt it further forward.** At 15° the top of the view points below level ahead and misses things at
  head height; at 20° it misses the chest-height fixture too. Below 0° the floor far ahead thins out.

![best mount per height](results/heights_occupant.png)

The best candidate's worst requirement at each height, per mount family (≥ 1 passes; hollow = breaks the height
or occupant-clearance limit). Upside down on the right (blue) leads at every height. Below 1.35 m the hanging
sensor comes within 10 cm of the occupant's head and shoulder; at 1.90 m and above the bracket tops 1.95 m.

![what the recommended mount sees](results/maps_occupant_6kmh.png)

Seen from above: the share of 0.2 s windows in which each floor cell, or a test piece standing on it, is seen.
Grey: the chair and the occupant; orange: the zone ahead at 1 m/s and 6 km/h; green: the turning zones beside the
chair; star: the sensor.

## Requirements (what "passes" means)

![the zones, and how the recommended mount covers them](results/requirements_zones.png)

The zones from above; then, for the recommended mount, how often each 10 cm floor cell gets a point, and how
often a low test piece standing there is seen, per 0.2 s. Only the zone ahead has pass levels.

From the research in `HANDOFF.md`: stopping distance at 0.3 s reaction and 1 m/s² braking, plus the margins
safety scanners add (Banner's method for ISO 3691-4 / IEC 61496-3), ANSI B56.5 / ISO 3691-4 test pieces, ADA
protruding-object heights, and drop-off look-ahead for wheelchairs (Favey 2021).

| Zone | Extent (chair frame, X forward) |
|---|---|
| Ahead, 1 m/s | from the occupant's toes (x 0.85) to 1.4 m further; chair width + 0.3 m each side (1.29 m) |
| Ahead, 6 km/h | the same to 2.5 m |
| Left / right | the spot-turn circle (0.74 m footrest reach + 0.3 m) beside the chair |
| Behind | 0.75 m behind the chair (slow reversing), same width |

| Test piece | Size | Stands for |
|---|---|---|
| leg | 70 mm × 0.40 m upright cylinder | standing test piece |
| lying person | 200 mm × 0.60 m cylinder, lying across the path | lying test piece |
| queue post | 64 mm × 1.02 m | stanchions, poles |
| table edge | 0.4 × 0.6 m top at 0.71–0.75 m, nothing under it | tables, counters (ADA 28–34 in) |
| wall fixture | 0.1 × 0.3 m at 0.95–1.25 m | protruding objects at chest height |
| head-height edge | 0.1 × 0.6 m at 1.30–1.50 m | signs, shelves, cabinet doors at the occupant's head (top 1.47 m) |

A candidate **passes** for a speed if, in that speed's zone ahead:
- the leg, lying person and queue post get ≥ 3 points in ≥ 95 % of 0.2 s windows (two frames, the
  safety-scanner rule), averaged over every position;
- the table edge, wall fixture and head-height edge do so in ≥ 90 %;
- ≥ 90 % of the floor's 10 cm cells get a point every 0.2 s;
- the floor across the chair's width is seen from at most 0.30 m past the toes;
- and it fits: top ≤ 1.95 m and ≥ 10 cm from the occupant.

**Robust:** it also passes when ≥ 5 points are needed (thin dark objects return only ~70 % of rays on our unit),
and 5 cm higher and lower. **Recommended:** robust, and still passes with 5° less and 5° more forward tilt;
ties go to the better view of the chair's weaker side.

The floor requirement is the binding one: everything else passes with room to spare. At 6 km/h, 90 % every 0.2 s
at the far end of the zone (3.4 m from the sensor) is demanding. The chair only needs to see a drop-off before it
is within the 1.9 m stopping distance, ~0.35 s of travel, so the level is cautious.

## How it works

- **Scene:** the Staxi with the occupant (`Modeling/occupant`), and a second run with the chair empty; a flat
  floor. Nothing moves, so physics isn't stepped. Each 0.1 s update just casts the next 20,000-ray frame of the
  pattern recorded from our own Mid-360S (`Modeling/livox_mid360s`), with noise off.
- **Candidates: 4,320**, one per scene copy, 256 at a time; each copy carries its own mount
  (`LivoxMid360S.set_mounts`).
  - Sites: the right push-handle corner, and the crossbar middle for comparison.
  - Height: 1.10–1.95 m, in 5 cm steps.
  - Orientation: upright tilted 0–50° forward, or upside down tilted −10…+30°, in 5° steps.
  - Sideways tilt on the right site: −20…+20°.
  - Facing: cable to the back or to the front.
- **The bracket blocks rays too:** pole, arm and plate, different for every candidate, tested in
  `scoring.py` along with what the twin hit.
- **Test pieces are virtual:** each ray is walked cell by cell over a 10 cm grid. Every piece type standing on
  every cell is its own scene, so pieces never hide each other. `tests/test_lidar_placement_parts.py` checks the
  kernel against a brute-force numpy version.
- **Three scan starting points pooled**, 2 s each: 6 s of scan per candidate. A single 2 s run left some
  candidates flickering across the pass levels. About 2.5 minutes per run on the RTX 4060 laptop.

## How to run

From `Simulations/`:

```bash
uv run python experiments/lidar_placement/run.py                 # occupant + empty chair, then the report
uv run python experiments/lidar_placement/run.py --seed 1        # another scan start (the report pools them)
uv run python experiments/lidar_placement/run.py --seed 2
uv run python experiments/lidar_placement/report.py              # redo the analysis and plots only
uv run python experiments/lidar_placement/run.py --occupant yes --sites right --limit 512   # quick look
uv run pytest tests/test_lidar_placement_parts.py
```

Outputs:
- `results/`, kept in git:
  - `summary_<case>.json`: lowest, robust and recommended mounts per speed, with every zone's numbers;
  - `best_per_height_<case>.csv`;
  - the plots.
- `outputs/`, git-ignored:
  - `maps_<case>[_seed<n>].npz`: per-candidate coverage maps;
  - `candidates_<case>.json`;
  - `metrics_<case>.csv`: every candidate, every number.

## Limits of this study

- **One occupant**, rigid, sitting back; nobody else near the chair. A smaller occupant blocks less.
- **Flat floor, chair still,** casters trailing. A real pole sways: keep it short and stiff, ≥ 25 mm aluminium,
  clamped in two places. The sway isn't modelled.
- **Every surface returns every ray.** Thin, dark objects are covered by the ≥ 5-point check; glass and glossy
  surfaces at steep angles, which vanish on the real sensor, aren't.
- **The clamp itself isn't designed.** It must leave the brake squeeze bar and its linkage free to move (the
  system releases the brake). The drive kit isn't in the scene; anything it adds near the push handle could block
  rays.
- **The requirement levels are ours** (see above); the numbers per candidate are in `outputs/metrics_*.csv`
  for other levels.
- **Stacking** checked against the simulated 462 mm stacking pitch (`Modeling/staxi`), not yet against real
  chairs.

## Files

| File | What |
|---|---|
| `placement.py` | candidates, mounts, brackets, clearance and height limits, zones and test pieces (no simulator) |
| `scoring.py` | the Warp kernel: what stopped each ray, floor cells, virtual test pieces, all-round view |
| `run.py` | the Isaac Lab scene and the search loop |
| `report.py` | requirements, lowest/robust/recommended mounts, plots, summaries |
| `HANDOFF.md` | the brief this was built from (plan, decisions, research sources) |
