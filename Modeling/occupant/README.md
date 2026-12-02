# Occupant: a seated 400 lb mannequin on the Staxi

A simulated wheelchair occupant: a very heavy adult man, **181.4 kg (400 lb), 180 cm tall, BMI 56**, sitting in
the Staxi without a seatbelt. Two uses:
- **LiDAR and camera studies:** his outline is what blocks the sensors' view. The Livox twin
  (`../livox_mid360s`) sees him like any other body and can tell which rays he stopped.
- **Physics:** a free rigid body with this person's mass distribution, held in the chair only by the seat,
  the backrest and the footplates.

Status (2026-11-28): **the Staxi holds him in place without a seatbelt in every realistic scenario.** Normal
pushing, a hard stop, turning, tilting back and ramps up to 1:8 move him at most 3.3 mm (see **Hold-in-place
test**). The Staxi standard chair is rated to 600 lb (Staxi cut sheet ST010, Feb 2024), so 400 lb is within its
rating.

![on the Staxi](review/01_obese_180cm_181kg_on_staxi.png)

## Quick start

```bash
cd Modeling/occupant
uv run --project ../../Simulations python tools/build.py               # body -> out/*.usda, .stl, .json + picture
uv run --project ../../Simulations pytest                              # unit tests (~1 min)
uv run --project ../../Simulations python check_on_chair.py            # hold-in-place test, feet on the footplates
uv run --project ../../Simulations python check_on_chair.py --brace seat          # ... held by seat + backrest only
uv run --project ../../Simulations python check_on_chair.py --viz newton_gl       # watch all 11 scenarios
uv run --project ../../Simulations python check_on_chair.py --viz newton_gl --scenario push --cruise 10 --follow
#   one chair pushed for 10 s at walking pace, camera following; the window stays open until you close it
```

In a scene, spawn it at the chair's pose and it sits down (its frame is the chair frame):

```python
scene_cfg.occupant = RigidObjectCfg(
    prim_path="{ENV_REGEX_NS}/Occupant",
    spawn=sim_utils.UsdFileCfg(usd_path=".../Modeling/occupant/out/obese_180cm_181kg.usda"),
    init_state=RigidObjectCfg.InitialStateCfg(pos=chair_pos, rot=chair_rot),
)
# give the chair's frame the seat friction too, or MuJoCo uses its default of 1.0:
scene_cfg.chair = staxi_cfg(frame_friction=0.55)
```

## The body

Nobody publishes measurements of seated men at BMI 56. The values come from regressions on ANSUR II (US Army,
4,082 men, up to BMI 43.5) extended to this stature and weight, checked against 38 NHANES men at BMI 51–61. The
segment masses come from scan-based (DXA) studies of obese men. Every value and its source is in
`occupant/anthropometry.py` and `docs/research/anthropometry.md`.

| Measurement | Value | Confidence | Against the Staxi |
|---|---|---|---|
| Sitting height | 94.6 cm | high | head top at 1.47 m, trunk reclined with the 20.6° backrest |
| Hip breadth, sitting | 56 cm (53–58) | medium | **5 cm wider than the 51 cm seat**: the hips press on the armrests |
| Shoulder breadth (bideltoid) | 69 cm | medium | the chair's full width (68.6 cm) |
| Elbow to elbow | 86 cm (83–89) | medium | **the widest part: 9 cm past each side of the chair** |
| Abdomen | 50 cm ahead of the backrest | low–medium | overhangs most of the thighs |
| Thigh thickness on the seat | 26.5 cm | medium | thigh tops above the armrest pads |
| Elbow rest height | 30 cm above the seat | low | 7–14 cm above the armrest pads (see below) |
| Trunk mass | 100.7 kg (55.6 %) | medium | standard (lean) tables say 43.5 % |
| Centre of mass, seated | 25 cm above the seat, 27 cm ahead of the backrest | from the model | the research estimate is ~28 and ~28–29 cm |

Pose: back against the backrest (the trunk reclines with it), head upright, thighs along the seat, feet flat on
the footplates. The armrests are lower than this man's natural elbow height. Resting his forearms on them would
need an upper arm about 4 cm longer than his. So the elbows hang beside the trunk at their natural height and
width, and the forearms reach forward over the armrest fronts to the thighs.

How it's built (`occupant/mannequin.py`):
- **One rigid body, no joints.**
- **Visuals:** smooth meshes per body part: a torso lofted through cross-sections, an ellipsoid head, tapered
  limbs. These are what a LiDAR or camera sees. Where soft tissue is wider than the chair allows, they overlap it,
  as a real body squeezes in: thighs 12–13 mm into the cushion, hips 6 mm into the armrests.
- **Colliders:** only the surfaces that bear on the chair: a buttocks block and two thigh capsules on the seat, a
  slab on the backrest, two foot plates. Each starts 4 mm clear of the chair, so the body drops onto it and
  settles.
- **No arm colliders**, so the armrests don't help hold him (the cautious choice).
- **Mass:** each body part is solid at uniform density, scaled to its measured mass. The total gives the mass,
  centre of mass and inertia written into the USD.

## Hold-in-place test

`check_on_chair.py` runs every scenario in parallel. The mannequin is dropped onto the seat with no belt and
settles for 4 s. Then:
- an attendant pushes the chair to 1 m/s and stops;
- a turn: 1 m/s on a 1 m radius;
- a tilt back of 8°, held, then lowered;
- ramps, with the chair held still: 1:12 is the ADA maximum (4.8°), 1:8 is found on older sites (7.1°).

Friction for clothing on the vinyl seat is 0.55, the low end of the measured 0.55–0.66. Movement is measured
relative to the chair, from where the mannequin settled. Pass: under 20 mm and 3°.

Two ways of supporting the body bracket the real person:
- **Feet** (`--brace feet`): feet on the footplates. The mannequin's legs are rigid and brace like a strut, so
  this is optimistic.
- **Seat** (`--brace seat`): no foot contact; only the seat and backrest hold him. This is pessimistic.

| Scenario | Feet | Seat only |
|---|---|---|
| Push and stop at 0.54 m/s² (largest measured for attendant pushing) | 2.8 mm, pass | 0.5 mm, pass |
| Hard stop, 2.45 m/s² (0.25 g) | 3.3 mm, pass | 0.9 mm, pass |
| Stop 4 m/s² (harder than an attendant can stop) | 1.6 mm, holds | 1.2 mm, holds |
| Stop 6 m/s² | 3.6 mm, holds | **43 mm, slides** |
| Stop 8 m/s² | 2.5 mm, holds | **129 mm, slides** |
| Turn, 0.8 m/s² sideways | 0.5 mm, pass | 0.5 mm, pass |
| Tilt back 8°, held, lowered | 0.6 mm, pass | 0.6 mm, pass |
| Ramp 1:12 facing down, held | 0.1 mm, pass | 0.1 mm, pass |
| Ramp 1:8 facing down, held | 0.0 mm, pass | 0.0 mm, pass |
| Ramp 1:12 facing up, held | 0.7 mm, pass | 0.2 mm, pass |

Plots: `review/02_hold_test_feet.png`, `review/02_hold_test_seat.png`. Numbers: `results/hold_test_*.json`.

What it means:
- **Normal use is safe without a belt.** The worst realistic case, a hard stop, needs less than half the grip
  the seat provides.
- **Where sliding starts.** On the seat alone he slides between 4 and 6 m/s². Theory for friction 0.55 says about
  5.4 m/s², which also checks the physics. With his feet on the footplates he doesn't slide even at 8 m/s².
  Sudden stops like those come from hitting something, not from an attendant. Staxi itself recommends its
  seatbelt for all transport chairs, and EN 12183 requires one where forward sliding is a risk.
- **An attendant can't tip him back by hand.** Lifting the casters takes **1,259 N (128 kg) pushed down on the
  handle**: the combined centre of mass sits 0.17 m ahead of the rear axle, and the handle is only 0.27 m
  behind it. Curbs will need a ramp or a tipping aid. That's why the tilt test uses a torque on the frame
  rather than a handle force.

Limits of the test:
- **The mannequin can't slump.** Real people slide out by rolling the pelvis forward ("sacral sitting"), which a
  rigid body can't do. The seat-only case is the closer guide for that.
- **The cushion is rigid,** so there's no sinking in, which in reality adds some hold.
- **Friction** was measured at lower seat pressures than 181 kg produces. The test uses the low end of the range.
- **Contact settings.** MuJoCo's soft friction lets a loaded body creep about 0.4 mm/s at the tank-turn setting
  (`impratio` 10). This test uses 100, which removes the creep without changing when sliding starts.
- **Seat slope.** Staxi's two published seat heights (552 mm at the front of the frame, 496 mm at the cushion
  fold) suggest a steeper seat than our scanned model's ~2°. A steeper seat would hold better; re-measure it on
  the real chair.

## Layout

| Path | What |
|---|---|
| `occupant/anthropometry.py` | body measurements per preset, tagged by source |
| `occupant/seat.py` | the Staxi seat, read from its URDF collision shapes and `params.py` |
| `occupant/mannequin.py` | the seated body: visuals, colliders, mass properties |
| `occupant/shapes.py`, `occupant/usd.py` | mesh building blocks; the USD writer |
| `out/obese_180cm_181kg.usda` | the mannequin for Isaac Lab (one rigid body, chair frame) |
| `out/obese_180cm_181kg_seat_only.usda` | the same without foot contact |
| `out/obese_180cm_181kg.stl`, `.json` | visual mesh; mass properties, landmarks, colliders, fit report |
| `tools/build.py` | builds `out/` and the picture |
| `check_on_chair.py` | the hold-in-place test |
| `tests/` | unit tests |
| `docs/research/` | the research: body measurements, Staxi ratings, friction, accelerations, standards |

Adding a body: add an `Anthropometry` preset (e.g. the small and average occupants from the sensor-placement
strategy) to `PRESETS`, then run `tools/build.py --preset <name>`.
