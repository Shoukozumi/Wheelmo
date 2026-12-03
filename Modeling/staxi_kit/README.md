# Staxi with the Wheelmo kit

The Staxi from [`../staxi`](../staxi/README.md) with the parts we add to it. For now that's the **LiDAR mount**
from the placement study ([`Simulations/experiments/lidar_placement`](../../Simulations/experiments/lidar_placement/README.md)):
the Livox Mid-360S hung upside down at 1.60 m from a pole clamped to the right push handle. The drive kit and the
cameras join it later. The Staxi model itself isn't copied or changed: this folder builds on `../staxi/model.py`.

![the Staxi with the LiDAR mount](review/04_hero.png)

Status (2026-12-02): built in build123d. All 8 fit checks pass (below); STEP, STL and renders in `out/` and
`review/`. The mount is orange in the renders so it stands out; the real one would be bare or anodised aluminium.

## Quick start

```bash
cd Modeling/staxi_kit
PY=~/.venvs/wheelchair/bin/python         # the CAD environment (../requirements.txt)
$PY build_kit.py                          # checks + out/*.step, *.stl, kit.json (~50 s)
$PY render_kit.py                         # review/*.png (~80 s)
$PY view_kit.py --occupant                # live 3D in VS Code's OCP CAD Viewer (open the viewer first)
```

Needs Livox's official STEP (`../livox_mid360s/source/cad/mid-360S.stp`, fetched by
`../livox_mid360s/tools/fetch_sources.py`) and, for the occupant checks and renders, `../occupant/out/`.

## The mount

| Part | What | Where |
|---|---|---|
| Sensor | Livox Mid-360S (official STEP), dome down | optical centre at x −181, y −253, z 1600 mm: exactly the study's pose (checked to 1e-5) |
| Plate | 100 × 100 × 4 mm aluminium, the sensor's 4 × M3 bolted under it; Livox's minimum heat sink | tipped 5° down at the front and 10° down on the outer side |
| Flange, stub, arm | Ø40 flange screwed to the plate, Ø20 stub along the plate's normal, Ø20 arm (84 mm) to the pole | above the plate, out of the sensor's view |
| Top block | 36 mm cube joining arm and pole | top of the whole mount: **1.70 m** |
| Pole | 25 × 2 mm aluminium tube, vertical, 0.87 m (z 800 to 1665 mm) | just outboard of the right rear post: x −265, y −290 |
| Clamps | two split clamps (z 830 and 915), each an oval jaw round the post, a collar round the pole, a web | relieved on the inboard side, where the brake squeeze bar's arm runs when squeezed |

Aluminium parts 1.14 kg, plus the sensor 0.265 kg.

**Where it differs from the study.** The study modelled the pole rising straight out of the handle corner, which
a real pole can't do: the tube is in the way, and the brake squeeze bar sits just behind the post. Its arms run
2 mm inboard of each post when squeezed. So:
- the pole stands outboard of the post (|y| 290 against the bar's |y| ≤ 240);
- the pole is 91 mm behind-and-outboard of the sensor (the study had 80 mm straight behind), so the narrow wedge
  of view it blocks is about the same (~16°, toward the rear-right);
- the arm and flange put the top at 1.70 m instead of 1.66 m.

The sensor's pose, and so the coverage numbers, are the study's.

## Fit checks (`build_kit.py`; the build stops if one fails)

| Check | Result |
|---|---|
| Sensor pose = the placement study's | axes differ by 4e-7 |
| Under the aircraft-door limit (1.8 m) | top 1.70 m |
| No wider than the rear wheels (±345 mm) | reaches y −312 mm |
| No overlap with the chair | 0 mm³; the clamps grip the post with 0.4 mm clearance |
| Clear of the frame, apart from the clamps' grip | ≥ 16 mm |
| Brake squeeze bar free, parked → squeezed (12.6°) | ≥ 6.0 mm all the way (the system will work the brake) |
| Clear of the 400 lb occupant | 111 mm (the back of his right shoulder) |
| Two kitted chairs stacked at the simulated 462 mm pitch | 294 mm apart at the closest |

## Outputs

| File | What |
|---|---|
| `out/staxi_with_lidar.step` | the chair (one named part per link, brake bar squeezed) + every mount part + the sensor, mm |
| `out/lidar_mount.step` | the mount and the sensor only, for making the bracket |
| `out/staxi_with_lidar_mm.stl`, `out/lidar_mount_mm.stl` | meshes for quick looks (not in git; `build_kit.py` rebuilds them) |
| `out/kit.json` | key dimensions, aluminium masses, every check's numbers |
| `review/01_staxi_with_lidar.png` | six views |
| `review/02_mount_closeup.png` | the sensor under its plate; the clamps on the post, with the brake bar's arm beside them |
| `review/03_with_occupant.png` | three views with the occupant |
| `review/04_hero.png` | one large view from behind-right |

## Not designed yet (it's a sketch for a prototype)

- **Clamp details:** the bolts, nuts and split halves aren't modelled. The relieved jaw grips the post on three
  sides, so it needs a through-bolt or a set screw to stop it turning.
- **Pole stiffness and sway:** not analysed. Keep two clamps, and stiffen the joint at the top block.
- **Cable routing:** the sensor's connector points back toward the pole, so the cable can run down it.
- **Stacking with real chairs:** checked against the simulated stacking pitch only.
- **The rest of the kit:** the drive kit and the cameras.

## Files

| File | What |
|---|---|
| `kit_params.py` | every kit dimension, tagged `[study]`, `[staxi]`, `[S]` (Livox) or `[est]` |
| `kit.py` | the mount and sensor as build123d parts; the brake bar's swept envelope for the clamp relief |
| `build_kit.py` | assembles the chair + kit, runs the checks, writes `out/` |
| `render_kit.py` | renders (the point-splat renderer from `../staxi/scan_tools.py`) |
| `view_kit.py` | OCP CAD Viewer in VS Code |
