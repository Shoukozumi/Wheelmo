"""Build the Staxi with the LiDAR mount: STEP (named, coloured parts), STLs, and the fit checks.

    ~/.venvs/wheelchair/bin/python build_kit.py          # from Modeling/staxi_kit/ (the CAD venv, like Modeling/staxi)

Writes out/:
    staxi_with_lidar.step      the chair (one part per link, brake bar squeezed) + the mount + the sensor, mm
    lidar_mount.step           the mount and the sensor only (for making the bracket)
    staxi_with_lidar_mm.stl    the same as one mesh (Windows "3D Viewer")
    lidar_mount_mm.stl         the mount and sensor only
    kit.json                   key dimensions and every check's numbers

Checks (the build stops if one fails):
- the sensor's pose matches the placement study's to 1e-5;
- top <= 1.8 m (aircraft doors); nothing wider than the rear wheels;
- no part of the mount overlaps the chair (the clamps grip the post with 0.5 mm clearance);
- pole and clamps clear the brake squeeze bar by >= 5 mm, from parked to squeezed (the system will work it);
- sensor and bracket clear the 400 lb occupant by >= 10 cm;
- two kitted chairs stacked at the simulated 462 mm pitch don't touch.
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np
import trimesh
from build123d import Color, Compound, Pos, export_step, export_stl
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps

HERE = Path(__file__).resolve().parent
STAXI = HERE.parent / "staxi"
sys.path.insert(0, str(STAXI))
import model as staxi  # noqa: E402  (Modeling/staxi/model.py)
import params as P  # noqa: E402

import kit  # noqa: E402
import kit_params as K  # noqa: E402

OUT = HERE / "out"
STACK_PITCH = 462.0  # [staxi] rear axle to rear axle, two nested chairs (Modeling/staxi stacking test)
CHAIR_COLORS = {"metal": "#c0c2c7", "cushion": "#2a3550", "wheel": "#38383c", "fork": "#8c9199", "armrest": "#262626",
                "stripe_white": "#eeeeee", "stripe_black": "#111111", "plastic": "#38383d"}


def chair_parts(brake_squeezed: bool = True) -> list[tuple[str, object, str]]:
    """The Staxi as [(name, shape in the chair frame, colour key)], grouped like Modeling/staxi/view.py."""
    links = staxi.build(brake_squeezed=brake_squeezed)
    T = staxi.link_world_transforms(links)
    out = []
    for name, L in links.items():
        if name == "base_link":
            metal, cushion = (p[0] for p in L["mass_parts"])
            groups = [(metal, "frame", "metal"), (cushion, "cushion", "cushion")]
        elif "paint" in L:
            groups = [(shape, f"{name}_{i}", mat) for i, (shape, mat) in enumerate(L["paint"])]
        else:
            kind = "wheel" if "wheel" in name else ("fork" if "fork" in name else "armrest")
            groups = [(L["shape"], name, kind)]
        out += [(label, T[name] * shape, kind) for shape, label, kind in groups]
    return out


def gap(a, b) -> float:
    d = BRepExtrema_DistShapeShape(a.wrapped, b.wrapped)
    d.Perform()
    return d.Value()


def overlap_volume(a, b) -> float:
    common = BRepAlgoAPI_Common(a.wrapped, b.wrapped).Shape()
    g = GProp_GProps()
    BRepGProp.VolumeProperties_s(common, g)
    return abs(g.Mass())


def mesh(shape, tol: float = 0.5) -> trimesh.Trimesh:
    v, f = shape.tessellate(tol, 0.3)
    return trimesh.Trimesh(np.array([(p.X, p.Y, p.Z) for p in v]), np.array(f), process=False)


def main() -> None:
    OUT.mkdir(exist_ok=True)
    checks = {}
    fails = []

    def check(name: str, ok: bool, value) -> None:
        checks[name] = {"ok": bool(ok), "value": value}
        print(f"[{'PASS' if ok else 'FAIL'}] {name}: {value}")
        if not ok:
            fails.append(name)

    kit_parts = kit.parts()
    shapes = {n: s for n, s, _ in kit_parts}
    solids = {n: s for n, s in shapes.items() if n != "livox_mid360s"}  # the STEP sensor is a surface model

    axes = kit.sensor_axes()
    err = float(np.abs(axes - np.array(K.SENSOR_AXES)).max())
    check("sensor pose = placement study", err < 1e-5 and True, f"axes differ by {err:.1e}; centre {K.SENSOR_POS} mm")
    summary = kit.mount_summary()
    check("top under the aircraft-door limit", summary["top_mm"] <= K.TOP_LIMIT,
          f"top {summary['top_mm']} mm (limit {K.TOP_LIMIT})")
    check("no wider than the rear wheels", -summary["outermost_y_mm"] <= K.CHAIR_HALF_WIDTH,
          f"reaches y {summary['outermost_y_mm']} mm (wheels at -{K.CHAIR_HALF_WIDTH})")

    chair = chair_parts(brake_squeezed=True)
    frame = next(s for n, s, _ in chair if n == "frame")
    worst = max(overlap_volume(s, frame) for s in solids.values())
    check("no overlap with the chair frame", worst < 1.0, f"largest overlap {worst:.2f} mm3")
    grip = min(gap(shapes[c], frame) for c in ("clamp_low", "clamp_high"))
    rest = min(gap(shapes[n], frame) for n in solids if not n.startswith("clamp"))
    check("bracket clear of the frame (apart from the clamps' grip)", rest >= 5.0,
          f"clamps {grip:.1f} mm from the post; everything else >= {rest:.1f} mm")

    a_sq = P.brake_squeeze_angle()
    brake_gaps = []
    for f in np.linspace(0.0, 1.0, 5):
        bar = Compound(kit.brake_bar(f * a_sq))
        brake_gaps.append(min(gap(s, bar) for n, s in solids.items() if n in ("pole", "clamp_low", "clamp_high")))
    check("brake squeeze bar free (parked -> squeezed)", min(brake_gaps) >= K.MIN_GAP_BRAKE,
          f"closest {min(brake_gaps):.1f} mm over its travel ({math.degrees(a_sq):.1f} deg)")

    from scipy.spatial import cKDTree  # noqa: PLC0415
    occ = trimesh.load(K.OCCUPANT_STL)
    occ.apply_scale(1000.0)
    body = cKDTree(np.vstack([trimesh.sample.sample_surface_even(occ, 400_000, seed=0)[0], occ.vertices]))
    kit_mesh = trimesh.util.concatenate([mesh(s) for s in shapes.values()])
    pts = np.vstack([kit_mesh.vertices, trimesh.sample.sample_surface(kit_mesh, 60_000, seed=0)[0]])
    clear = float(body.query(pts)[0].min())  # to ~3 mm (the body's surface sampling)
    check("clear of the 400 lb occupant", clear >= K.MIN_GAP_OCCUPANT, f"closest {clear:.0f} mm")

    kit_all = Compound([s for s in solids.values()])
    behind = Pos(-STACK_PITCH, 0, 0)
    stack = min(gap(behind * kit_all, frame), gap(behind * kit_all, kit_all), gap(kit_all, behind * frame))
    check("stacks (next chair 462 mm behind)", stack >= 10.0, f"closest {stack:.0f} mm between the two chairs' parts")

    # ---- exports
    labelled = []
    for name, shape, kind in chair:
        shape.label, shape.color = f"staxi_{name}", Color(CHAIR_COLORS[kind])
        labelled.append(shape)
    for name, shape, kind in kit_parts:
        shape.label, shape.color = name, Color(kit.COLORS[kind])
        labelled.append(shape)
    asm = Compound(children=labelled, label="staxi_with_lidar")
    export_step(asm, str(OUT / "staxi_with_lidar.step"))
    export_step(Compound(children=labelled[len(chair):], label="lidar_mount"), str(OUT / "lidar_mount.step"))
    stl = dict(tolerance=0.1, angular_tolerance=0.2)  # 0.1 mm: plenty for viewing, and small files
    export_stl(Compound([s for _, s, _ in chair] + [s for _, s, _ in kit_parts]), str(OUT / "staxi_with_lidar_mm.stl"),
               **stl)
    export_stl(Compound([s for _, s, _ in kit_parts]), str(OUT / "lidar_mount_mm.stl"), **stl)
    masses = {n: round(s.volume * 2.70e-6, 3) for n, s in solids.items()}  # aluminium, kg
    (OUT / "kit.json").write_text(json.dumps({"summary": summary, "aluminium_kg": masses,
                                              "aluminium_total_kg": round(sum(masses.values()), 3),
                                              "livox_kg": 0.265, "checks": checks}, indent=1))
    print(f"[INFO] wrote {OUT}: staxi_with_lidar.step, lidar_mount.step, staxi_with_lidar_mm.stl, "
          "lidar_mount_mm.stl, kit.json")
    print(f"[INFO] {summary}; aluminium {sum(masses.values()):.2f} kg + sensor 0.265 kg")
    if fails:
        raise SystemExit(f"{len(fails)} check(s) failed: {fails}")


if __name__ == "__main__":
    main()
