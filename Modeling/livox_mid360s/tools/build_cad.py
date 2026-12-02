"""Official Mid-360S STEP files -> meshes in the sensor frame (metres), plus a check of the frame landmarks.

    ~/.venvs/wheelchair/bin/python -I tools/build_cad.py        # from Modeling/livox_mid360s/ (CAD venv)

Writes livox_mid360s/data/:
    mid360s_body.stl   the housing (Livox's STEP is a surface model: shell, connector, screws; no optics)
    mid360s_fov.stl    Livox's FOV volume: the region between the -7 and +52 deg cones, cut off by a
                       0.93 m sphere. A keep-out volume for brackets and masts.

STEP frame -> sensor frame (both right-handed; derived, Livox doesn't state it):
    STEP: +Y up, body centred on X = Z = 0, mounting face at Y = -25.917 mm, connector on +X.
    Sensor: origin 47.0 mm above the mounting face, +X away from the connector, +Z up.
    x_s = -X,  y_s = +Z,  z_s = Y - 21.083   (mm; the sign of y_s follows from right-handedness)
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import trimesh
from build123d import GeomType, import_step
from OCP.BRepAdaptor import BRepAdaptor_Surface

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from livox_mid360s import specs  # noqa: E402

CAD = ROOT / "source" / "cad"
DATA = ROOT / "livox_mid360s" / "data"
STEP_BASE_Y_MM = -25.917
STEP_ORIGIN_Y_MM = STEP_BASE_Y_MM + 1000.0 * specs.ORIGIN_ABOVE_BASE_M  # 21.083
R = np.array([[-1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 1.0, 0.0]])  # rows: sensor axes in STEP coordinates


def to_sensor(p_mm: np.ndarray) -> np.ndarray:
    """STEP points (mm) -> sensor frame (m)."""
    p = np.asarray(p_mm, dtype=np.float64) - np.array([0.0, STEP_ORIGIN_Y_MM, 0.0])
    return (p @ R.T) / 1000.0


def mesh_of(shape, tol_mm: float, angle_rad: float = 0.5) -> trimesh.Trimesh:
    verts, tris = shape.tessellate(tol_mm, angle_rad)
    v = to_sensor(np.array([(p.X, p.Y, p.Z) for p in verts]))
    return trimesh.Trimesh(v, np.array(tris), process=True)


def check_landmarks(body) -> None:
    """Compare the STEP's mounting features with the manual; stop if the frame is off."""
    bb = body.bounding_box()
    lo, hi = to_sensor([bb.min.X, bb.min.Y, bb.min.Z]), to_sensor([bb.max.X, bb.max.Y, bb.max.Z])
    lo, hi = np.minimum(lo, hi), np.maximum(lo, hi)
    print(f"body bbox in sensor frame [mm]: x {lo[0]*1e3:.1f}..{hi[0]*1e3:.1f}, y {lo[1]*1e3:.1f}..{hi[1]*1e3:.1f}, "
          f"z {lo[2]*1e3:.1f}..{hi[2]*1e3:.1f}")
    assert abs(lo[2] - specs.BASE_Z_M) < 2e-4 and abs(hi[2] - specs.TOP_Z_M) < 2e-4, "base/top height"
    assert abs(lo[0] - specs.CONNECTOR_TIP_X_M) < 3e-4, "connector should stick out toward -x"
    # small vertical bores opening on the mounting face: radius and axis position from the cylinder itself
    # (each bore is split into half-cylinder faces, whose centroids sit off the axis)
    holes = set()
    for f in body.faces():
        if f.geom_type != GeomType.CYLINDER:
            continue
        cyl = BRepAdaptor_Surface(f.wrapped).Cylinder()
        r, p, d = cyl.Radius(), cyl.Location(), cyl.Axis().Direction()
        c = to_sensor([p.X(), p.Y(), p.Z()])
        zc = to_sensor([f.center().X, f.center().Y, f.center().Z])[2]
        if 1.0 <= r <= 1.6 and abs(d.Y()) > 0.99 and zc < specs.BASE_Z_M + 0.006:
            holes.add((round(r, 2), round(c[0] * 1e3, 1) + 0.0, round(c[1] * 1e3, 1) + 0.0))
    holes = sorted(holes)
    print("vertical bores on the mounting face (radius mm, x mm, y mm):", holes)
    m3 = {(x, y) for r, x, y in holes if abs(r - 1.25) < 0.05}
    want = {(round(x * 1e3, 1), round(y * 1e3, 1)) for x, y in specs.M3_HOLES_XY_M}
    assert want == m3, f"M3 holes {sorted(m3)} != {sorted(want)}"
    pin = {(x, y) for r, x, y in holes if abs(r - 1.5) < 0.05}
    assert (0.0, round(specs.LOCATING_HOLE_XY_M[1] * 1e3, 1)) in pin, f"locating hole not at {specs.LOCATING_HOLE_XY_M}"
    slot = sorted(y for x, y in pin if y > 0)
    print(f"locating slot arcs at y = {slot} mm (centre {np.mean(slot):.1f})")
    print("landmarks match specs.py (M3 holes, locating hole, base, top, connector side)")


def main() -> None:
    DATA.mkdir(exist_ok=True)
    body = import_step(CAD / "mid-360S.stp")
    check_landmarks(body)
    m = mesh_of(body, 0.5, 0.8)
    m.export(DATA / "mid360s_body.stl")
    print(f"mid360s_body.stl: {len(m.faces)} triangles, {(DATA / 'mid360s_body.stl').stat().st_size / 1e6:.2f} MB")

    fov = import_step(CAD / "mid-360s_fov.stp")
    big = max(fov.solids(), key=lambda s: s.volume)  # the FOV volume; the rest are copies of the screws
    f = mesh_of(big, 1.0, 0.05)
    f.export(DATA / "mid360s_fov.stl")
    z = f.vertices[:, 2]
    r = np.hypot(f.vertices[:, 0], f.vertices[:, 1])
    print(f"mid360s_fov.stl: {len(f.faces)} triangles, z {z.min():.3f}..{z.max():.3f} m, radius <= {r.max():.3f} m")


if __name__ == "__main__":
    main()
