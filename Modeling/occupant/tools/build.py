"""Build a mannequin preset on the Staxi seat: USD for Isaac Lab, a mesh, mass properties, a fit report, pictures.

    cd Modeling/occupant
    uv run --project ../../Simulations python tools/build.py                       # default preset
    uv run --project ../../Simulations python tools/build.py --preset obese_180cm_181kg

Writes out/<preset>.usda and out/<preset>_seat_only.usda (no foot contact) (+ .stl, .json) and
review/01_<preset>_on_staxi.png.
The fit report says how far each contact collider starts from the chair, and where the body's visual surface
overlaps the chair (soft tissue squeezed against the armrests, for example).
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import sys
from pathlib import Path

import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from occupant import anthropometry  # noqa: E402
from occupant.mannequin import CLEARANCE, Mannequin, build, collider_meshes  # noqa: E402
from occupant.seat import collider_mesh, staxi_colliders, staxi_seat  # noqa: E402
from occupant.usd import write_usd  # noqa: E402

STAXI_STL = ROOT.parent / "staxi" / "out" / "assembly_mm.stl"


def chair_parts(near: trimesh.Trimesh, margin: float = 0.05):
    """The Staxi's collision shapes near ``near``: (label, mesh)."""
    lo, hi = near.bounds[0] - margin, near.bounds[1] + margin
    out = []
    for i, (link, kind, size, pose) in enumerate(staxi_colliders()):
        m = collider_mesh(kind, size, pose)
        if np.all(m.bounds[0] < hi) and np.all(m.bounds[1] > lo):
            out.append((f"{link}:{kind}{i}", m))
    return out


def part_name(label: str, mesh: trimesh.Trimesh) -> str:
    """A readable name for a chair collider."""
    link = label.split(":")[0]
    if link.startswith("armrest"):
        return "armrest"
    c = mesh.bounds.mean(0)
    if "box" in label:
        return "seat cushion" if mesh.extents[2] < 0.1 else "backrest"
    if c[2] < 0.25 and c[0] > 0.55:
        return "footrest"
    if c[0] > 0.35 and c[2] < 0.55:
        return "front frame"
    if c[0] < -0.05 and c[2] > 0.55:
        return "rear post / handle"
    return "frame"


def fit_report(m: Mannequin) -> dict:
    body = m.mesh()
    parts = chair_parts(body)
    rep = {"colliders": [], "overlaps": []}
    for c, mesh in collider_meshes(m):
        pts = trimesh.sample.sample_surface_even(mesh, 3000)[0]
        best, inside = np.inf, False
        for label, pm in parts:
            if not np.all(pm.bounds[0] - 0.05 < pts.max(0)) or not np.all(pm.bounds[1] + 0.05 > pts.min(0)):
                continue
            if pm.contains(pts).any():
                inside = True
            _, d, _ = trimesh.proximity.closest_point(pm, pts)
            best = min(best, float(d.min()))
        rep["colliders"].append(dict(name=c.name, touches=c.touches, gap_mm=None if inside else best * 1e3,
                                     penetrates=inside))
    for seg in m.segments:
        pts = trimesh.sample.sample_surface_even(seg.mesh, 4000)[0]
        for label, pm in parts:
            if not np.all(pm.bounds[0] < pts.max(0)) or not np.all(pm.bounds[1] > pts.min(0)):
                continue
            ins = pm.contains(pts)
            if ins.any():
                _, d, _ = trimesh.proximity.closest_point(pm, pts[ins])
                rep["overlaps"].append(dict(segment=seg.name, chair=part_name(label, pm), depth_mm=float(d.max() * 1e3)))
    merged = {}
    for o in rep["overlaps"]:
        key = (o["segment"], o["chair"])
        merged[key] = max(merged.get(key, 0.0), o["depth_mm"])
    rep["overlaps"] = [dict(segment=s, chair=c, depth_mm=d) for (s, c), d in sorted(merged.items())]
    return rep


def draw(m: Mannequin, path: Path, title: str) -> None:
    import matplotlib  # noqa: PLC0415

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt  # noqa: PLC0415
    from matplotlib.collections import PolyCollection  # noqa: PLC0415

    chair = trimesh.load(STAXI_STL)
    chair.apply_scale(1e-3)
    # (title, screen axes (right, up), axis pointing at the viewer, its sign): orthographic, painter's order
    views = (("side, from the chair's right", [0, 2], 1, -1), ("front", [1, 2], 0, 1), ("top", [0, 1], 2, 1))
    fig, axes = plt.subplots(1, 3, figsize=(19, 7.5), constrained_layout=True)
    for ax, (name, uv, toward, sign) in zip(axes, views):
        polys, colors, depths = [], [], []
        look = np.zeros(3)
        look[toward] = sign
        for mesh, col in [(chair, (0.62, 0.62, 0.65))] + [(s.mesh, s.color) for s in m.segments]:
            tri = mesh.vertices[mesh.faces]
            shade = 0.55 + 0.45 * np.abs(mesh.face_normals @ look)
            polys.append(tri[:, :, uv])
            colors.append(np.clip(np.outer(shade, col), 0, 1))
            depths.append(-sign * tri[:, :, toward].mean(1))   # distance from the viewer
        polys, colors, depths = np.concatenate(polys), np.concatenate(colors), np.concatenate(depths)
        order = np.argsort(depths)[::-1]                        # farthest first
        ax.add_collection(PolyCollection(polys[order], facecolors=colors[order], edgecolors="none"))
        ax.set_aspect("equal")
        ax.autoscale_view()
        ax.set_title(name)
        ax.grid(alpha=0.2)
    axes[0].set_xlabel("x [m] (forward)")
    axes[0].set_ylabel("z [m]")
    axes[1].set_xlabel("y [m] (the chair's left is on the right)")
    axes[2].set_xlabel("x [m]")
    axes[2].set_ylabel("y [m]")
    fig.suptitle(title, fontsize=12)
    fig.savefig(path, dpi=100)
    plt.close(fig)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--preset", default="obese_180cm_181kg", choices=sorted(anthropometry.PRESETS))
    ap.add_argument("--friction", type=float, default=0.55, help="clothing friction written into the USD")
    args = ap.parse_args()
    a = anthropometry.PRESETS[args.preset]
    seat = staxi_seat()
    m = build(a, seat)
    out, review = ROOT / "out", ROOT / "review"
    out.mkdir(exist_ok=True)
    review.mkdir(exist_ok=True)
    write_usd(m, out / f"{args.preset}.usda", args.friction)
    # variant without foot contact: only the seat and backrest hold the body (check_on_chair.py --brace seat)
    seat_only = dataclasses.replace(m, colliders=[c for c in m.colliders if not c.name.startswith("foot")])
    write_usd(seat_only, out / f"{args.preset}_seat_only.usda", args.friction)
    m.mesh().export(out / f"{args.preset}.stl")
    mp = m.mass_properties
    moments, axes = mp.principal()
    rep = fit_report(m)
    meta = dict(
        preset=args.preset, description=m.description, mass_kg=mp.mass, com_m=mp.com.tolist(),
        inertia_kg_m2=mp.inertia.tolist(), principal_moments=moments.tolist(),
        segments={s.name: round(s.mass, 2) for s in m.segments},
        landmarks={k: np.round(v, 4).tolist() for k, v in m.landmarks.items()},
        colliders=[dict(name=c.name, kind=c.kind, size=list(map(float, c.size)), touches=c.touches) for c in m.colliders],
        clearance_m=CLEARANCE, friction=args.friction, fit=rep,
        visual_bounds_m=m.mesh().bounds.tolist(),
    )
    (out / f"{args.preset}.json").write_text(json.dumps(meta, indent=2))
    print(m.description)
    print(f"mass {mp.mass:.1f} kg, centre of mass {np.round(mp.com, 3)} m (chair frame)")
    lo, hi = m.mesh().bounds
    print(f"body extent: x {lo[0]:.3f}..{hi[0]:.3f}, y {lo[1]:.3f}..{hi[1]:.3f}, z {lo[2]:.3f}..{hi[2]:.3f} m")
    print("contact colliders (gap to the chair before settling):")
    for c in rep["colliders"]:
        gap = "PENETRATES" if c["penetrates"] else f"{c['gap_mm']:.1f} mm"
        print(f"  {c['name']:10s} on the {c['touches']:12s} {gap}")
    print("visual surface overlapping the chair (soft tissue squeezed against it):")
    for o in rep["overlaps"]:
        print(f"  {o['segment']:12s} into the {o['chair']:18s} up to {o['depth_mm']:.0f} mm")
    draw(m, review / f"01_{args.preset}_on_staxi.png", m.description)
    print(f"wrote out/{args.preset}.usda, .stl, .json and review/01_{args.preset}_on_staxi.png")


if __name__ == "__main__":
    main()
