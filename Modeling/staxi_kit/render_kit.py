"""Renders of the Staxi with the LiDAR mount (the point-splat renderer of Modeling/staxi/review_render.py).

    ~/.venvs/wheelchair/bin/python render_kit.py           # from Modeling/staxi_kit/ (the CAD venv)

Writes review/:
    01_staxi_with_lidar.png   six views of the chair with the mount
    02_mount_closeup.png      the sensor and its bracket, and the clamps on the post
    03_with_occupant.png      with the 400 lb occupant seated
    04_hero.png               one large view from behind-right, with the occupant
"""

from __future__ import annotations

import sys
import tempfile
from pathlib import Path

import matplotlib
import numpy as np
import trimesh

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from build123d import export_stl  # noqa: E402

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "staxi"))
from scan_tools import render  # noqa: E402  (Modeling/staxi/scan_tools.py)

import build_kit  # noqa: E402
import kit  # noqa: E402
import kit_params as K  # noqa: E402

REVIEW = HERE / "review"
CHAIR_RGB = {"metal": (0.72, 0.74, 0.78), "cushion": (0.20, 0.30, 0.55), "wheel": (0.22, 0.22, 0.24),
             "fork": (0.55, 0.57, 0.6), "armrest": (0.15, 0.15, 0.15), "stripe_white": (0.93, 0.93, 0.93),
             "stripe_black": (0.08, 0.08, 0.08), "plastic": (0.22, 0.22, 0.24)}
KIT_RGB = {"mount": (0.80, 0.35, 0.12), "plate": (0.78, 0.80, 0.83), "livox": (0.16, 0.16, 0.18)}
OCCUPANT_RGB = (0.80, 0.77, 0.72)


def to_mesh(shape) -> trimesh.Trimesh:
    with tempfile.TemporaryDirectory() as d:
        p = Path(d) / "m.stl"
        export_stl(shape, str(p), tolerance=0.2, angular_tolerance=0.2)
        return trimesh.load(p, force="mesh")


def splats(m: trimesh.Trimesh, density: float, box=None):
    """Surface samples as degenerate triangles + normals (the renderer's input), optionally only inside box."""
    if box is not None:  # triangles overlapping the box (long tube triangles reach in from far away)
        lo, hi = box
        t = m.triangles
        keep = np.all((t.max(1) >= lo) & (t.min(1) <= hi), axis=1)
        if not keep.any():
            return np.zeros((0, 3, 3)), np.zeros((0, 3))
        m = m.submesh([np.flatnonzero(keep)], append=True)
    n = max(int(m.area * density), 1)
    pts, fi = trimesh.sample.sample_surface(m, min(n, 6_000_000), seed=0)
    nrm = m.face_normals[fi]
    if box is not None:
        inside = np.all((pts >= box[0]) & (pts <= box[1]), axis=1)
        pts, nrm = pts[inside], nrm[inside]
    return np.repeat(pts[:, None, :], 3, axis=1), nrm


def scene(meshes, density: float, box=None):
    tris, nrms, cols = [], [], []
    for m, rgb in meshes:
        t, n = splats(m, density, box)
        tris.append(t)
        nrms.append(n)
        cols.append(np.tile(rgb, (len(t), 1)))
    return np.concatenate(tris), np.concatenate(nrms), np.concatenate(cols)


def grid(views, tri, nrm, col, path: Path, title: str, cols: int = 3, res: int = 1000, scale=None, centers=None):
    scales = scale if isinstance(scale, (list, tuple)) else [scale] * len(views)
    rows = int(np.ceil(len(views) / cols))
    fig, axs = plt.subplots(rows, cols, figsize=(9 * cols, 9 * rows))
    for k, (ax, (name, az, el)) in enumerate(zip(np.ravel(axs), views)):
        center = None
        if centers is not None:  # a point to centre on (model frame) -> renderer's (u, v)
            a, e = np.radians(az), np.radians(el)
            fwd = np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)])
            right = np.cross([0, 0, 1], fwd)
            right /= np.linalg.norm(right)
            up = np.cross(fwd, right)
            p = np.asarray(centers[k])
            center = np.array([p @ right, p @ up])
        img, _ = render(tri, nrm, col, az, el, res=res, scale=scales[k], center=center)
        ax.imshow(img)
        ax.set_title(name, fontsize=20)
        ax.axis("off")
    for ax in np.ravel(axs)[len(views):]:
        ax.axis("off")
    fig.suptitle(title, fontsize=22)
    plt.tight_layout(rect=(0, 0, 1, 0.95))
    plt.savefig(path, dpi=45)
    plt.close(fig)
    print("wrote", path, len(tri), "splats")


def main() -> None:
    REVIEW.mkdir(exist_ok=True)
    chair = [(to_mesh(s), CHAIR_RGB[k]) for _, s, k in build_kit.chair_parts(brake_squeezed=True)]
    mount = [(to_mesh(s), KIT_RGB[k]) for _, s, k in kit.parts()]
    occ = trimesh.load(K.OCCUPANT_STL)
    occ.apply_scale(1000.0)
    title = (f"Staxi with the LiDAR mount: sensor upside down at {K.SENSOR_POS[2] / 1000:.2f} m, tilted "
             f"{K.SENSOR_PITCH:.0f} deg forward and {K.SENSOR_ROLL_OUT:.0f} deg outward (orange: mount, grey: plate, "
             "black: Livox Mid-360S)")

    tri, nrm, col = scene(chair + mount, 2.5)
    views = [("front-right 3/4", -35, 20), ("back-right 3/4", -145, 25), ("right side", -90, 0),
             ("front", 0, 0), ("back", 180, 0), ("top", -90, 89.9)]
    grid(views, tri, nrm, col, REVIEW / "01_staxi_with_lidar.png", title)

    # close-ups: the top of the pole with the sensor, and the two clamps on the post
    s = np.array(K.SENSOR_POS)
    top = (s - [190, 140, 150], s + [150, 140, 130])
    tri_t, nrm_t, col_t = scene(chair + mount, 25.0, top)
    clamp_c = np.array([(K.POLE_X - 200) / 2, (K.POLE_Y - 253) / 2, sum(K.CLAMP_Z) / 2])
    low = (clamp_c - [110, 90, 120], clamp_c + [110, 90, 140])
    tri_c, nrm_c, col_c = scene(chair + mount, 25.0, low)
    tri2 = np.concatenate([tri_t, tri_c])
    nrm2 = np.concatenate([nrm_t, nrm_c])
    col2 = np.concatenate([col_t, col_c])
    views2 = [("sensor, from back-right", -140, 25), ("sensor, from the right", -90, 5),
              ("sensor, from front-right, below", -40, -20), ("clamps, from back-right", -140, 20),
              ("clamps, from the right", -90, 0), ("clamps, from behind", 180, 10)]
    centers = [s + [-30, -10, 25]] * 3 + [clamp_c] * 3
    grid(views2, tri2, nrm2, col2, REVIEW / "02_mount_closeup.png",
         "Close-ups: sensor hung under its plate from the pole's arm; two clamps on the right push-handle post "
         "(relieved inboard for the brake bar)", scale=[0.26] * 3 + [0.32] * 3, centers=centers)

    tri4, nrm4, col4 = scene(chair + mount + [(occ, OCCUPANT_RGB)], 4.0)
    fig, ax = plt.subplots(figsize=(16, 16))
    img, _ = render(tri4, nrm4, col4, -130, 18, res=1600)
    ax.imshow(img)
    ax.axis("off")
    ax.set_title("Staxi with the Wheelmo LiDAR mount (prototype): Livox Mid-360S upside down at 1.60 m on a pole "
                 "clamped to the right push handle", fontsize=16)
    plt.tight_layout()
    plt.savefig(REVIEW / "04_hero.png", dpi=100)
    plt.close(fig)
    print("wrote", REVIEW / "04_hero.png")
    del tri4, nrm4, col4

    tri3, nrm3, col3 = scene(chair + mount + [(occ, OCCUPANT_RGB)], 2.5)
    views3 = [("front-right 3/4", -35, 15), ("back-right 3/4", -145, 25), ("right side", -90, 0)]
    grid(views3, tri3, nrm3, col3, REVIEW / "03_with_occupant.png",
         "With the 400 lb, 180 cm occupant: the sensor clears his head and shoulder by 11 cm")


if __name__ == "__main__":
    main()
