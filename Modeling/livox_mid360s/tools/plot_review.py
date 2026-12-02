"""Review images that don't need the simulator: the body and its frame, and the scan pattern.

    ~/.venvs/wheelchair/bin/python tools/plot_review.py        # from Modeling/livox_mid360s/ (needs matplotlib, trimesh)

Writes review/00_body_and_frame.png and review/01_scan_pattern.png.
"""

from __future__ import annotations

import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import trimesh  # noqa: E402
from matplotlib.collections import PolyCollection  # noqa: E402
from matplotlib.patches import Circle  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from livox_mid360s import pattern, specs  # noqa: E402

REVIEW = ROOT / "review"
AXIS_COLORS = {"x": "tab:red", "y": "tab:green", "z": "tab:blue"}


def draw_view(ax, mesh: trimesh.Trimesh, view: str) -> None:
    """Orthographic view of the mesh in mm. view: 'side' (looking along +y: x right, z up), 'front' (looking
    along +x at the connector: -y right, z up), 'bottom' (x right, y up: as seen from above)."""
    v, f, n = mesh.vertices * 1e3, mesh.faces, mesh.face_normals
    if view == "side":
        uv, depth, look = v[:, [0, 2]], v[:, 1], np.array([0, -1, 0])
    elif view == "front":
        uv, depth, look = np.c_[-v[:, 1], v[:, 2]], v[:, 0], np.array([1, 0, 0])
    else:  # bottom, seen from below: x right, y up on the page
        uv, depth, look = v[:, [0, 1]], -v[:, 2], np.array([0, 0, -1])
    order = np.argsort(depth[f].mean(1))[::-1] if view != "bottom" else np.argsort(-depth[f].mean(1))
    shade = 0.45 + 0.5 * np.abs(n[order] @ look)
    ax.add_collection(PolyCollection(uv[f[order]], facecolors=np.c_[shade, shade, shade * 1.02].clip(0, 1),
                                     edgecolors="none"))
    ax.set_aspect("equal")
    ax.autoscale_view()


def body_figure() -> None:
    mesh = trimesh.load(pattern.DATA_DIR / "mid360s_body.stl")
    fig, axes = plt.subplots(1, 3, figsize=(17, 6.2), constrained_layout=True)

    ax = axes[0]
    draw_view(ax, mesh, "side")
    for e, apex_below in ((specs.VFOV_DEG[1], specs.FOV_APEX_BELOW_O_M[52.0]), (specs.VFOV_DEG[0], specs.FOV_APEX_BELOW_O_M[-7.0])):
        r = np.array([0, 70])
        for sign in (1, -1):
            ax.plot(sign * r * np.cos(np.radians(e)), -apex_below * 1e3 + r * np.sin(np.radians(e)), "--",
                    color="tab:orange", lw=1)
    ax.text(48, 60, "+52 deg", color="tab:orange")
    ax.text(48, -12, "-7 deg", color="tab:orange")
    ax.annotate("", (25, 0), (0, 0), arrowprops=dict(arrowstyle="->", color=AXIS_COLORS["x"], lw=2))
    ax.annotate("", (0, 25), (0, 0), arrowprops=dict(arrowstyle="->", color=AXIS_COLORS["z"], lw=2))
    ax.text(26, 1, "x", color=AXIS_COLORS["x"], fontsize=12)
    ax.text(1, 26, "z", color=AXIS_COLORS["z"], fontsize=12)
    ax.plot(0, 0, "ko", ms=5)
    ax.annotate("O, the point-cloud origin:\n47.0 mm above the mounting face", (0, 0), (-75, 35),
                arrowprops=dict(arrowstyle="->"), fontsize=9)
    ax.axhline(specs.BASE_Z_M * 1e3, color="k", lw=0.8)
    ax.text(-75, specs.BASE_Z_M * 1e3 - 6, "mounting face z = -47.0", fontsize=9)
    ax.annotate("M12 connector\n(cable exits toward -x)", (specs.CONNECTOR_TIP_X_M * 1e3, specs.CONNECTOR_AXIS_Z_M * 1e3),
                (-80, -75), arrowprops=dict(arrowstyle="->"), fontsize=9)
    ax.set_xlim(-85, 85)
    ax.set_ylim(-85, 75)
    ax.set_title("Side view (looking along +y), mm. Dashes: the FOV edges")

    ax = axes[1]
    draw_view(ax, mesh, "front")
    ax.annotate("", (-25, 0), (0, 0), arrowprops=dict(arrowstyle="->", color=AXIS_COLORS["y"], lw=2))
    ax.annotate("", (0, 25), (0, 0), arrowprops=dict(arrowstyle="->", color=AXIS_COLORS["z"], lw=2))
    ax.text(-31, 1, "y", color=AXIS_COLORS["y"], fontsize=12)
    ax.text(1, 26, "z", color=AXIS_COLORS["z"], fontsize=12)
    ax.plot(0, 0, "ko", ms=5)
    ax.plot(-np.array(specs.IMU_POS_M[1]) * 1e3, specs.IMU_POS_M[2] * 1e3, "s", color="tab:purple", ms=7)
    ax.text(-specs.IMU_POS_M[1] * 1e3 - 4, specs.IMU_POS_M[2] * 1e3 + 4, "IMU", color="tab:purple", ha="right")
    ax.set_xlim(-60, 60)
    ax.set_ylim(-60, 30)
    ax.set_title("Back view (looking along +x, at the connector)")

    ax = axes[2]
    draw_view(ax, mesh, "bottom")
    for x, y in specs.M3_HOLES_XY_M:
        ax.add_patch(Circle((x * 1e3, y * 1e3), 1.25, color="tab:blue"))
        ax.text(x * 1e3, y * 1e3 + 2.5, "M3", ha="center", fontsize=8, color="tab:blue")
    hx, hy = specs.LOCATING_HOLE_XY_M
    sx, sy = specs.LOCATING_SLOT_XY_M
    ax.add_patch(Circle((hx * 1e3, hy * 1e3), 1.5, color="tab:red"))
    ax.plot([sx * 1e3, sx * 1e3], [sy * 1e3 - 1, sy * 1e3 + 1], color="tab:red", lw=6, solid_capstyle="round")
    ax.text(hx * 1e3 + 3, hy * 1e3 - 1, "locating hole dia 3", fontsize=8, color="tab:red")
    ax.text(sx * 1e3 + 3, sy * 1e3 - 1, "locating slot 3 wide", fontsize=8, color="tab:red")
    ax.annotate("", (25, 0), (0, 0), arrowprops=dict(arrowstyle="->", color=AXIS_COLORS["x"], lw=2))
    ax.annotate("", (0, 25), (0, 0), arrowprops=dict(arrowstyle="->", color=AXIS_COLORS["y"], lw=2))
    ax.text(26, 1, "x", color=AXIS_COLORS["x"], fontsize=12)
    ax.text(1, 26, "y", color=AXIS_COLORS["y"], fontsize=12)
    ax.set_xlim(-45, 40)
    ax.set_ylim(-40, 40)
    ax.set_title("Mounting face, x/y as seen from above (holes at x +-24, y +-18)")
    fig.suptitle("Livox Mid-360S, from Livox's official STEP (2026-04-15), in the sensor frame", fontsize=13)
    fig.savefig(REVIEW / "00_body_and_frame.png", dpi=110)
    plt.close(fig)


def pattern_figure() -> None:
    p = pattern.load()                      # recorded from our unit
    tab = pattern.load(pattern.TABLE_FILE)  # Livox's Mid-360 table, the earlier stand-in
    fig, axes = plt.subplots(2, 2, figsize=(16, 9), constrained_layout=True)
    colors = np.array(["tab:blue", "tab:orange", "tab:green", "tab:red"])
    ax = axes[0, 0]
    idx = np.arange(round(0.1 / p.ray_period_s))
    ax.scatter(p.azimuth_deg[idx], p.elevation_deg[idx], s=0.8, c=colors[pattern.beam(idx)], linewidths=0)
    ax.set_title(f"0.1 s = one frame, {len(idx):,} rays (colour = beam 0-3): "
                 f"{pattern.coverage(p, 0.1) * 100:.0f} % of 0.5 deg cells hit")
    ax = axes[0, 1]
    idx = np.arange(round(1.0 / p.ray_period_s))
    counts, xe, ye = np.histogram2d(p.azimuth_deg[idx], p.elevation_deg[idx],
                                    bins=(np.arange(0, 360.01, 0.5), np.arange(-8.5, 54.01, 0.5)))
    im = ax.pcolormesh(xe, ye, counts.T, cmap="magma", vmax=np.percentile(counts, 99), rasterized=True)
    fig.colorbar(im, ax=ax, label="rays per 0.5 x 0.5 deg cell")
    starts, lo, hi = pattern.elevation_edges(p)
    for edge in (lo, hi):
        ax.stairs(edge, np.r_[starts, 360.0], color="tab:cyan", lw=1.5, baseline=None)
    ax.set_title(f"1 s = {len(idx):,} rays: {pattern.coverage(p, 1.0) * 100:.0f} % of cells hit (black = not yet); "
                 "cyan: FOV edges per 30 deg (0.1 / 99.9 %), tilted ~1.3 deg", fontsize=10)
    for ax in axes[0]:
        ax.set_xlim(0, 360)
        ax.set_ylim(-10, 55)
        ax.set_xlabel("azimuth [deg]")
        ax.set_ylabel("elevation [deg]")
    ax = axes[1, 0]
    t = np.linspace(0.02, 2.0, 50)
    ax.plot(t, [pattern.coverage(p, x) * 100 for x in t], label="twin: recorded from our unit")
    ax.plot(t, [pattern.coverage(tab, x) * 100 for x in t], "--", color="0.5", label="Livox's Mid-360 table (earlier stand-in)")
    t_l, c_l = zip(*specs.LIVOX_COVERAGE_CURVE.items())
    ax.plot(t_l, np.array(c_l) * 100, "o", color="k", label="Livox manual 2.2 (read off the plot)")
    ax.set_xlabel("integration time [s]")
    ax.set_ylabel("FOV coverage [%]")
    ax.set_ylim(0, 100)
    ax.grid(alpha=0.3)
    ax.legend()
    ax.set_title("Coverage vs integration time (the 4 s pattern file wraps with a random turn)")
    ax = axes[1, 1]
    bins = np.arange(-8.5, 54.5, 1.0)
    h, _ = np.histogram(p.elevation_deg, bins)
    centre = 0.5 * (bins[1:] + bins[:-1])
    per_solid_angle = h / np.cos(np.radians(centre))
    ax.bar(centre, per_solid_angle / per_solid_angle.mean(), width=0.9)
    ax.set_xlabel("elevation [deg]")
    ax.set_ylabel("point density per solid angle (mean = 1)")
    ax.set_title("Point density per solid angle by elevation (recorded pattern)")
    fig.suptitle("Mid-360S scan pattern recorded from our unit (SN ARMCP8L0030814, 2026-12-01): 800,000 rays, 4 s",
                 fontsize=13)
    fig.savefig(REVIEW / "01_scan_pattern.png", dpi=110)
    plt.close(fig)


if __name__ == "__main__":
    REVIEW.mkdir(exist_ok=True)
    body_figure()
    pattern_figure()
    print(f"wrote {REVIEW / '00_body_and_frame.png'} and {REVIEW / '01_scan_pattern.png'}")
