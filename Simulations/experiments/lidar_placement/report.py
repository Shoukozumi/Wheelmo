"""LiDAR placement: turn run.py's maps into the answer (lowest and recommended mount, plots, summary).

    uv run python experiments/lidar_placement/report.py            # from Simulations/, after run.py

Requirement levels (README "Requirements"), per speed's front zone; a candidate passes if it also fits the limits
(top <= 1.95 m, >= 10 cm from the occupant):
- low test pieces (leg, lying person, queue post) seen with >= 3 points in >= 95 % of 0.2 s windows, averaged over
  every position in the zone;
- high pieces (table edge, wall fixture, head-height edge) in >= 90 %;
- floor: >= 90 % of the zone's 10 cm cells get a point in each 0.2 s window;
- floor gap: the floor across the chair's width is seen (>= half of each 10 cm row's cells within 1 s) from at most
  0.30 m past the occupant's toes.
**Robust** = passes with >= 5 points instead of 3 (thin, dark objects return ~70 % of rays: our unit, 3 cm pole)
and its neighbours 5 cm higher and lower pass too. **Recommended** = the lowest robust mount that also passes with
5 deg less and 5 deg more forward tilt (forgiving of how it's bolted on); among those, the one that sees the weaker
side of the chair best (no single high LiDAR covers the floor right beside the chair).
"""

from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))
sys.path.insert(0, str(HERE))
import placement as pl  # noqa: E402
import scoring as sc  # noqa: E402

PASS_LOW, PASS_HIGH, PASS_FLOOR, PASS_GAP = 0.95, 0.90, 0.90, 0.30
LOW = ("leg", "lying person", "queue post")
HIGH = ("table edge", "wall fixture", "head-height edge")
SPEEDS = tuple(pl.SPEEDS)                    # "1.0 m/s", "6 km/h"
ZONES = tuple(pl.zones())                    # front x2, left, right, rear
RING_OPEN = 50                               # rays per second that make a 10 deg sector "open"

# palette (dataviz reference): surface, ink, muted, grid; series blue, orange, aqua, and a fourth for families
SURFACE, INK, INK2, MUTED, GRID = "#fcfcfb", "#0b0b0b", "#52514e", "#8a8984", "#e4e3df"
SERIES = ("#2a78d6", "#eb6834", "#1baf7a", "#8a5cc2")


def load(out: Path, tag: str):
    """The maps of every seed run for this case, pooled (averaging the per-window fractions = one longer scan)."""
    files = [out / f"maps_{tag}.npz"] + sorted(out.glob(f"maps_{tag}_seed*.npz"))
    runs = [np.load(f) for f in files if f.exists()]
    m = {k: runs[0][k] for k in runs[0].files}
    for k in ("floor_0.2s", "floor_1s", "pieces_3", "pieces_5"):
        m[k] = np.mean([r[k].astype(np.float32) for r in runs], axis=0).astype(np.float16)
    m["stops"] = np.sum([r["stops"] for r in runs], axis=0)
    m["ring"] = np.mean([r["ring"] for r in runs], axis=0)
    m["seeds"] = len(runs)
    cands = json.loads((out / f"candidates_{tag}.json").read_text())
    return m, cands


def metrics(m, cands: list[dict]) -> list[dict]:
    """One row of numbers per candidate."""
    z = pl.zones()
    allowed = pl.piece_allowed()
    ext = pl.chair_extent()
    xs, ys = pl.cell_centres()
    seconds = float(m["seconds"])
    ahead = xs > ext["front"]
    width = np.abs(ys) <= ext["half_width"]
    stops = m["stops"].astype(np.float64)
    stops /= np.maximum(stops.sum(1, keepdims=True), 1)
    ring_open = (m["ring"] / seconds >= RING_OPEN).mean(1)
    rows = []
    C = len(cands)
    for start in range(0, C, 512):
        sl = slice(start, min(C, start + 512))
        f02 = m["floor_0.2s"][sl].astype(np.float32)
        f1 = m["floor_1s"][sl].astype(np.float32)
        p3 = m["pieces_3"][sl].astype(np.float32)
        p5 = m["pieces_5"][sl].astype(np.float32)
        cols = {}
        for zn, mask in z.items():
            cols[f"floor_{zn}"] = f02[:, mask].mean(1)
            cols[f"floor1s_{zn}"] = f1[:, mask].mean(1)
            for k, piece in enumerate(pl.PIECES):
                cells = mask & allowed[k]
                cols[f"{piece.name}_{zn}"] = p3[:, k][:, cells].mean(1)
                cols[f"{piece.name}_{zn}_5pts"] = p5[:, k][:, cells].mean(1)
        row_cov = f1[:, ahead][:, :, width].mean(2)           # (c, rows ahead): floor seen within 1 s
        first = np.argmax(row_cov >= 0.5, axis=1)
        seen = (row_cov >= 0.5).any(1)
        gap = np.where(seen, xs[ahead][first] - pl.CELL / 2 - ext["front"], np.inf)
        for i in range(sl.stop - sl.start):
            c = cands[start + i]
            r = {k: c[k] for k in ("site", "height", "inverted", "pitch", "roll", "yaw", "name", "top_m",
                                   "occupant_clearance_m", "feasible", "fits_aircraft_doors")}
            r.update({k: float(v[i]) for k, v in cols.items()})
            r["floor_gap_m"] = float(max(gap[i], 0.0))
            r["ring_open"] = float(ring_open[start + i])
            for s in (sc.STOP_CHAIR, sc.STOP_OCCUPANT, sc.STOP_BRACKET):
                r[f"rays_on_{sc.STOP_NAMES[s]}"] = float(stops[start + i, s])
            rows.append(r)
    for r in rows:
        for speed in SPEEDS:
            r[f"pass_{speed}"] = passes(r, speed, "")
            r[f"pass5_{speed}"] = passes(r, speed, "_5pts")
            r[f"score_{speed}"] = front_score(r, speed)
    return rows


def passes(r: dict, speed: str, suffix: str) -> bool:
    zn = f"front {speed}"
    return bool(r["feasible"] and all(r[f"{p}_{zn}{suffix}"] >= PASS_LOW for p in LOW)
                and all(r[f"{p}_{zn}{suffix}"] >= PASS_HIGH for p in HIGH)
                and r[f"floor_{zn}"] >= PASS_FLOOR and r["floor_gap_m"] <= PASS_GAP)


def front_score(r: dict, speed: str) -> float:
    """How close to passing: the worst requirement as a fraction of its level (>= 1 = passes)."""
    zn = f"front {speed}"
    parts = [r[f"{p}_{zn}"] / PASS_LOW for p in LOW] + [r[f"{p}_{zn}"] / PASS_HIGH for p in HIGH]
    parts += [r[f"floor_{zn}"] / PASS_FLOOR, PASS_GAP / max(r["floor_gap_m"], 1e-3)]
    return float(min(min(parts), 1.5))


def side_score(r: dict) -> float:
    """Tie-breaker: the weaker side's low obstacles (what the chair turns into)."""
    return min(np.mean([r[f"{p}_{s}"] for p in LOW]) for s in ("left", "right"))


def orientation_key(r: dict) -> tuple:
    return (r["site"], r["inverted"], r["pitch"], r["roll"], r["yaw"])


def choose(rows: list[dict], speed: str) -> dict:
    """The lowest passing mount, the lowest robust one, and the recommended one (robust and tolerant)."""
    by_key = {(r["site"], r["inverted"], r["pitch"], r["roll"], r["yaw"], round(r["height"], 3)): r for r in rows}

    def neighbour(r, dh=0.0, dpitch=0.0):
        return by_key.get((r["site"], r["inverted"], r["pitch"] + dpitch, r["roll"], r["yaw"],
                           round(r["height"] + dh, 3)))

    def robust(r):
        if not r[f"pass5_{speed}"]:
            return False
        return all(n is None or n[f"pass_{speed}"] for n in (neighbour(r, dh=-0.05), neighbour(r, dh=0.05)))

    def tolerant(r):  # also passes 5 deg less and more forward tilt
        return all(n is not None and n[f"pass_{speed}"] for n in (neighbour(r, dpitch=-5.0), neighbour(r, dpitch=5.0)))

    def best(cands):
        return max(cands, key=lambda r: (side_score(r), r["ring_open"], -r["top_m"])) if cands else None

    passing = [r for r in rows if r[f"pass_{speed}"]]
    rob = [r for r in passing if robust(r)]
    tol = [r for r in rob if tolerant(r)]
    out = {"passing": len(passing), "robust": len(rob), "robust_and_tolerant": len(tol)}
    for key, pool in (("lowest", passing), ("lowest_robust", rob), ("recommended", tol)):
        if pool:
            h = min(r["height"] for r in pool)
            out[key] = best([r for r in pool if r["height"] == h])
    out["best_overall"] = max(rows, key=lambda r: (r["feasible"], r[f"score_{speed}"], side_score(r)))
    return out


def family(r: dict) -> str:
    return f"{r['site']}, {'upside down' if r['inverted'] else 'upright'}"


def per_height(rows: list[dict], speed: str) -> dict[str, list[tuple[float, float, bool]]]:
    """For each family: (height, best front score, any feasible) per height."""
    out: dict[str, dict[float, list]] = {}
    for r in rows:
        out.setdefault(family(r), {}).setdefault(r["height"], []).append(r)
    res = {}
    for fam, hs in out.items():
        pts = []
        for h in sorted(hs):
            feas = [r for r in hs[h] if r["feasible"]]
            pool = feas or hs[h]
            pts.append((h, max(r[f"score_{speed}"] for r in pool), bool(feas)))
        res[fam] = pts
    return res


# ---------------------------------------------------------------------------------------------- plots


def _style(ax):
    ax.set_facecolor(SURFACE)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(MUTED)
    ax.tick_params(colors=INK2, labelsize=9)
    ax.grid(color=GRID, lw=0.8)
    ax.set_axisbelow(True)


def plot_heights(rows: list[dict], path: Path, tag: str) -> None:
    import matplotlib  # noqa: PLC0415
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt  # noqa: PLC0415
    fig, axes = plt.subplots(1, 2, figsize=(13, 4.8), facecolor=SURFACE, sharey=True)
    fams = ("right, upside down", "right, upright", "centre, upside down", "centre, upright")
    for ax, speed in zip(axes, SPEEDS):
        _style(ax)
        ph = per_height(rows, speed)
        for color, fam in zip(SERIES, fams):
            if fam not in ph:
                continue
            h, s, feas = map(np.array, zip(*ph[fam]))
            ax.plot(h, s, color=color, lw=2, label=fam)
            ax.scatter(h[feas], s[feas], s=22, color=color, zorder=3, edgecolor=SURFACE, lw=1)
            ax.scatter(h[~feas], s[~feas], s=22, facecolor=SURFACE, edgecolor=color, zorder=3, lw=1.2)
        ax.axhline(1.0, color=INK2, lw=1, ls="--")
        ax.text(1.105, 1.01, "passes", color=INK2, fontsize=8, va="bottom")
        ax.set_xlabel("sensor height above the floor [m]", color=INK2)
        ax.set_title(f"Ahead, at {speed}", color=INK, fontsize=11, loc="left")
    axes[0].set_ylabel("best candidate's worst requirement\n(fraction of its pass level)", color=INK2)
    axes[0].legend(frameon=False, fontsize=9, loc="lower right")
    fig.suptitle(f"Best mount at each height ({'with the 400 lb occupant' if tag == 'occupant' else 'empty chair'}); "
                 "hollow = fails the height or occupant-clearance limit", color=INK, fontsize=11, x=0.01, ha="left")
    fig.tight_layout()
    fig.savefig(path, dpi=110, facecolor=SURFACE)
    plt.close(fig)


def plot_maps(m, idx: int, r: dict, path: Path, title: str) -> None:
    import matplotlib  # noqa: PLC0415
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt  # noqa: PLC0415
    from matplotlib.colors import LinearSegmentedColormap  # noqa: PLC0415
    cmap = LinearSegmentedColormap.from_list("seen", ["#f4f3f0", "#b9d3f1", SERIES[0], "#123d73"])
    outline = pl.chair_outline()
    zones = pl.zones()
    allowed = pl.piece_allowed()
    ext = [pl.RASTER_X[0], pl.RASTER_X[1], pl.RASTER_Y[0], pl.RASTER_Y[1]]
    panels = [("floor: seen per 0.2 s", m["floor_0.2s"][idx].astype(float), None)]
    for name in ("leg", "lying person", "table edge"):
        k = [p.name for p in pl.PIECES].index(name)
        panels.append((f"{name}: seen (>= 3 points) per 0.2 s", m["pieces_3"][idx, k].astype(float), allowed[k]))
    fig, axes = plt.subplots(1, 4, figsize=(18, 3.7), facecolor=SURFACE)
    pos = pl.mount_pos(pl.Candidate(r["site"], r["height"], r["inverted"], r["pitch"], r["roll"], r["yaw"]))
    for ax, (label, img, mask) in zip(axes, panels):
        ax.set_facecolor(SURFACE)
        show = np.ma.masked_where(~mask, img) if mask is not None else img
        im = ax.imshow(show.T, origin="lower", extent=ext, cmap=cmap, vmin=0, vmax=1, interpolation="nearest")
        ax.fill(*outline.exterior.xy, color="#d9d7d2", ec=INK2, lw=0.8)
        for zn, color in (("front 6 km/h", SERIES[1]), ("front 1.0 m/s", SERIES[1]), ("left", SERIES[2]),
                          ("right", SERIES[2]), ("rear", MUTED)):
            ax.contour(*pl.cell_centres(), zones[zn].T.astype(float), levels=[0.5], colors=[color], linewidths=1.0)
        ax.plot(pos[0], pos[1], marker="*", ms=12, color=SERIES[1], mec=INK, mew=0.6)
        ax.set_xlim(ext[0], ext[1])
        ax.set_ylim(ext[2], ext[3])
        ax.set_aspect("equal")
        ax.set_title(label, color=INK, fontsize=10, loc="left")
        ax.tick_params(colors=INK2, labelsize=8)
        for s in ax.spines.values():
            s.set_color(MUTED)
    fig.colorbar(im, ax=axes, fraction=0.012, pad=0.01, label="share of 0.2 s windows")
    fig.suptitle(title, color=INK, fontsize=11, x=0.01, ha="left")
    fig.savefig(path, dpi=110, facecolor=SURFACE, bbox_inches="tight")
    plt.close(fig)


def plot_requirements(m, idx: int, r: dict, path: Path) -> None:
    """Bird's-eye: the requirement zones with their sizes, then how mount ``idx`` covers the floor and low obstacles."""
    import matplotlib  # noqa: PLC0415
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt  # noqa: PLC0415
    from matplotlib.colors import LinearSegmentedColormap  # noqa: PLC0415
    cmap = LinearSegmentedColormap.from_list("seen", ["#f4f3f0", "#b9d3f1", SERIES[0], "#123d73"])
    zones, allowed, outline = pl.zones(), pl.piece_allowed(), pl.chair_outline()
    ext_c = pl.chair_extent()
    xs, ys = pl.cell_centres()
    extent = [pl.RASTER_X[0], pl.RASTER_X[1], pl.RASTER_Y[0], pl.RASTER_Y[1]]
    pos = pl.mount_pos(pl.Candidate(r["site"], r["height"], r["inverted"], r["pitch"], r["roll"], r["yaw"]))
    low_k = [k for k, p in enumerate(pl.PIECES) if p.name in LOW]
    low = np.mean([np.ma.masked_where(~allowed[k], m["pieces_3"][idx, k].astype(float)) for k in low_k], axis=0)
    fig, axes = plt.subplots(1, 3, figsize=(21, 4.9), facecolor=SURFACE)
    zone_style = (("front 6 km/h", "#f6c9b3", "ahead at 6 km/h"), ("front 1.0 m/s", "#eb8f66", "ahead at 1 m/s"),
                  ("left", "#bfe6d4", "turning, left"), ("right", "#bfe6d4", "turning, right"),
                  ("rear", "#dcdad5", "behind"))
    for ax in axes:
        ax.set_facecolor(SURFACE)
        ax.set_xlim(extent[0], extent[1])
        ax.set_ylim(extent[2], extent[3])
        ax.set_aspect("equal")
        ax.tick_params(colors=INK2, labelsize=9)
        for s in ax.spines.values():
            s.set_color(MUTED)
    ax = axes[0]
    for zn, color, _ in zone_style:
        img = np.where(zones[zn], 1.0, np.nan)
        ax.imshow(img.T, origin="lower", extent=extent, cmap=LinearSegmentedColormap.from_list("z", [color, color]),
                  interpolation="nearest")
    ax.fill(*outline.exterior.xy, color="#c9c6bf", ec=INK2, lw=0.8)
    front, hw = ext_c["front"], ext_c["half_width"]
    w = hw + pl.SIDE_MARGIN
    for x_end, label in ((front + pl.SPEEDS["1.0 m/s"], "1.4 m: stop at 1 m/s + margins"),
                         (front + pl.SPEEDS["6 km/h"], "2.5 m: stop at 6 km/h + margins")):
        y = -0.82 if "1 m/s" in label else -0.98
        ax.annotate("", (min(x_end, pl.RASTER_X[1]), y), (front, y), arrowprops=dict(arrowstyle="<->", color=INK, lw=1))
        ax.text((front + min(x_end, pl.RASTER_X[1])) / 2, y + 0.03, label, ha="center", fontsize=8.5, color=INK)
    ax.annotate("", (2.75, w), (2.75, -w), arrowprops=dict(arrowstyle="<->", color=INK, lw=1))
    ax.text(2.8, 0.0, "chair width\n+ 0.3 m\neach side", fontsize=8.5, color=INK, va="center")
    th = np.radians(60)
    ax.annotate("", (pl.TURN_R * np.cos(th), pl.TURN_R * np.sin(th)), (0, 0),
                arrowprops=dict(arrowstyle="->", color=INK, lw=1))
    ax.text(0.55, 0.98, "spot-turn reach 0.74 m + 0.3 m", fontsize=8.5, color=INK, va="top")
    ax.annotate("", (ext_c["rear"] - pl.REAR_DEPTH, -0.7), (ext_c["rear"], -0.7),
                arrowprops=dict(arrowstyle="<->", color=INK, lw=1))
    ax.text(ext_c["rear"] - pl.REAR_DEPTH / 2, -0.66, "0.75 m", ha="center", fontsize=8.5, color=INK)
    ax.axvline(front, color=INK2, lw=0.8, ls=":")
    ax.text(front + 0.02, 1.02, "toes", fontsize=8.5, color=INK2)
    ax.plot(pos[0], pos[1], marker="*", ms=13, color=SERIES[1], mec=INK, mew=0.6)
    legend = [("ahead at 1 m/s", zone_style[1][1]), ("ahead at 6 km/h", zone_style[0][1]),
              ("beside: what a turn sweeps", zone_style[2][1]), ("behind (reversing)", zone_style[4][1])]
    ax.legend([plt.Rectangle((0, 0), 1, 1, color=c) for _, c in legend], [n for n, _ in legend], frameon=False,
              fontsize=8.5, loc="upper center", bbox_to_anchor=(0.5, -0.1), ncol=4)
    ax.set_title("The zones (from above; chair + occupant in grey, star = sensor)", color=INK, fontsize=11, loc="left")

    def zone_numbers(ax, values):
        for zn, (tx, ty), label in (("front 1.0 m/s", (1.45, 0.7), "1 m/s"), ("front 6 km/h", (2.85, 0.7), "6 km/h"),
                                    ("left", (0.1, 0.9), "left"), ("right", (0.1, -0.98), "right"),
                                    ("rear", (-0.72, 0.7), "behind")):
            ax.text(tx, ty, f"{label} {values[zn] * 100:.0f} %", ha="center", fontsize=9.5, color=INK, weight="bold",
                    bbox=dict(facecolor=SURFACE, edgecolor="none", alpha=0.8, pad=1))
        for zn, color, _ in zone_style:
            ax.contour(xs, ys, zones[zn].T.astype(float), levels=[0.5], colors=[MUTED], linewidths=0.8)
        ax.fill(*outline.exterior.xy, color="#c9c6bf", ec=INK2, lw=0.8)
        ax.plot(pos[0], pos[1], marker="*", ms=13, color=SERIES[1], mec=INK, mew=0.6)

    floor = m["floor_0.2s"][idx].astype(float)
    im = axes[1].imshow(floor.T, origin="lower", extent=extent, cmap=cmap, vmin=0, vmax=1, interpolation="nearest")
    zone_numbers(axes[1], {zn: floor[mask].mean() for zn, mask in zones.items()})
    axes[1].set_title("Floor seen (10 cm cells, per 0.2 s)", color=INK, fontsize=11, loc="left")
    axes[2].imshow(low.T, origin="lower", extent=extent, cmap=cmap, vmin=0, vmax=1, interpolation="nearest")
    zone_numbers(axes[2], {zn: float(np.mean([r[f"{p}_{zn}"] for p in LOW])) for zn in zones})
    axes[2].set_title("Low obstacles seen (>= 3 points per 0.2 s)", color=INK, fontsize=11,
                      loc="left")
    fig.colorbar(im, ax=axes[1:], fraction=0.015, pad=0.01, label="share of 0.2 s windows")
    fig.suptitle(f"Requirements and the recommended mount ({r['name']}, 400 lb occupant). Pass: ahead >= 95 % for "
                 "low obstacles, >= 90 % floor; the sides and behind are reported, not required", color=INK,
                 fontsize=11, x=0.01, ha="left")
    fig.savefig(path, dpi=105, facecolor=SURFACE, bbox_inches="tight")
    plt.close(fig)


def _silhouettes(axes: tuple[int, int]):
    """(chair, occupant) outlines projected on a vertical plane: axes (0, 2) = side view, (1, 2) = from behind."""
    import shapely  # noqa: PLC0415
    import trimesh  # noqa: PLC0415
    from shapely.geometry import MultiPoint  # noqa: PLC0415

    from wheelmo_sim.staxi_geometry import link_origins, load_urdf  # noqa: PLC0415

    links, _ = load_urdf()
    origins = link_origins()
    chair = []
    for name, link in links.items():
        for mesh_path in link.meshes:
            for part in trimesh.load(mesh_path).split(only_watertight=False):
                v = part.vertices + origins[name] + [0, 0, sc.CHAIR_Z]
                chair.append(MultiPoint(v[:, list(axes)]).convex_hull)
    occ = [MultiPoint(p.vertices[:, list(axes)]).convex_hull for p in pl.occupant_mesh().split(only_watertight=False)]
    return shapely.union_all(chair), shapely.union_all(occ)


def plot_mount(r: dict, path: Path) -> None:
    """Side view and view from behind: chair, occupant, pole, arm, sensor and its view's edges."""
    import matplotlib  # noqa: PLC0415
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt  # noqa: PLC0415
    sys.path.insert(0, str(HERE.parents[2] / "Modeling" / "livox_mid360s"))
    from livox_mid360s import pattern  # noqa: PLC0415

    c = pl.Candidate(r["site"], r["height"], r["inverted"], r["pitch"], r["roll"], r["yaw"])
    q, o = pl.mount_quat(c), pl.mount_pos(c) + [0, 0, sc.CHAIR_Z]
    b = pl.bracket(c)
    dirs = pl.rotate(q, pattern.load().directions().astype(np.float64))
    fig, axes = plt.subplots(1, 2, figsize=(15, 6.2), facecolor=SURFACE, gridspec_kw={"width_ratios": [1.45, 1]})
    for ax, (ia, ib), (lo, hi), title in ((axes[0], (0, 2), (-0.9, 2.6), "Side view (front to the right)"),
                                          (axes[1], (1, 2), (1.2, -1.2), "From behind (the chair's right on the right)")):
        _style(ax)
        ax.grid(False)
        chair, occ = _silhouettes((ia, ib))
        for g, color in ((chair, "#c9c6bf"), (occ, "#e6e2da")):
            for poly in getattr(g, "geoms", [g]):
                ax.fill(*poly.exterior.xy, color=color, ec=INK2, lw=0.6)
        ax.axhline(0, color=INK2, lw=1)
        # the view's edges in this plane: the steepest-down and highest rays within 3 deg of it, each way
        other = 1 if ia == 0 else 0
        for sign in (1, -1):
            sel = (np.abs(dirs[:, other]) < np.sin(np.radians(3))) & (np.sign(dirs[:, ia]) == sign)
            if not sel.any():
                continue
            el = np.degrees(np.arcsin(dirs[sel, 2]))
            for e in (el.min(), el.max()):
                v = np.array([sign * np.cos(np.radians(e)), np.sin(np.radians(e))])
                t = min(-o[2] / v[1] if v[1] < 0 else 9.0, 3.5)
                ax.plot([o[ia], o[ia] + v[0] * t], [o[2], o[2] + v[1] * t], color=SERIES[0], lw=1, alpha=0.9)
        ax.plot(*np.array([b.pole[0], b.pole[1]])[:, [ia, ib]].T, color=INK, lw=3, solid_capstyle="round")
        ax.plot(*np.array([b.arm[0], b.arm[1]])[:, [ia, ib]].T, color=INK, lw=3, solid_capstyle="round")
        body = pl.surface_points(c)
        ax.scatter(body[:, ia], body[:, ib], s=1, color=SERIES[1])
        ax.set_xlim(lo, hi)
        ax.set_ylim(-0.05, 2.0)
        ax.set_aspect("equal")
        ax.set_title(title, color=INK, fontsize=11, loc="left")
        ax.set_xlabel("m", color=INK2)
    axes[0].annotate(f"sensor centre {r['height']:.2f} m\nbracket top {r['top_m']:.2f} m", (o[0], o[2]),
                     (o[0] - 0.55, o[2] + 0.22), color=INK, fontsize=9, arrowprops=dict(arrowstyle="-", color=INK2))
    axes[0].annotate("push handle 1.00 m", (b.pole[0][0], 1.0), (b.pole[0][0] - 0.5, 0.82), color=INK, fontsize=9,
                     arrowprops=dict(arrowstyle="-", color=INK2))
    fig.suptitle(f"Recommended mount: {r['name']} (blue: edges of the sensor's view in each plane)", color=INK,
                 fontsize=11, x=0.01, ha="left")
    fig.tight_layout()
    fig.savefig(path, dpi=110, facecolor=SURFACE)
    plt.close(fig)


# ---------------------------------------------------------------------------------------------- main

SUMMARY_KEYS = ("name", "height", "top_m", "occupant_clearance_m", "fits_aircraft_doors", "floor_gap_m", "ring_open",
                "rays_on_chair", "rays_on_occupant", "rays_on_bracket")


def brief(r: dict | None) -> dict | None:
    if r is None:
        return None
    out = {k: r[k] for k in SUMMARY_KEYS}
    for zn in ZONES:
        out[zn] = {"floor": round(r[f"floor_{zn}"], 3),
                   **{p.name: round(r[f"{p.name}_{zn}"], 3) for p in pl.PIECES}}
    for speed in SPEEDS:
        out[f"score {speed}"] = round(r[f"score_{speed}"], 3)
    return out


def analyse(out: Path, results: Path, tag: str) -> dict:
    m, cands = load(out, tag)
    rows = metrics(m, cands)
    results.mkdir(parents=True, exist_ok=True)
    with open(out / f"metrics_{tag}.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    summary = {"tag": tag, "seeds pooled": int(m["seeds"]), "scan seconds per candidate": float(m["seconds"]) * int(m["seeds"]),
               "candidates": len(rows), "feasible": sum(r["feasible"] for r in rows),
               "pass_levels": {"low pieces": PASS_LOW, "high pieces": PASS_HIGH, "floor": PASS_FLOOR,
                               "floor gap m": PASS_GAP}}
    index = {r["name"]: i for i, r in enumerate(rows)}
    for speed in SPEEDS:
        ch = choose(rows, speed)
        summary[speed] = {k: (brief(v) if isinstance(v, dict) else v) for k, v in ch.items()}
        pick = ch.get("recommended") or ch.get("lowest") or ch["best_overall"]
        safe = speed.replace(" ", "").replace("/", "")
        plot_maps(m, index[pick["name"]], pick, results / f"maps_{tag}_{safe}.png",
                  f"{'Recommended' if 'recommended' in ch else 'Best'} for {speed} "
                  f"({'400 lb occupant' if tag == 'occupant' else 'empty chair'}): {pick['name']}")
        if tag == "occupant" and speed == "6 km/h" and "recommended" in ch:
            plot_mount(ch["recommended"], results / "mount_recommended.png")
            plot_requirements(m, index[ch["recommended"]["name"]], ch["recommended"], results / "requirements_zones.png")
    plot_heights(rows, results / f"heights_{tag}.png", tag)
    # the best of each family, per height and speed (small enough for git)
    best_rows = []
    for speed in SPEEDS:
        for fam, pts in per_height(rows, speed).items():
            for h, s, feas in pts:
                best_rows.append({"speed": speed, "family": fam, "height": h, "best_score": round(s, 3),
                                  "any_feasible": feas})
    with open(results / f"best_per_height_{tag}.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(best_rows[0]))
        w.writeheader()
        w.writerows(best_rows)
    (results / f"summary_{tag}.json").write_text(json.dumps(summary, indent=1))
    print(f"[{tag}] {summary['feasible']} of {len(rows)} feasible")
    for speed in SPEEDS:
        s = summary[speed]
        for k in ("lowest", "lowest_robust", "recommended", "best_overall"):
            if s.get(k):
                print(f"  {speed} {k:12s}: {s[k]['name']} (score {s[k][f'score {speed}']}, gap {s[k]['floor_gap_m']:.2f} m)")
        print(f"  {speed}: {s['passing']} pass, {s['robust']} robust, {s['robust_and_tolerant']} robust and tolerant")
    return summary


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--out", type=Path, default=HERE / "outputs")
    ap.add_argument("--results", type=Path, default=HERE / "results")
    args = ap.parse_args()
    for tag in ("occupant", "empty"):
        if (args.out / f"maps_{tag}.npz").exists():
            analyse(args.out, args.results, tag)


if __name__ == "__main__":
    main()
