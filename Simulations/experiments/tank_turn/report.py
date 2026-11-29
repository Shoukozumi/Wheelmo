"""Analyse a tank-turn run (outputs/<test>_mu<mu>.npz) into results/: summary JSON + CSV and a plot.

No Isaac Lab needed, so plots can be redrawn without re-running the simulation:
    uv run python experiments/tank_turn/report.py outputs/spin_mu0.50.npz
    uv run python experiments/tank_turn/report.py --summary      # results/summary.md from every results/*.json
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))  # Simulations/: the shared wheelmo_sim package

from wheelmo_sim.footprint import (  # noqa: E402
    angled_corridor_width, chair_footprint, fit_circle, ring_about, swept_area, turning_diameter,
)
from wheelmo_sim.staxi_geometry import plan_outlines, staxi_geometry  # noqa: E402

GEO = staxi_geometry()
SETTLE_S = 0.6  # matches run.py

# reference palette (dataviz skill): series slots 1-3, recessive ink and grid
SURFACE, INK, INK2, MUTED, GRID = "#fcfcfb", "#0b0b0b", "#52514e", "#8a8984", "#e4e3df"
BLUE, ORANGE, AQUA = "#2a78d6", "#eb6834", "#1baf7a"
LOAD_COLOR = {"empty": BLUE, "occupied": ORANGE}


# ------------------------------------------------------------------------------------------------------
# Loading and footprints
# ------------------------------------------------------------------------------------------------------


class Run:
    def __init__(self, path: Path):
        data = np.load(path)
        self.log = data["log"]
        self.meta = json.loads(str(data["meta"]))
        self.cols = {c: i for i, c in enumerate(self.meta["columns"])}
        self.tag = Path(path).stem

    def __getitem__(self, key):  # (n, samples)
        return self.log[..., self.cols[key]]

    def __len__(self):
        return self.log.shape[0]


def footprint_series(run: Run, i: int, mask: np.ndarray):
    """Chair footprints for env ``i`` at the masked samples, thinned to one per 3 mm / 0.5 deg / 2 deg of swivel."""
    body, caster = plan_outlines()
    body = body.simplify(0.001)
    x, y, yaw = run["x"][i], run["y"][i], run["yaw"][i]
    sl, sr = run["swivel_l"][i], run["swivel_r"][i]
    swivels = GEO.caster_swivels[:, :2]
    out, last = [], None
    for k in np.flatnonzero(mask):
        cur = np.array([x[k], y[k], yaw[k], sl[k], sr[k]])
        if last is not None:
            d = np.abs(cur - last)
            if math.hypot(d[0], d[1]) < 0.003 and d[2] < math.radians(0.5) and max(d[3], d[4]) < math.radians(2):
                continue
        out.append(chair_footprint(body, caster, swivels, (x[k], y[k], yaw[k]), (sl[k], sr[k])))
        last = cur
    return out


def active(run: Run) -> np.ndarray:
    return run["t"][0] >= SETTLE_S


def steady_mean(v: np.ndarray, mask: np.ndarray) -> float:
    return float(np.mean(v[mask])) if mask.any() else float("nan")


def wheel_stats(run: Run, i: int, mask: np.ndarray) -> dict:
    """Slip and torque numbers for env ``i`` over the masked samples."""
    out = {}
    for s in ("l", "r"):
        surf = np.abs(run[f"w_{s}"][i] * GEO.rear_wheel_radius)
        slip = run[f"slip_{s}"][i]
        moving = mask & (surf > 0.05)
        out[f"slip_{s}_mm_s"] = round(1000 * steady_mean(np.abs(slip), mask), 1)
        out[f"slip_{s}_pct"] = round(100 * steady_mean(np.abs(slip) / np.maximum(surf, 1e-6), moving), 2)
        out[f"side_slip_{s}_mm_s"] = round(1000 * steady_mean(np.abs(run[f"side_{s}"][i]), mask), 1)
        out[f"torque_{s}_mean"] = round(steady_mean(np.abs(run[f"tau_{s}"][i]), mask), 2)
    out["torque_peak"] = round(max(run.meta["peak_torque"][i]), 2)
    dt = np.diff(run["t"][i], prepend=run["t"][i][0])
    out["caster_scrub_m"] = round(float(sum(np.sum(np.abs(run[f"scrub_{s}"][i][mask]) * dt[mask]) for s in "lr")), 3)
    out["max_tilt_deg"] = round(float(run["tilt"][i][mask].max()), 2)
    return out


# ------------------------------------------------------------------------------------------------------
# Per-test analysis
# ------------------------------------------------------------------------------------------------------


def analyse_spin(run: Run):
    rows, extra = [], []
    mask0 = active(run)
    w_cmd = run.meta["speed"] / (GEO.track / 2)
    for i, var in enumerate(run.meta["variants"]):
        yaw = run["yaw"][i] - run["yaw"][i][mask0][0]
        spinning = mask0 & (yaw > math.radians(90)) & (yaw < math.radians(630))  # past the ramp-up, before the stop
        fps = footprint_series(run, i, mask0)
        swept = swept_area(fps)
        x0, y0 = run["x"][i][mask0][0], run["y"][i][mask0][0]
        first = fps[0]
        ideal = 2 * max(math.hypot(px - x0, py - y0) for px, py in first.exterior.coords)
        # caster flip: from the first wheel command until both casters are within 10 deg of their steady angle
        t = run["t"][i]
        t_start = t[mask0][0]
        steady = [np.median(run[f"swivel_{s}"][i][spinning]) for s in "lr"]
        near = mask0 & np.all([np.abs(run[f"swivel_{s}"][i] - a) < math.radians(10) for s, a in zip("lr", steady)], 0)
        flip = float(t[near][0] - t_start) if near.any() else float("nan")
        drift = float(np.max(np.hypot(run["x"][i][mask0] - x0, run["y"][i][mask0] - y0)))
        row = dict(load=var["load"], mass_kg=var["mass"], rear_load_n=var["rear_load"],
                   turning_diameter_m=round(turning_diameter(swept), 3), ideal_diameter_m=round(ideal, 3),
                   pivot_drift_m=round(drift, 3),
                   yaw_rate_deg_s=round(math.degrees(steady_mean(run["wz"][i], spinning)), 1),
                   yaw_rate_cmd_deg_s=round(math.degrees(w_cmd), 1),
                   yaw_shortfall_pct=round(100 * (1 - steady_mean(run["wz"][i], spinning) / w_cmd), 2),
                   caster_angles_deg=[round(math.degrees(a)) for a in steady],
                   caster_flip_s=round(flip, 2),
                   swept_area_m2=round(swept.area, 3),
                   **wheel_stats(run, i, spinning))
        rows.append(row)
        extra.append(dict(swept=swept, first=first))
    return rows, extra


def analyse_sweep(run: Run):
    rows, extra = [], []
    mask0 = active(run)
    v = run.meta["speed"]
    for i, var in enumerate(run.meta["variants"]):
        k = var["ratio"]
        yaw = run["yaw"][i] - run["yaw"][i][mask0][0]
        steady = mask0 & (yaw >= math.radians(45)) & (yaw <= math.radians(405)) & (np.abs(run["wz"][i]) > 0.02)
        xy = np.column_stack([run["x"][i][steady], run["y"][i][steady]])
        theory = GEO.track / 2 * (1 + k) / (1 - k)
        if theory < 0.05:  # spinning on the spot: the "circle" is the pivot wandering
            cx, cy = xy.mean(0)
            radius = float(np.max(np.hypot(*(xy - [cx, cy]).T)))
        else:
            cx, cy, radius = fit_circle(xy)
        fps = footprint_series(run, i, steady)
        inner, outer = ring_about(fps, (cx, cy))
        row = dict(load=var["load"], ratio=k, path_radius_m=round(radius, 3), path_radius_theory_m=round(theory, 3),
                   turning_diameter_m=round(2 * outer, 3), inner_radius_m=round(inner, 3),
                   swept_width_m=round(outer - inner, 3),
                   yaw_rate_deg_s=round(math.degrees(steady_mean(run["wz"][i], steady)), 1),
                   yaw_rate_theory_deg_s=round(math.degrees(v * (1 - k) / GEO.track), 1),
                   **wheel_stats(run, i, steady))
        rows.append(row)
        extra.append(dict(center=(cx, cy), radius=radius, swept=swept_area(fps), xy=xy))
    return rows, extra


def analyse_square(run: Run):
    rows, extra = [], []
    mask0 = active(run)
    for i, var in enumerate(run.meta["variants"]):
        seg = run["segment"][i]
        widths, swepts = [], []
        for c in range(4):
            m = mask0 & (seg == c)
            fps = footprint_series(run, i, m)
            sw = swept_area(fps)
            swepts.append(sw)
            widths.append(round(angled_corridor_width(sw, c * math.pi / 2, +1), 3))
        t = run["t"][i]
        corner_times = [float(np.ptp(t[mask0 & (seg == c)])) for c in range(4)]
        row = dict(load=var["load"], corner_ratio=var["ratio"],
                   corner_style="stop and spin" if var["ratio"] <= -1 else f"arc, inner wheel {var['ratio']:+.2f}x",
                   corridor_width_max_m=max(widths), corridor_widths_m=widths,
                   corner_time_s=round(float(np.mean(corner_times)), 1),
                   **wheel_stats(run, i, mask0))
        rows.append(row)
        all_fp = footprint_series(run, i, mask0)
        extra.append(dict(swept=swept_area(all_fp), corners=swepts))
    return rows, extra


# ------------------------------------------------------------------------------------------------------
# Plots
# ------------------------------------------------------------------------------------------------------


def _style():
    import matplotlib  # noqa: PLC0415

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt  # noqa: PLC0415

    plt.rcParams.update({
        "figure.facecolor": SURFACE, "axes.facecolor": SURFACE, "savefig.facecolor": SURFACE,
        "axes.edgecolor": GRID, "axes.labelcolor": INK2, "xtick.color": INK2, "ytick.color": INK2,
        "text.color": INK, "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.6,
        "axes.spines.top": False, "axes.spines.right": False, "font.size": 9, "axes.titlesize": 10,
        "axes.titleweight": "bold", "axes.titlelocation": "left", "legend.frameon": False, "lines.linewidth": 1.5,
    })
    return plt


def _poly(ax, poly, **kw):
    xs, ys = poly.exterior.xy
    ax.fill(xs, ys, **kw)


def _outline(ax, poly, **kw):
    xs, ys = poly.exterior.xy
    ax.plot(xs, ys, **kw)


def plot_spin(run: Run, rows, extra, out: Path):
    plt = _style()
    n = len(rows)
    fig, axes = plt.subplots(4, n, figsize=(4.2 * n, 11.5), squeeze=False,
                             gridspec_kw=dict(height_ratios=[2.2, 1, 1, 1]))
    for i, (row, ex) in enumerate(zip(rows, extra)):
        color = LOAD_COLOR.get(row["load"], BLUE)
        ax = axes[0, i]
        _poly(ax, ex["swept"], color=color, alpha=0.15, lw=0)
        _outline(ax, ex["swept"], color=color, lw=1.2)
        _outline(ax, ex["first"], color=INK2, lw=1.0)
        mask = active(run)
        ax.plot(run["x"][i][mask], run["y"][i][mask], color=INK, lw=1.0)
        import shapely  # noqa: PLC0415

        circ = shapely.minimum_bounding_circle(ex["swept"])
        _outline(ax, circ, color=MUTED, lw=1.0, ls="--")
        ax.set_aspect("equal")
        ax.set_title(f"{row['load']}: needs a {row['turning_diameter_m']:.2f} m circle")
        ax.text(0.02, 0.02, f"rigid outline about the axle: {row['ideal_diameter_m']:.2f} m\n"
                f"pivot wandered {row['pivot_drift_m'] * 100:.0f} cm", transform=ax.transAxes, color=INK2, fontsize=8)
        ax.set_xlabel("x [m]")
        ax.set_ylabel("y [m]")
        t = run["t"][i]
        for r, (key, label, scale) in enumerate((("slip", "tyre slip [mm/s]", 1000), ("swivel", "caster swivel [deg]", 180 / math.pi),
                                                 ("tau", "motor torque [N·m]", 1))):
            ax = axes[r + 1, i]
            for side, c, name in (("l", BLUE, "left"), ("r", ORANGE, "right")):
                ax.plot(t, run[f"{key}_{side}"][i] * scale, color=c, label=name)
            ax.set_title(label)
            if r == 0:
                ax.legend(loc="upper right")
        axes[3, i].set_xlabel("time [s]")
    fig.suptitle(f"Spin in place, μ {run.meta['mu']}, tyre speed {run.meta['speed']} m/s", x=0.02, ha="left",
                 fontweight="bold")
    fig.tight_layout()
    fig.savefig(out, dpi=130)
    plt.close(fig)


def plot_sweep(run: Run, rows, extra, out: Path):
    plt = _style()
    fig = plt.figure(figsize=(12, 9))
    gs = fig.add_gridspec(2, 3, height_ratios=[1, 1.25])
    loads = sorted({r["load"] for r in rows}, key=lambda s: s != "empty")
    for j, (key, theory, label) in enumerate((("path_radius_m", "path_radius_theory_m", "axle-midpoint path radius [m]"),
                                              ("turning_diameter_m", None, "turning circle (outer edge) [m]"),
                                              ("slip_r_pct", None, "outer tyre slip [%]"))):
        ax = fig.add_subplot(gs[0, j])
        for ld in loads:
            rs = [r for r in rows if r["load"] == ld]
            ax.plot([r["ratio"] for r in rs], [r[key] for r in rs], "o-", color=LOAD_COLOR[ld], label=ld, ms=5)
        if theory:
            rs = [r for r in rows if r["load"] == loads[0]]
            ax.plot([r["ratio"] for r in rs], [r[theory] for r in rs], "--", color=MUTED, label="no slip")
        ax.set_title(label)
        ax.set_xlabel("inner / outer wheel speed")
        ax.invert_xaxis()
        if j == 0:
            ax.legend()
    # top views for the last load (occupied if present): every ratio's swept ring
    ax = fig.add_subplot(gs[1, :])
    ld = loads[-1]
    offset = 0.0
    for r, ex in zip(rows, extra):
        if r["load"] != ld:
            continue
        cx, cy = ex["center"]
        from shapely import affinity  # noqa: PLC0415

        sw = affinity.translate(ex["swept"], offset - cx, -cy)
        _poly(ax, sw, color=LOAD_COLOR[ld], alpha=0.15, lw=0)
        _outline(ax, sw, color=LOAD_COLOR[ld], lw=1.0)
        ax.plot(ex["xy"][:, 0] - cx + offset, ex["xy"][:, 1] - cy, color=INK, lw=0.8)
        ax.text(offset, sw.bounds[1] - 0.12, f"{r['ratio']:+.2f}\n⌀ {r['turning_diameter_m']:.2f} m", ha="center",
                va="top", color=INK2, fontsize=8)
        offset += (sw.bounds[2] - sw.bounds[0]) / 2 + 0.3 + (sw.bounds[2] - sw.bounds[0]) / 2
    ax.set_aspect("equal")
    ax.set_title(f"floor swept per ratio ({ld}), centred on each circle")
    ax.set_xlabel("[m]")
    fig.suptitle(f"Turning-radius sweep, μ {run.meta['mu']}, outer tyre {run.meta['speed']} m/s", x=0.02, ha="left",
                 fontweight="bold")
    fig.tight_layout()
    fig.savefig(out, dpi=130)
    plt.close(fig)


def plot_square(run: Run, rows, extra, out: Path):
    plt = _style()
    loads = sorted({r["load"] for r in rows}, key=lambda s: s != "empty")
    ratios = sorted({r["corner_ratio"] for r in rows})
    fig, axes = plt.subplots(len(loads), len(ratios), figsize=(3.6 * len(ratios), 3.9 * len(loads)), squeeze=False)
    side = run.meta["side"]
    for i, (r, ex) in enumerate(zip(rows, extra)):
        ax = axes[loads.index(r["load"]), ratios.index(r["corner_ratio"])]
        color = LOAD_COLOR[r["load"]]
        _poly(ax, ex["swept"], color=color, alpha=0.15, lw=0)
        _outline(ax, ex["swept"], color=color, lw=1.0)
        ax.plot([0, side, side, 0, 0], [0, 0, side, side, 0], color=MUTED, lw=0.8, ls="--")
        mask = active(run)
        ax.plot(run["x"][i][mask], run["y"][i][mask], color=INK, lw=0.9)
        for c, (px, py) in enumerate([(side, 0), (side, side), (0, side), (0, 0)]):
            ox, oy = [(0.25, -0.25), (0.25, 0.25), (-0.25, 0.25), (-0.25, -0.25)][c]
            ax.text(px + ox, py + oy, f"{r['corridor_widths_m'][c]:.2f}", ha="center", va="center", fontsize=8, color=INK2)
        ax.set_aspect("equal")
        ax.set_title(f"{r['load']}, {r['corner_style']}", fontsize=9)
        ax.text(0.5, 0.5, f"corridor ≥ {r['corridor_width_max_m']:.2f} m", transform=ax.transAxes, ha="center",
                color=INK, fontsize=9)
    fig.suptitle(f"Square course {side:g} m, μ {run.meta['mu']}: corner numbers = narrowest L-corridor [m]", x=0.02,
                 ha="left", fontweight="bold")
    fig.tight_layout()
    fig.savefig(out, dpi=130)
    plt.close(fig)


# ------------------------------------------------------------------------------------------------------


ANALYSE = {"spin": (analyse_spin, plot_spin), "sweep": (analyse_sweep, plot_sweep), "square": (analyse_square, plot_square)}


def analyse(path: Path, results: Path = HERE / "results") -> list[dict]:
    run = Run(path)
    results.mkdir(exist_ok=True)
    fn, plot = ANALYSE[run.meta["test"]]
    rows, extra = fn(run)
    meta = {k: v for k, v in run.meta.items() if k not in ("columns", "variants", "peak_torque")}
    (results / f"{run.tag}.json").write_text(json.dumps(dict(meta=meta, rows=rows), indent=1))
    with open(results / f"{run.tag}.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    plot(run, rows, extra, results / f"{run.tag}.png")
    print(f"[INFO] results: {results / run.tag}.json/.csv/.png")
    for r in rows:
        print("  " + "  ".join(f"{k}={v}" for k, v in r.items()))
    return rows


SUMMARY_KEYS = {
    "spin": ["load", "turning_diameter_m", "ideal_diameter_m", "pivot_drift_m", "yaw_shortfall_pct", "caster_flip_s",
             "slip_l_pct", "slip_r_pct", "torque_l_mean", "torque_peak"],
    "sweep": ["load", "ratio", "path_radius_m", "path_radius_theory_m", "turning_diameter_m", "swept_width_m",
              "slip_l_pct", "slip_r_pct", "torque_peak"],
    "square": ["load", "corner_style", "corridor_width_max_m", "corridor_widths_m", "corner_time_s", "slip_l_pct",
               "slip_r_pct", "torque_peak"],
}


def summary(results: Path = HERE / "results"):
    lines = ["# Tank-turn results (generated by report.py --summary)", ""]
    for test in ("spin", "sweep", "square"):
        for path in sorted(results.glob(f"{test}_mu*.json"), reverse=True):
            data = json.loads(path.read_text())
            keys = SUMMARY_KEYS[test]
            lines += [f"## {test}, μ {data['meta']['mu']}", "", "| " + " | ".join(keys) + " |",
                      "|" + "---|" * len(keys)]
            lines += ["| " + " | ".join(str(r[k]) for k in keys) + " |" for r in data["rows"]]
            lines.append("")
    (results / "summary.md").write_text("\n".join(lines))
    print(f"[INFO] {results / 'summary.md'}")


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("npz", nargs="*", type=Path)
    p.add_argument("--summary", action="store_true")
    p.add_argument("--results", type=Path, default=HERE / "results")
    a = p.parse_args()
    for f in a.npz:
        analyse(f, a.results)
    if a.summary:
        summary(a.results)
