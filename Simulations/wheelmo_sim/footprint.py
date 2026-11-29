"""Swept footprints seen from above, and how much floor a manoeuvre needs (shapely, no Isaac Lab).

Poses are ``(x, y, yaw)`` of the chair frame in the world, yaw in radians. Outlines come from
:func:`wheelmo_sim.staxi_geometry.plan_outlines`.
"""

from __future__ import annotations

import math
from collections.abc import Iterable, Sequence

import numpy as np
import shapely
from shapely import affinity
from shapely.geometry import Point, Polygon, box


def place(poly: Polygon, x: float, y: float, yaw: float) -> Polygon:
    """``poly`` (in its own frame) rotated by ``yaw`` about its origin, then moved to ``(x, y)``."""
    return affinity.translate(affinity.rotate(poly, yaw, origin=(0.0, 0.0), use_radians=True), x, y)


def chair_footprint(body: Polygon, caster: Polygon, swivels_xy: np.ndarray, pose: Sequence[float],
                    caster_angles: Sequence[float]) -> Polygon:
    """The chair's outline at ``pose`` with its casters swivelled to ``caster_angles`` (rad, [left, right])."""
    parts = [body] + [place(caster, sx, sy, a) for (sx, sy), a in zip(swivels_xy, caster_angles)]
    return place(shapely.union_all(parts), *pose)


def swept_area(footprints: Iterable[Polygon]) -> Polygon:
    """Union of the footprints, holes filled (only the outer edge can meet a wall)."""
    merged = shapely.union_all(list(footprints))
    largest = max(getattr(merged, "geoms", [merged]), key=lambda g: g.area)
    return Polygon(largest.exterior)


def turning_diameter(swept: Polygon) -> float:
    """Diameter of the smallest circle that holds the swept area."""
    return 2.0 * float(shapely.minimum_bounding_radius(swept))


def angled_corridor_width(swept: Polygon, heading: float, turn: int) -> float:
    """Narrowest L-shaped corridor (two equal-width legs at a right angle) the swept area fits in.

    ``heading`` is the travel direction before the corner [rad]; ``turn`` is +1 for a left turn, -1 for a right
    turn. The walls are placed as tightly as the swept area allows: the outer wall of the first leg touches its
    outermost point, the far wall touches its farthest point. The inner corner of the L is then at (far - W,
    outer + W), and W is the smallest width that keeps the swept area out of the quadrant behind that corner
    (like ISO 7176-5's "required width of angled corridor", for this particular manoeuvre).
    """
    # canonical frame: travel along +x, turning toward +y
    f = affinity.rotate(swept, -heading, origin=(0.0, 0.0), use_radians=True)
    if turn < 0:
        f = affinity.scale(f, yfact=-1.0, origin=(0.0, 0.0))
    minx, miny, maxx, maxy = f.bounds

    def fits(w: float) -> bool:
        if maxx - w <= minx or miny + w >= maxy:
            return True
        return not f.intersects(box(minx - 1.0, miny + w, maxx - w, maxy + 1.0))

    lo, hi = 0.0, max(maxx - minx, maxy - miny)
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        lo, hi = (lo, mid) if fits(mid) else (mid, hi)
    return hi


def fit_circle(xy: np.ndarray) -> tuple[float, float, float]:
    """Least-squares circle (cx, cy, r) through points (N, 2) (algebraic fit)."""
    x, y = xy[:, 0], xy[:, 1]
    a = np.column_stack([x, y, np.ones_like(x)])
    sol, *_ = np.linalg.lstsq(a, x * x + y * y, rcond=None)
    cx, cy = 0.5 * sol[0], 0.5 * sol[1]
    return float(cx), float(cy), float(math.sqrt(max(sol[2] + cx * cx + cy * cy, 0.0)))


def ring_about(footprints: Sequence[Polygon], center: tuple[float, float]) -> tuple[float, float]:
    """(inner, outer) radius of the floor ring the footprints cover around ``center``; inner is 0 if the chair
    passes over the centre."""
    c = Point(center)
    outer = max(float(shapely.hausdorff_distance(c, p)) for p in footprints)  # farthest vertex
    inner = min(float(p.distance(c)) for p in footprints)
    return inner, outer
