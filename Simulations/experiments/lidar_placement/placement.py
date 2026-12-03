"""The LiDAR-placement search, without the simulator: candidate mounts, their brackets, the zones and test pieces.

Chair frame (the Staxi URDF's): X forward, Y left, Z up, metres; origin on the floor midway between the rear
wheels. Everything here is numpy/shapely/trimesh, so it is unit-tested without Isaac Lab.

A candidate is one way to mount the Mid-360S on a vertical pole clamped at a push-handle corner:
- **upright**: the sensor sits on the pole top (pole axis = sensor axis), its heat-sink plate under it;
- **upside down**: the plate is on top and the sensor hangs under it from a short arm that reaches forward from the
  pole, so the pole stands behind the sensor (it blocks a narrow wedge of the view; behind is where it matters
  least);
then tilted forward (``pitch``), toward the chair's centre line (``roll``) and turned on its own axis (``yaw``:
0 = cable to the back, 180 = cable to the front).
"""

from __future__ import annotations

import importlib.util
import itertools
import math
from dataclasses import asdict, dataclass
from functools import cache
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
OCCUPANT_DIR = REPO / "Modeling" / "occupant" / "out"
OCCUPANT_STL = OCCUPANT_DIR / "obese_180cm_181kg.stl"
OCCUPANT_USD = OCCUPANT_DIR / "obese_180cm_181kg.usda"


def _params():
    spec = importlib.util.spec_from_file_location("staxi_params", REPO / "Modeling" / "staxi" / "params.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


_P = _params()

# ---------------------------------------------------------------- the chair and the bracket
PUSH_CORNER = np.array(_P.PUSH_CORNER) / 1000.0  # (-0.261, 0.253, 1.000): left corner; right is y -> -y
SITES = {"right": np.array([PUSH_CORNER[0], -PUSH_CORNER[1]]),   # the right push-handle corner (pole axis, x y)
         "centre": np.array([PUSH_CORNER[0], 0.0])}               # middle of the crossbar, behind the head
POLE_BASE_Z = PUSH_CORNER[2]       # the pole rises from the crossbar's height
POLE_R = 0.0125                    # 25 mm aluminium tube [est]
ARM = 0.08                         # upside down: sensor axis this far ahead of the pole axis (clears the plate)
PLATE_HALF = (0.05, 0.05, 0.002)   # heat-sink plate 100 x 100 x 4 mm, Livox's minimum (>= 3 mm, >= 100 cm2)
BASE_Z_S = -0.047                  # sensor mounting face, sensor frame (origin 47 mm above it)
HOUSING_R, HOUSING_TOP_Z_S = 0.0325, 0.013  # 65 mm body, dome top 13 mm above the origin

# ---------------------------------------------------------------- limits
TOP_LIMIT = 1.95          # highest point of sensor + bracket: door closers hang down to 1.98 m (ADA)
TOP_LIMIT_AIRCRAFT = 1.80  # to fit aircraft doors (~1.83 m)
HEAD_CLEARANCE = 0.10      # sensor and bracket at least this far from the occupant


@dataclass(frozen=True)
class Candidate:
    site: str          # "right" or "centre"
    height: float      # sensor origin above the floor [m]
    inverted: bool     # upside down
    pitch: float       # forward tilt, nose down [deg]
    roll: float        # tilt toward the chair's centre line [deg]
    yaw: int           # turn about the sensor's own axis: 0 = cable to the back, 180 = cable to the front

    @property
    def name(self) -> str:
        return (f"{self.site} {self.height:.2f} m {'inverted' if self.inverted else 'upright'} "
                f"pitch {self.pitch:+.0f} roll {self.roll:+.0f} yaw {self.yaw}")


ROLLS = {"right": (-20.0, -10.0, 0.0, 10.0, 20.0),  # +: toward the chair's centre, -: toward the outside
         "centre": (0.0,)}                         # on the centre line a sideways tilt only favours one side


def candidates(sites=("right", "centre"), heights=None) -> list[Candidate]:
    """The search grid: 4,320 candidates."""
    heights = np.round(np.arange(1.10, 1.951, 0.05), 3) if heights is None else heights
    out = []
    for site in sites:
        for h, yaw, roll in itertools.product(heights, (0, 180), ROLLS[site]):
            out += [Candidate(site, float(h), False, float(p), roll, yaw) for p in range(0, 51, 5)]
            out += [Candidate(site, float(h), True, float(p), roll, yaw) for p in range(-10, 31, 5)]
    return out


# ---------------------------------------------------------------- rotations (quaternions x, y, z, w)


def quat_mul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return np.array([aw * bx + ax * bw + ay * bz - az * by,
                     aw * by - ax * bz + ay * bw + az * bx,
                     aw * bz + ax * by - ay * bx + az * bw,
                     aw * bw - ax * bx - ay * by - az * bz])


def axis_angle(axis, deg: float) -> np.ndarray:
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    h = math.radians(deg) / 2
    return np.r_[a * math.sin(h), math.cos(h)]


def rotate(q: np.ndarray, v: np.ndarray) -> np.ndarray:
    """Rotate vectors ``v`` (..., 3) by quaternion ``q`` (x, y, z, w)."""
    u, w = np.asarray(q[:3]), q[3]
    v = np.asarray(v, float)
    t = 2.0 * np.cross(u, v)
    return v + w * t + np.cross(u, t)


def mount_quat(c: Candidate) -> np.ndarray:
    """Sensor frame -> chair frame. Tilts act in the chair frame: ``pitch`` tips the forward view down, ``roll``
    tips the view down on the chair's centre side (+Y for the right site; none for the centre site)."""
    q = axis_angle((0, 0, 1), c.yaw)                                   # turn about its own axis first
    if c.inverted:
        q = quat_mul(axis_angle((1, 0, 0), 180.0), q)                  # upside down, +X still forward
    q = quat_mul(axis_angle((0, 1, 0), c.pitch), q)                    # nose down
    side = 1.0 if c.site == "right" else 0.0
    return quat_mul(axis_angle((1, 0, 0), -side * c.roll), q)           # +Y side down


def mount_pos(c: Candidate) -> np.ndarray:
    """Sensor origin in the chair frame."""
    px, py = SITES[c.site]
    return np.array([px + (ARM if c.inverted else 0.0), py, c.height])


@dataclass(frozen=True)
class Bracket:
    """What blocks rays besides the chair and the occupant: two capsules (pole, arm) and the plate (a box)."""
    pole: tuple[np.ndarray, np.ndarray]
    arm: tuple[np.ndarray, np.ndarray]
    plate_centre: np.ndarray
    plate_axes: np.ndarray   # (3, 3) rows = the box's x, y, z axes in the chair frame
    plate_half: np.ndarray
    radius: float = POLE_R


def bracket(c: Candidate) -> Bracket:
    q, o = mount_quat(c), mount_pos(c)
    axes = np.stack([rotate(q, e) for e in np.eye(3)])
    plate_c = o + rotate(q, np.array([0.0, 0.0, BASE_Z_S - PLATE_HALF[2]]))
    px, py = SITES[c.site]
    if c.inverted:  # pole up behind the sensor to the plate's height, then an arm forward to the plate's middle
        top = np.array([px, py, plate_c[2]])
        pole, arm = (np.array([px, py, POLE_BASE_Z]), top), (top, plate_c)
    else:           # pole straight up into the plate
        pole = (np.array([px, py, POLE_BASE_Z]), np.array([px, py, plate_c[2]]))
        arm = (pole[1], pole[1])
    return Bracket(pole, arm, plate_c, axes, np.array(PLATE_HALF))


def surface_points(c: Candidate, step: float = 0.01) -> np.ndarray:
    """Points on the sensor housing, plate, pole and arm (chair frame), for clearance checks."""
    q, o = mount_quat(c), mount_pos(c)
    th = np.linspace(0, 2 * np.pi, 24, endpoint=False)
    zs = np.arange(BASE_Z_S, HOUSING_TOP_Z_S + 1e-9, step)
    housing = np.array([[HOUSING_R * math.cos(t), HOUSING_R * math.sin(t), z] for t in th for z in zs])
    g = np.linspace(-1, 1, 7)
    plate = np.array([[x * PLATE_HALF[0], y * PLATE_HALF[1], BASE_Z_S - 2 * PLATE_HALF[2]] for x in g for y in g])
    pts = [o + rotate(q, housing), o + rotate(q, plate)]
    b = bracket(c)
    for a, e in (b.pole, b.arm):
        n = max(2, int(np.linalg.norm(e - a) / step) + 1)
        pts.append(a + np.linspace(0, 1, n)[:, None] * (e - a))
    return np.concatenate(pts)


def top_height(c: Candidate) -> float:
    return float(surface_points(c)[:, 2].max())


@cache
def occupant_mesh():
    import trimesh  # noqa: PLC0415
    mesh = trimesh.load(OCCUPANT_STL)
    mesh.apply_translation([0.0, 0.0, 0.004])  # spawned 4 mm up, like the chair
    return mesh


def occupant_clearance(c: Candidate) -> float:
    """Smallest distance [m] from the sensor and its bracket to the occupant's body (negative = inside it)."""
    import trimesh  # noqa: PLC0415
    pts = surface_points(c)
    mesh = occupant_mesh()
    near = np.linalg.norm(pts - mesh.bounds.mean(0), axis=1) < np.linalg.norm(mesh.extents) / 2 + 0.3
    if not near.any():
        return math.inf
    d = trimesh.proximity.signed_distance(mesh, pts[near])  # positive inside
    return float(-d.max())


@cache
def _occupant_tree():
    from scipy.spatial import cKDTree  # noqa: PLC0415
    import trimesh  # noqa: PLC0415
    pts, _ = trimesh.sample.sample_surface_even(occupant_mesh(), 400_000, seed=0)
    return cKDTree(np.vstack([pts, occupant_mesh().vertices]))


def occupant_clearance_fast(c: Candidate) -> float:
    """Like :func:`occupant_clearance` (to within ~3 mm, the surface sampling), fast enough for every candidate;
    negative if the sensor's origin is inside the body."""
    pts = surface_points(c)
    d = float(_occupant_tree().query(pts)[0].min())
    return -d if occupant_mesh().contains(mount_pos(c)[None])[0] else d


def feasibility(c: Candidate) -> dict:
    top = top_height(c)
    clear = occupant_clearance_fast(c)
    return {"top_m": top, "occupant_clearance_m": clear,
            "fits_doors": top <= TOP_LIMIT, "fits_aircraft_doors": top <= TOP_LIMIT_AIRCRAFT,
            "clear_of_occupant": clear >= HEAD_CLEARANCE,
            "feasible": top <= TOP_LIMIT and clear >= HEAD_CLEARANCE}


# ---------------------------------------------------------------- zones and test pieces

CELL = 0.10                        # raster cell [m]: floor cells and test-piece positions
RASTER_X = (-1.10, 3.30)           # covers the rear zone to the 6 km/h front zone
RASTER_Y = (-1.10, 1.10)
NX = int(round((RASTER_X[1] - RASTER_X[0]) / CELL))
NY = int(round((RASTER_Y[1] - RASTER_Y[0]) / CELL))
SPEEDS = {"1.0 m/s": 1.4, "6 km/h": 2.5}   # m of floor/obstacles to watch past the footrests (stop + margins)
SIDE_MARGIN = 0.30                 # zones reach this far past the chair's sides
TURN_R = 0.74 + SIDE_MARGIN        # spot-turn reach (footrest corners) + margin, about the axle midpoint
REAR_DEPTH = 0.75                  # reversing: slow, short look behind


@dataclass(frozen=True)
class Piece:
    """A test piece, placed with its footprint centred on a raster cell (all axis-aligned, sitting on the floor
    unless ``z`` says otherwise)."""
    name: str
    kind: str                     # "vcyl" (upright cylinder), "ycyl" (lying, axis along Y), "box"
    half: tuple[float, float]     # footprint half-sizes x, y [m] (a cylinder: radius, radius / half-length)
    z: tuple[float, float]        # bottom, top [m]
    why: str


PIECES = (
    Piece("leg", "vcyl", (0.035, 0.035), (0.0, 0.40), "standing test piece, 70 x 400 mm (ISO 3691-4 / ANSI B56.5)"),
    Piece("lying person", "ycyl", (0.10, 0.30), (0.0, 0.20), "lying test piece, 200 x 600 mm, across the path"),
    Piece("queue post", "vcyl", (0.032, 0.032), (0.0, 1.02), "stanchion, 64 mm x 1.02 m"),
    Piece("table edge", "box", (0.20, 0.30), (0.71, 0.75), "table top 0.71-0.75 m, nothing under it (ADA 28-34 in)"),
    Piece("wall fixture", "box", (0.05, 0.15), (0.95, 1.25), "protruding object at chest height (ADA: 27-80 in)"),
    Piece("head-height edge", "box", (0.05, 0.30), (1.30, 1.50),
          "sign, shelf or cabinet-door edge at the occupant's head (top 1.47 m), 0.6 m wide"),
)


def cell_centres() -> tuple[np.ndarray, np.ndarray]:
    xs = RASTER_X[0] + CELL * (np.arange(NX) + 0.5)
    ys = RASTER_Y[0] + CELL * (np.arange(NY) + 0.5)
    return xs, ys


@cache
def chair_outline():
    """The chair (casters trailing) and the occupant seen from above, as one shapely polygon."""
    import shapely  # noqa: PLC0415
    from shapely import affinity  # noqa: PLC0415
    from shapely.geometry import MultiPoint, Polygon  # noqa: PLC0415

    from wheelmo_sim.staxi_geometry import plan_outlines, staxi_geometry  # noqa: PLC0415

    body, caster = plan_outlines()
    parts = [body] + [affinity.translate(caster, *xy) for xy in staxi_geometry().caster_swivels[:, :2]]
    mesh = occupant_mesh()
    parts += [MultiPoint(p.vertices[:, :2]).convex_hull for p in mesh.split(only_watertight=False)]
    merged = shapely.union_all(parts)
    largest = max(getattr(merged, "geoms", [merged]), key=lambda g: g.area)
    return Polygon(largest.exterior)


@cache
def chair_extent() -> dict[str, float]:
    """Chair (footrests 0.72, brake bar -0.30, wheels +-0.35) and the front of chair + occupant (his toes, 0.85):
    the zone ahead starts at the toes."""
    from wheelmo_sim.staxi_geometry import plan_outlines  # noqa: PLC0415
    minx, miny, maxx, maxy = plan_outlines()[0].bounds
    return {"front": float(chair_outline().bounds[2]), "footrests": maxx, "rear": minx,
            "half_width": max(maxy, -miny)}


@cache
def zones() -> dict[str, np.ndarray]:
    """Boolean (NX, NY) masks of the raster cells in each zone (cells overlapping the chair or occupant left out)."""
    from shapely.geometry import box  # noqa: PLC0415

    ext = chair_extent()
    xs, ys = cell_centres()
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    outline = chair_outline().buffer(0.02)
    free = np.array([[not outline.intersects(box(x - CELL / 2, y - CELL / 2, x + CELL / 2, y + CELL / 2))
                      for y in ys] for x in xs])
    w = ext["half_width"] + SIDE_MARGIN
    out = {}
    for label, length in SPEEDS.items():
        out[f"front {label}"] = free & (X > ext["front"]) & (X <= ext["front"] + length) & (np.abs(Y) <= w)
    disc = free & (np.hypot(X, Y) <= TURN_R) & (X <= ext["front"] + CELL)
    out["left"] = disc & (Y > 0)
    out["right"] = disc & (Y < 0)
    out["rear"] = free & (X < ext["rear"]) & (X >= ext["rear"] - REAR_DEPTH) & (np.abs(Y) <= w)
    return out


@cache
def piece_allowed() -> np.ndarray:
    """(n_pieces, NX, NY): a piece may stand on a cell if its footprint stays clear of the chair and occupant."""
    from shapely.geometry import box  # noqa: PLC0415

    xs, ys = cell_centres()
    outline = chair_outline().buffer(0.02)
    out = np.zeros((len(PIECES), NX, NY), bool)
    for k, p in enumerate(PIECES):
        hx, hy = p.half
        for i, x in enumerate(xs):
            for j, y in enumerate(ys):
                out[k, i, j] = not outline.intersects(box(x - hx, y - hy, x + hx, y + hy))
    return out


def candidate_table(cands: list[Candidate]) -> list[dict]:
    return [asdict(c) | {"name": c.name} for c in cands]
