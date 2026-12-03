"""The LiDAR mount and the Livox Mid-360S as build123d parts, in the chair frame (mm).

    pole        25 x 2 mm tube, vertical, just outboard of the right push-handle post
    clamp_low,  two split clamps: an oval jaw round the post, a collar round the pole, a web between
    clamp_high
    top_block   cube at the pole top that holds the arm
    arm         20 mm rod from the top block to the stub
    stub,       stub along the plate normal down to a round flange screwed to the plate
    flange
    plate       100 x 100 x 4 mm aluminium heat-sink plate, the sensor bolted under it (4 x M3)
    livox       the Mid-360S, from Livox's official STEP, dome down

The sensor's pose is the placement study's (kit_params.SENSOR_*); everything else hangs off it.
"""

from __future__ import annotations

import math
import sys
from functools import cache

import numpy as np
from build123d import Box, Compound, Cylinder, Ellipse, Location, Plane, Pos, Rot, Solid, Vector, extrude, import_step
from OCP.gp import gp_Trsf

import kit_params as K

sys.path.insert(0, str(K.ROOT.parent / "staxi"))
import model as staxi  # noqa: E402  (Modeling/staxi/model.py: the brake bar's geometry)
import params as P  # noqa: E402

BRAKE_CLEARANCE = 6.0  # clamps are relieved this far round everywhere the brake squeeze bar goes

# STEP frame -> sensor frame (Modeling/livox_mid360s/tools/build_cad.py): x_s = -X, y_s = Z, z_s = Y - 21.083 mm
STEP_ORIGIN_Y = 21.083

COLORS = {"mount": "#3b3e44", "plate": "#b9bdc4", "livox": "#2a2b2f"}


def sensor_location() -> Location:
    """Sensor frame -> chair frame: upside down, then tipped forward, then tipped down on the outer side."""
    loc = Pos(*K.SENSOR_POS) * Rot(X=K.SENSOR_ROLL_OUT) * Rot(Y=K.SENSOR_PITCH)
    if K.SENSOR_INVERTED:
        loc = loc * Rot(X=180)
    return loc * Rot(Z=K.SENSOR_YAW)


def sensor_axes() -> np.ndarray:
    """Columns: the sensor's x, y, z axes in the chair frame."""
    loc = sensor_location()
    o = loc.position
    cols = [(loc * Pos(*e)).position - o for e in ((1, 0, 0), (0, 1, 0), (0, 0, 1))]
    return np.array([[c.X, c.Y, c.Z] for c in cols]).T


def in_sensor(p) -> Vector:
    """A point given in the sensor frame, in the chair frame."""
    return (sensor_location() * Pos(*p)).position


def _step_to_sensor() -> Location:
    t = gp_Trsf()
    t.SetValues(-1, 0, 0, 0,
                0, 0, 1, 0,
                0, 1, 0, -STEP_ORIGIN_Y)
    return Location(t)


@cache
def livox() -> Compound:
    if not K.LIVOX_STEP.exists():
        raise SystemExit(f"{K.LIVOX_STEP} missing: run Modeling/livox_mid360s/tools/fetch_sources.py")
    return sensor_location() * _step_to_sensor() * import_step(str(K.LIVOX_STEP))


def tube_between(a: Vector, b: Vector, od: float, wall: float | None = None) -> Solid:
    """A round tube (or rod, wall None) from a to b."""
    d = b - a
    plane = Plane(origin=a, z_dir=d.normalized())
    rod = Solid.make_cylinder(od / 2, d.length, plane)
    return rod if wall is None else rod - Solid.make_cylinder(od / 2 - wall, d.length, plane)


def brake_bar(angle: float, extra: float = 0.0) -> list:
    """The squeeze bar's arms + top bar and its pocket wires, rotated ``angle`` about the hinge (0 = parked), as in
    Modeling/staxi/model.py build_frame; ``extra`` thickens them (mm on the diameter)."""
    hp = P.BRAKE_HINGE
    R = lambda p: staxi.rot_y_about(p, hp, angle)  # noqa: E731
    bb, bc = P.BRAKE_ARM_BOTTOM, P.BRAKE_CORNER
    pts = [R(staxi.sym(bb, -1)), R(staxi.sym(bc, -1)), R(staxi.sym(bc, 1)), R(staxi.sym(bb, 1))]
    parts = [staxi.tube(pts, P.TUBE_BRAKE + extra, P.BRAKE_BEND_R)[0]]
    for x, z, half in P.POCKET_RODS:
        parts.append(staxi.tube([R((x, half, z)), R((x, -half, z))], P.ROD_POCKET + extra)[0])
    return parts


@cache
def brake_envelope() -> list:
    """Where the squeeze bar goes from parked to squeezed, BRAKE_CLEARANCE thicker all round."""
    a = P.brake_squeeze_angle()
    return [s for f in np.linspace(0.0, 1.0, 9) for s in brake_bar(f * a, 2 * BRAKE_CLEARANCE)]


def clamp(z: float) -> Solid:
    """Split clamp at height z: oval jaw round the (leaning) post, collar round the (vertical) pole, a web. The jaw
    is relieved where the brake squeeze bar's arm passes (inboard-behind the post when squeezed), so it grips the
    post on three sides."""
    c = Vector(*K.post_axis_at(z))
    d = Vector(*K.post_direction())
    x_dir = Vector(0, 1, 0).cross(d).normalized()          # fore-aft, square to the post
    plane = Plane(origin=c, x_dir=x_dir, z_dir=d)
    w = K.CLAMP_WALL
    jaw = plane * Box(K.POST_D + 2 * w, K.POST_W + 2 * w, K.CLAMP_LEN)
    pole_c = Vector(K.POLE_X, K.POLE_Y, z)
    collar = Pos(pole_c) * Cylinder(K.POLE_OD / 2 + w, K.CLAMP_LEN)
    x0, x1 = sorted((c.X, pole_c.X))
    web = Pos((x0 + x1) / 2, (c.Y + pole_c.Y) / 2, z) * Box(x1 - x0 + 24, abs(pole_c.Y - c.Y), K.CLAMP_LEN - 6)
    body = jaw + collar + web
    # holes last, through everything: the post (0.5 mm clearance), the split (two halves bolted together), the pole
    body -= plane * Pos(0, 0, -K.CLAMP_LEN) * extrude(Ellipse(K.POST_D / 2 + 0.5, K.POST_W / 2 + 0.5), 2 * K.CLAMP_LEN)
    body -= plane * Box(K.POST_D + 2 * w + 2, 1.0, K.CLAMP_LEN + 2)
    body -= Pos(pole_c) * Cylinder(K.POLE_OD / 2, K.CLAMP_LEN + 2)
    box = body.bounding_box()
    for s in brake_envelope():
        if s.bounding_box().overlaps(box):  # only cut where the swept bar actually reaches
            body -= s
    return body


@cache
def parts() -> list[tuple[str, object, str]]:
    """[(name, shape, colour key)], chair frame, mm."""
    loc = sensor_location()
    px, py, pz = K.PLATE
    z_plate_out = K.SENSOR_BASE_Z_S - pz                        # the plate's outer face (up, when inverted)
    plate = loc * Pos(0, 0, K.SENSOR_BASE_Z_S - pz / 2) * Box(px, py, pz)
    flange = loc * Pos(0, 0, z_plate_out - K.FLANGE_T / 2) * Cylinder(K.FLANGE_D / 2, K.FLANGE_T)
    z_stub = z_plate_out - K.FLANGE_T
    stub_a, stub_b = in_sensor((0, 0, z_stub + 1)), in_sensor((0, 0, z_stub - K.STUB_LEN))
    stub = tube_between(stub_a, stub_b, K.ARM_OD)
    arm_z = stub_b.Z
    block_c = Vector(K.POLE_X, K.POLE_Y, arm_z)
    arm = tube_between(Vector(stub_b.X, stub_b.Y, arm_z), block_c, K.ARM_OD)
    top_block = Pos(block_c) * Box(K.TOP_BLOCK, K.TOP_BLOCK, K.TOP_BLOCK)
    pole = tube_between(Vector(K.POLE_X, K.POLE_Y, K.POLE_BOTTOM_Z),
                        Vector(K.POLE_X, K.POLE_Y, arm_z - K.TOP_BLOCK / 2 + 4), K.POLE_OD, K.POLE_WALL)
    return [("pole", pole, "mount"), ("clamp_low", clamp(K.CLAMP_Z[0]), "mount"),
            ("clamp_high", clamp(K.CLAMP_Z[1]), "mount"), ("top_block", top_block, "mount"), ("arm", arm, "mount"),
            ("stub", stub, "mount"), ("flange", flange, "mount"), ("plate", plate, "plate"),
            ("livox_mid360s", livox(), "livox")]


def mount_summary() -> dict:
    """Key dimensions, for the README and the build's JSON."""
    shapes = {n: s for n, s, _ in parts()}
    bb = Compound([s for s in shapes.values()]).bounding_box()
    pole_bb = shapes["pole"].bounding_box()
    arm_bb = shapes["arm"].bounding_box()
    return {"sensor_centre_mm": [round(v, 1) for v in K.SENSOR_POS], "top_mm": round(bb.max.Z, 1),
            "outermost_y_mm": round(bb.min.Y, 1), "pole_axis_xy_mm": [round(K.POLE_X, 1), round(K.POLE_Y, 1)],
            "pole_z_mm": [round(pole_bb.min.Z, 1), round(pole_bb.max.Z, 1)],
            "pole_length_mm": round(pole_bb.max.Z - pole_bb.min.Z, 1),
            "arm_length_mm": round(math.hypot(arm_bb.size.X, arm_bb.size.Y) - K.ARM_OD, 1),
            "clamps_at_z_mm": list(K.CLAMP_Z)}
