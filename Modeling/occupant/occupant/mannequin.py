"""Build a seated mannequin on a seat: smooth visual segments, contact colliders and mass properties.

The body is one rigid piece (no joints) posed in the chair frame:
- buttocks on the seat cushion, the back against the backrest (the trunk reclines with it), the head upright;
- thighs along the seat, shanks down to the footplates, feet flat on them;
- upper arms hanging beside the trunk, elbows at their natural height and width, forearms forward over the
  armrest fronts with the hands on the thighs.

Visual segments follow the body's measurements (anthropometry.py) and are what a LiDAR or camera sees. Where
soft tissue is wider than the chair allows (hips and flanks against the armrests), the visuals overlap the chair,
as a real body squeezes into it. The colliders are only the surfaces that bear on the chair: buttocks and thighs on
the seat, the back on the backrest, the feet on the footplates. They sit inside the visuals and a few millimetres
clear of the chair, so the body drops onto the chair and settles. The arms have no colliders, so the armrests
don't help hold the body in place (the cautious choice for a no-seatbelt check).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np
import trimesh

from .anthropometry import Anthropometry
from .seat import Seat
from .shapes import MassProperties, Section, combine, ellipsoid, frame_from_axis, limb, loft

CLEARANCE = 0.004  # initial gap between every collider and the chair [m]
SKIN, SHIRT, TROUSERS, SHOES = (0.85, 0.66, 0.55), (0.25, 0.45, 0.70), (0.20, 0.22, 0.28), (0.10, 0.10, 0.10)


@dataclass
class Segment:
    name: str
    mesh: trimesh.Trimesh
    mass: float
    color: tuple[float, float, float]


@dataclass
class Collider:
    name: str
    kind: str                 # "box" (size = full extents), "capsule" (radius, length along local z), "sphere"
    size: tuple[float, ...]
    pos: np.ndarray           # centre in the body (= chair) frame
    rot: np.ndarray = field(default_factory=lambda: np.eye(3))  # columns: local x, y, z in the body frame
    touches: str = ""         # which part of the chair it bears on


@dataclass
class Mannequin:
    description: str
    segments: list[Segment]
    colliders: list[Collider]
    landmarks: dict[str, np.ndarray]
    mass_properties: MassProperties

    def mesh(self) -> trimesh.Trimesh:
        return trimesh.util.concatenate([s.mesh for s in self.segments])


def _rot_y(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def _unit(v) -> np.ndarray:
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def build(a: Anthropometry, seat: Seat) -> Mannequin:
    zs = seat.seat_top_z
    th = seat.back_angle                      # trunk recline = backrest recline
    k = math.cos(th)                          # erect heights shrink by this when reclined
    fwd = np.array([math.cos(th), 0.0, math.sin(th)])
    lm: dict[str, np.ndarray] = {}

    def back_x(z: float) -> float:            # the back surface lies on the backrest face
        return seat.back_x_at(max(z, seat.back_bottom_z))

    # ---------------------------------------------------------------- trunk: horizontal superellipse slices
    hb, hd = a.hip_breadth_sitting, a.hip_depth
    ad, ah = a.abdominal_depth_sitting, a.abdomen_peak_height
    sh = a.shoulder_height_sitting
    cb, cd = a.chest_breadth, a.chest_depth
    rows = [  # (height above the seat, erect; half-width; front's distance from the backrest; back's distance from
        #  the backrest (the upper back rounds forward); superellipse exponent)
        (0.00, 0.46 * hb, 0.86 * hd, 0.0, 2.6),
        (0.06, 0.50 * hb, hd, 0.0, 2.6),
        (0.15, 0.50 * hb, 0.5 * (hd + ad) + 0.02, 0.0, 2.4),
        (ah, 0.50 * a.waist_breadth, ad, 0.0, 2.1),
        (0.5 * (ah + a.chest_height), 0.25 * (a.waist_breadth + cb), 0.5 * (ad + cd), 0.0, 2.2),
        (a.chest_height, 0.50 * cb, cd, 0.0, 2.6),
        (sh - 0.07, 0.48 * cb, 0.88 * cd, 0.005, 2.6),
        (sh - 0.025, 0.44 * cb, 0.74 * cd, 0.02, 2.4),
        (sh, 0.40 * cb, 0.62 * cd, 0.04, 2.2),
        (sh + 0.035, 0.26 * cb, 0.52 * cd, 0.07, 2.0),      # trapezius, rising into the neck
        (sh + 0.06, 0.5 * a.neck_breadth + 0.005, 0.46 * cd, 0.10, 2.0),
    ]
    secs = []
    for h, hw, front, back, n in rows:
        z = zs + h * k
        x0 = back_x(z)
        secs.append(Section((x0 + 0.5 * (front + back), 0.0, z), (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), hw,
                            0.5 * (front - back), n))
    torso = loft(secs, 72)
    acromion_z = zs + sh * k

    # ---------------------------------------------------------------- neck and head (head upright)
    head_top_z = acromion_z + (a.sitting_height - sh)           # neck and head stay vertical
    neck_base = np.array([back_x(acromion_z) + 0.30 * a.chest_depth, 0.0, acromion_z + 0.02])
    head_c = np.array([neck_base[0] + 0.02, 0.0, head_top_z - 0.5 * a.head_height])
    head = ellipsoid(head_c, (0.5 * a.head_length, 0.5 * a.head_breadth, 0.5 * a.head_height))
    neck = limb(neck_base, head_c - np.array([0.02, 0.0, 0.2 * a.head_height]), 0.5 * a.neck_breadth,
                0.45 * a.neck_breadth, hint=(1.0, 0.0, 0.0))
    lm["head_top"] = np.array([head_c[0], 0.0, head_top_z])

    # ---------------------------------------------------------------- legs
    hip = np.array([back_x(zs + a.hip_joint_above_seat) + a.hip_joint_forward_of_back, 0.5 * a.hip_joint_spacing,
                    zs + a.hip_joint_above_seat])
    (fbx, fbz), (ffx, ffz) = seat.foot_back, seat.foot_front
    fa = seat.foot_angle
    plate_n = np.array([-math.sin(fa), 0.0, math.cos(fa)])           # footplate normal (up, tipped back)
    plate_t = np.array([math.cos(fa), 0.0, math.sin(fa)])            # along the plate, toward the toes
    plate_mid = np.array([(fbx + ffx) / 2, 0.0, (fbz + ffz) / 2]) + plate_n * (seat.foot_tube_r + CLEARANCE)
    foot_y = 0.5 * (seat.foot_y[0] + seat.foot_y[1])
    sole_c = plate_mid + plate_t * 0.25 * a.foot_length              # the foot's middle, a little ahead of the plate
    ankle = sole_c - plate_t * 0.20 * a.foot_length + plate_n * a.ankle_height
    # knee: thigh length from the hip and shank length from the ankle (two circles in the x-z plane)
    p0, p1 = np.array([hip[0], hip[2]]), np.array([ankle[0], ankle[2]])
    d = float(np.linalg.norm(p1 - p0))
    t = (a.hip_knee_length**2 - a.knee_ankle_length**2 + d * d) / (2 * d)
    hgt = math.sqrt(max(a.hip_knee_length**2 - t * t, 0.0))
    e = (p1 - p0) / d
    cands = [p0 + t * e + s * hgt * np.array([e[1], -e[0]]) for s in (1.0, -1.0)]
    knee_xz = max(cands, key=lambda c: c[0])                        # the knee points forward
    knee = np.array([knee_xz[0], 0.5 * a.knee_knee_breadth - a.knee_radius, knee_xz[1]])
    ankle_l = np.array([ankle[0], foot_y, ankle[2]])
    lm.update(hip_l=hip, knee_l=knee, ankle_l=ankle_l)

    segs: list[tuple[str, trimesh.Trimesh, str, tuple]] = [("torso", torso, "trunk", SHIRT),
                                                            ("head", head, "head", SKIN), ("neck", neck, "neck", SKIN)]
    foot_rot = np.column_stack([plate_t, [0.0, 1.0, 0.0], plate_n])
    for side, sgn in (("l", 1.0), ("r", -1.0)):
        m = np.array([1.0, sgn, 1.0])
        thigh = limb(hip * m, knee * m, a.thigh_radius, a.knee_radius, hint=(0.0, 1.0, 0.0), flat=a.thigh_flatness)
        shank = limb(knee * m, ankle_l * m, a.calf_radius, a.ankle_radius, hint=(0.0, 1.0, 0.0))
        foot_c = sole_c * np.array([1, 0, 1]) + np.array([0, sgn * foot_y, 0]) + plate_n * 0.5 * a.foot_height
        foot = ellipsoid(foot_c, (0.5 * a.foot_length, 0.5 * a.foot_breadth, 0.5 * a.foot_height), foot_rot)
        segs += [(f"thigh_{side}", thigh, "thigh", TROUSERS), (f"shank_{side}", shank, "shank", TROUSERS),
                 (f"foot_{side}", foot, "foot", SHOES)]

    # ---------------------------------------------------------------- arms: natural elbow height and width
    # shoulder joint placed so the shoulders' outer surface spans the bideltoid breadth
    shoulder = np.array([back_x(acromion_z) + 0.45 * a.chest_depth, 0.5 * a.bideltoid_breadth - a.upper_arm_radius,
                         acromion_z - 0.04])
    elbow_y = 0.5 * a.elbow_breadth - a.forearm_radius
    dy = elbow_y - shoulder[1]
    dz = shoulder[2] - (zs + a.elbow_rest_height + a.forearm_radius)
    dx2 = a.upper_arm_length**2 - dy * dy - dz * dz
    if dx2 >= 0:                                    # elbow forward of the shoulder
        elbow = shoulder + np.array([math.sqrt(dx2), dy, -dz])
    else:                                           # arm too short for that height: elbow straight below, a bit higher
        elbow = shoulder + np.array([0.0, dy, -math.sqrt(max(a.upper_arm_length**2 - dy * dy, 0.0))])
    fore_dir = _unit([1.0, -0.45, -0.30])           # forward, inward and down: the hands rest on the thighs
    wrist = elbow + fore_dir * a.forearm_length
    lm.update(shoulder_l=shoulder, elbow_l=elbow, wrist_l=wrist)
    for side, sgn in (("l", 1.0), ("r", -1.0)):
        m = np.array([1.0, sgn, 1.0])
        sh_, el, wr, fd = shoulder * m, elbow * m, wrist * m, fore_dir * m
        upper = limb(sh_, el, a.upper_arm_radius, a.elbow_radius, hint=(1.0, 0.0, 0.0))
        fore = limb(el, wr, a.forearm_radius, a.wrist_radius, hint=(0.0, 0.0, 1.0))
        up = np.array([0.0, 0.0, 1.0])
        hand = ellipsoid(wr + fd * 0.45 * a.hand_length, (0.5 * a.hand_length, 0.5 * a.hand_breadth, 0.5 * a.hand_thickness),
                         np.column_stack([fd, _unit(np.cross(up, fd)), up]))
        segs += [(f"upper_arm_{side}", upper, "upper_arm", SHIRT), (f"forearm_{side}", fore, "forearm", SKIN),
                 (f"hand_{side}", hand, "hand", SKIN)]

    # ---------------------------------------------------------------- masses (each part uniform density)
    count: dict[str, int] = {}
    for _, _, group, _ in segs:
        count[group] = count.get(group, 0) + 1
    frac = a.segment_fractions
    segments = [Segment(n, mesh, a.mass * frac[g] / count[g], col) for n, mesh, g, col in segs]
    mp = combine([(s.mesh, s.mass) for s in segments])

    # ---------------------------------------------------------------- colliders (contact surfaces only)
    cols: list[Collider] = []
    # buttocks: a block on the seat, narrow enough to clear the armrest bars beside the backrest
    half_w = min(0.46 * hb, seat.arm_hinge_y - seat.arm_bar_r - 0.015)
    bx0 = back_x(zs) + CLEARANCE + 0.01
    bx1 = min(bx0 + 0.86 * hd, seat.seat_front_x - 0.12)
    bh = 0.07
    cols.append(Collider("buttocks", "box", (bx1 - bx0, 2 * half_w, bh),
                         np.array([(bx0 + bx1) / 2, 0.0, zs + CLEARANCE + bh / 2]), touches="seat"))
    # thighs: capsules lying on the front of the seat, out toward the knees
    r_t = a.thigh_collider_radius
    for side, sgn in (("l", 1.0), ("r", -1.0)):
        q0 = np.array([bx1 - 0.08, sgn * min(hip[1] + 0.03, half_w - r_t), zs + CLEARANCE + r_t])
        q1 = np.array([knee[0] - a.knee_radius, sgn * min(knee[1], half_w), q0[2]])
        u, v, w = frame_from_axis(q1 - q0)
        cols.append(Collider(f"thigh_{side}", "capsule", (r_t, float(np.linalg.norm(q1 - q0))), (q0 + q1) / 2,
                             np.column_stack([u, v, w]), touches="seat front"))
    # back: a slab parallel to the backrest, just in front of it
    bt = 0.04
    z0, z1 = max(seat.back_bottom_z, zs + 0.10), min(seat.back_top_z - 0.03, acromion_z - 0.06)
    zc = 0.5 * (z0 + z1)
    centre = np.array([seat.back_x_at(zc), 0.0, zc]) + fwd * (CLEARANCE + bt / 2)
    width = 2 * min(seat.back_half_width - 0.02, 0.5 * a.chest_breadth - 0.03)
    cols.append(Collider("back", "box", (bt, width, (z1 - z0) / k), centre, _rot_y(-th), touches="backrest"))
    # feet flat on the footplates
    fh = 0.03
    for side, sgn in (("l", 1.0), ("r", -1.0)):
        c = sole_c * np.array([1, 0, 1]) + np.array([0, sgn * foot_y, 0]) + plate_n * fh / 2
        width = min(a.foot_breadth, seat.foot_y[1] - seat.foot_y[0] - 0.01)
        cols.append(Collider(f"foot_{side}", "box", (0.8 * a.foot_length, width, fh), c, foot_rot, touches="footplate"))

    desc = (f"{a.name}: seated mannequin, {a.mass:.1f} kg ({a.mass / 0.45359237:.0f} lb), {a.stature * 100:.0f} cm, "
            f"BMI {a.bmi:.0f}, on the Staxi seat (top z {zs:.3f} m, backrest {math.degrees(th):.1f} deg)")
    return Mannequin(desc, segments, cols, lm, mp)


def collider_meshes(m: Mannequin) -> list[tuple[Collider, trimesh.Trimesh]]:
    """Each collider as a mesh in the body frame (for clearance checks and pictures)."""
    out = []
    for c in m.colliders:
        if c.kind == "box":
            mesh = trimesh.creation.box(extents=c.size)
        elif c.kind == "capsule":
            mesh = trimesh.creation.capsule(height=c.size[1], radius=c.size[0], count=[16, 16])
        else:
            mesh = trimesh.creation.icosphere(radius=c.size[0], subdivisions=2)
        t = np.eye(4)
        t[:3, :3], t[:3, 3] = c.rot, c.pos
        mesh.apply_transform(t)
        out.append((c, mesh))
    return out
