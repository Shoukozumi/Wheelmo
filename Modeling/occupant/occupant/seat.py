"""The seat the mannequin sits in, read from the Staxi model so the two stay in sync.

Chair frame (the Staxi's): metres, origin on the floor midway between the rear wheels under the axle, X forward,
Y left, Z up. Everything the mannequin touches comes from the Staxi's *collision* shapes in its URDF (seat boxes,
backrest box, armrest pads) and from ``params.py`` (footrest loops), because those are what physics sees.
"""

from __future__ import annotations

import importlib.util
import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from functools import cache
from pathlib import Path

import numpy as np
import trimesh

STAXI_DIR = Path(__file__).resolve().parents[2] / "staxi"
URDF = STAXI_DIR / "out" / "staxi_wheelchair.urdf"


@dataclass(frozen=True)
class Seat:
    seat_top_z: float              # top of the seat cushion's collision boxes [m]
    seat_front_x: float            # front edge of the seat
    seat_half_width: float         # cushion half-width
    back_point: tuple[float, float]  # a point on the backrest's front face (x, z)
    back_angle: float              # backrest recline from vertical [rad]
    back_bottom_z: float           # bottom edge of the backrest box's front face
    back_top_z: float
    back_half_width: float
    arm_hinge_y: float             # |y| of the armrest bars next to the backrest (inner face = this - bar radius)
    arm_bar_r: float
    arm_pad_axis: tuple[tuple[float, float, float], tuple[float, float, float]]  # left pad cylinder axis ends
    arm_pad_r: float
    foot_back: tuple[float, float]   # footrest loop long sides: centreline (x, z) of the rear and front tubes
    foot_front: tuple[float, float]
    foot_tube_r: float
    foot_y: tuple[float, float]      # |y| range of the flat footplate (inner end .. outer bend)

    @property
    def back_normal(self) -> np.ndarray:
        """Unit normal of the backrest's front face in (x, z), pointing forward."""
        return np.array([math.cos(self.back_angle), math.sin(self.back_angle)])

    @property
    def back_up(self) -> np.ndarray:
        """Unit vector up along the backrest face in (x, z)."""
        return np.array([-math.sin(self.back_angle), math.cos(self.back_angle)])

    def back_x_at(self, z: float) -> float:
        """x of the backrest's front face at height z."""
        p = np.asarray(self.back_point)
        return float(p[0] + (z - p[1]) * (-math.tan(self.back_angle)))

    @property
    def foot_angle(self) -> float:
        """Footplate tilt, front edge up [rad]."""
        (x0, z0), (x1, z1) = self.foot_back, self.foot_front
        return math.atan2(z1 - z0, x1 - x0)


def _floats(s: str | None, n: int = 3) -> np.ndarray:
    return np.array([float(v) for v in s.split()]) if s else np.zeros(n)


def _rpy_matrix(rpy) -> np.ndarray:
    r, p, y = rpy
    rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
    return rz @ ry @ rx


@cache
def staxi_colliders(urdf: Path = URDF) -> list[tuple[str, str, dict, np.ndarray]]:
    """Every collision shape of the Staxi at its default joint positions: (link, type, size, 4x4 pose in chair)."""
    root = ET.parse(urdf).getroot()
    joint_pose = {}
    for j in root.findall("joint"):
        o = j.find("origin")
        t = np.eye(4)
        t[:3, :3] = _rpy_matrix(_floats(o.get("rpy")))
        t[:3, 3] = _floats(o.get("xyz"))
        joint_pose[j.find("child").get("link")] = (j.find("parent").get("link"), t)

    def link_pose(name: str) -> np.ndarray:
        if name not in joint_pose:
            return np.eye(4)
        parent, t = joint_pose[name]
        return link_pose(parent) @ t

    out = []
    for link in root.findall("link"):
        lp = link_pose(link.get("name"))
        for c in link.findall("collision"):
            g = c.find("geometry")[0]
            o = c.find("origin")
            t = np.eye(4)
            if o is not None:
                t[:3, :3] = _rpy_matrix(_floats(o.get("rpy")))
                t[:3, 3] = _floats(o.get("xyz"))
            out.append((link.get("name"), g.tag, dict(g.attrib), lp @ t))
    return out


def collider_mesh(kind: str, size: dict, pose: np.ndarray) -> trimesh.Trimesh:
    if kind == "box":
        m = trimesh.creation.box(extents=_floats(size["size"]))
    elif kind == "cylinder":
        m = trimesh.creation.cylinder(radius=float(size["radius"]), height=float(size["length"]), sections=24)
    elif kind == "sphere":
        m = trimesh.creation.icosphere(radius=float(size["radius"]), subdivisions=2)
    else:
        raise ValueError(kind)
    m.apply_transform(pose)
    return m


def chair_collision_mesh(region=((-0.4, 0.9), (-0.45, 0.45), (0.05, 1.2))) -> trimesh.Trimesh:
    """All the Staxi's collision shapes inside ``region`` (x, y, z ranges), as one mesh."""
    meshes = []
    for _, kind, size, pose in staxi_colliders():
        m = collider_mesh(kind, size, pose)
        lo, hi = m.bounds
        if all(lo[i] < region[i][1] and hi[i] > region[i][0] for i in range(3)):
            meshes.append(m)
    return trimesh.util.concatenate(meshes)


def _staxi_params():
    spec = importlib.util.spec_from_file_location("staxi_params", STAXI_DIR / "params.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


@cache
def staxi_seat() -> Seat:
    """The Staxi's seat, from its collision shapes and params.py."""
    cols = staxi_colliders()
    boxes = [(_floats(s["size"]), p) for link, k, s, p in cols if link == "base_link" and k == "box"]
    seat = [(e, p) for e, p in boxes if abs(p[2, 2] - 1.0) < 1e-6 and e[2] < 0.1]      # level slabs
    back = [(e, p) for e, p in boxes if abs(p[2, 2] - 1.0) > 1e-3][0]                  # the tilted one
    seat_top = max(p[2, 3] + e[2] / 2 for e, p in seat)
    seat_front = max(p[0, 3] + e[0] / 2 for e, p in seat)
    half_w = max(e[1] / 2 for e, _ in seat)
    e, p = back
    n = p[:3, 0]                                     # box local +x = the face normal (forward-up)
    up = p[:3, 2]
    face = p[:3, 3] + n * e[0] / 2
    angle = math.atan2(-up[0], up[2])                # recline from vertical
    bottom, top = face - up * e[2] / 2, face + up * e[2] / 2
    pads = [(s, p) for link, k, s, p in cols if link == "armrest_l" and k == "cylinder" and float(s["radius"]) > 0.015]
    s, pp = pads[0]
    axis = pp[:3, 2] * float(s["length"]) / 2
    pad = (tuple(pp[:3, 3] - axis), tuple(pp[:3, 3] + axis))
    bars = [float(s["radius"]) for link, k, s, p in cols if link == "armrest_l" and k == "cylinder" and float(s["radius"]) < 0.015]
    hinge = [p for link, k, s, p in cols if link == "armrest_l"]
    prm = _staxi_params()
    return Seat(
        seat_top_z=float(seat_top), seat_front_x=float(seat_front), seat_half_width=float(half_w),
        back_point=(float(face[0]), float(face[2])), back_angle=float(angle),
        back_bottom_z=float(bottom[2]), back_top_z=float(top[2]), back_half_width=float(e[1] / 2),
        arm_hinge_y=prm.ARM_HINGE[1] / 1000.0, arm_bar_r=bars[0] if bars else 0.011,
        arm_pad_axis=pad, arm_pad_r=float(s["radius"]),
        foot_back=tuple(v / 1000.0 for v in prm.FOOTREST_LOOP["back"]),
        foot_front=tuple(v / 1000.0 for v in prm.FOOTREST_LOOP["front"]),
        foot_tube_r=prm.FOOTREST_TUBE_OD / 2000.0,
        foot_y=(prm.FOOTREST_INNER_Y / 1000.0, prm.FOOTREST_BEND["y"] / 1000.0),
    )
