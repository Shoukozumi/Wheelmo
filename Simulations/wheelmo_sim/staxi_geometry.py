"""Staxi wheelchair geometry for experiments, read from the CAD build in ``../Modeling/staxi/out`` (no Isaac Lab).

The URDF there is the source of truth for joint positions, masses and collision shapes, and its link meshes give
the chair's outline seen from above. Experiments load the chair from that folder; nothing is copied here.
Rebuild with ``Modeling/staxi/build.py`` and then ``Modeling/staxi/make_usd.sh``.

Chair frame: metres, origin on the floor midway between the rear wheels (under the rear axle), X forward,
Y left, Z up. The rear axle is at x = 0.0005, z = 0.0975.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from dataclasses import dataclass
from functools import cache
from pathlib import Path

import numpy as np

STAXI_DIR = Path(__file__).resolve().parents[2] / "Modeling" / "staxi"
OUT = STAXI_DIR / "out"
URDF = OUT / "staxi_wheelchair.urdf"
USD = OUT / "usd" / "staxi_wheelchair" / "staxi_wheelchair.usda"
BUILD_HINT = (f"Build it with:\n  ~/.venvs/wheelchair/bin/python {STAXI_DIR / 'build.py'}\n"
              f"  bash {STAXI_DIR / 'make_usd.sh'}")


def check_usd() -> None:
    """Stop with a hint if the chair's USD is missing or older than its URDF."""
    if not URDF.exists() or not USD.exists() or USD.stat().st_mtime < URDF.stat().st_mtime:
        raise SystemExit(f"The Staxi USD at {USD} is missing or older than the URDF. {BUILD_HINT}")


def _floats(text: str | None, n: int = 3) -> np.ndarray:
    return np.array([float(v) for v in text.split()]) if text else np.zeros(n)


@dataclass(frozen=True)
class Link:
    name: str
    mass: float
    com: np.ndarray          # in the link frame
    inertia: np.ndarray      # 3x3 about the CoM, link frame
    meshes: tuple[Path, ...]  # visual meshes (metres, link frame)
    cylinders: tuple[tuple[float, float], ...]  # collision cylinders (radius, length)


@dataclass(frozen=True)
class Joint:
    name: str
    parent: str
    child: str
    origin: np.ndarray  # child frame position in the parent frame (all joints have rpy 0)
    axis: np.ndarray


@cache
def load_urdf(path: Path = URDF) -> tuple[dict[str, Link], dict[str, Joint]]:
    """Links and joints of the Staxi URDF."""
    root = ET.parse(path).getroot()
    links = {}
    for el in root.findall("link"):
        inertial = el.find("inertial")
        mass, com, inertia = 0.0, np.zeros(3), np.zeros((3, 3))
        if inertial is not None:
            mass = float(inertial.find("mass").get("value"))
            com = _floats(inertial.find("origin").get("xyz"))
            i = {k: float(v) for k, v in inertial.find("inertia").attrib.items()}
            inertia = np.array([[i["ixx"], i["ixy"], i["ixz"]], [i["ixy"], i["iyy"], i["iyz"]],
                                [i["ixz"], i["iyz"], i["izz"]]])
        meshes = tuple(path.parent / v.find("geometry/mesh").get("filename")
                       for v in el.findall("visual") if v.find("geometry/mesh") is not None)
        cylinders = tuple((float(c.get("radius")), float(c.get("length")))
                          for c in (v.find("geometry/cylinder") for v in el.findall("collision")) if c is not None)
        links[el.get("name")] = Link(el.get("name"), mass, com, inertia, meshes, cylinders)
    joints = {}
    for el in root.findall("joint"):
        origin = el.find("origin")
        if origin is not None and np.any(_floats(origin.get("rpy"))):
            raise ValueError(f"joint {el.get('name')} is rotated; staxi_geometry assumes rpy 0")
        joints[el.get("name")] = Joint(el.get("name"), el.find("parent").get("link"), el.find("child").get("link"),
                                       _floats(origin.get("xyz") if origin is not None else None),
                                       _floats(el.find("axis").get("xyz")) if el.find("axis") is not None else np.zeros(3))
    return links, joints


def link_origins() -> dict[str, np.ndarray]:
    """Each link's frame origin in the chair (base_link) frame with every joint at zero."""
    _, joints = load_urdf()
    by_child = {j.child: j for j in joints.values()}
    out = {"base_link": np.zeros(3)}

    def origin(link: str) -> np.ndarray:
        if link not in out:
            j = by_child[link]
            out[link] = origin(j.parent) + j.origin
        return out[link]

    for link in load_urdf()[0]:
        origin(link)
    return out


@dataclass(frozen=True)
class StaxiGeometry:
    """The numbers experiments need, all in metres / kg in the chair frame."""

    rear_wheel_radius: float     # collision cylinder (tyre crown)
    rear_wheels: np.ndarray      # (2, 3) wheel centres, [left, right]
    caster_swivels: np.ndarray   # (2, 3) swivel joint origins (on the swivel axis), [left, right]
    caster_axle: np.ndarray      # (3,) caster wheel centre relative to its swivel joint, fork at 0 (trail is -x)
    caster_wheel_radius: float
    mass: float                  # whole chair
    com: np.ndarray              # whole chair centre of mass, every joint at zero

    @property
    def track(self) -> float:
        """Distance between the rear wheels' centre planes."""
        return float(self.rear_wheels[0, 1] - self.rear_wheels[1, 1])


@cache
def staxi_geometry() -> StaxiGeometry:
    links, joints = load_urdf()
    origins = link_origins()
    mass = sum(l.mass for l in links.values())
    com = sum(l.mass * (origins[n] + l.com) for n, l in links.items()) / mass
    return StaxiGeometry(
        rear_wheel_radius=links["rear_wheel_l"].cylinders[0][0],
        rear_wheels=np.stack([origins["rear_wheel_l"], origins["rear_wheel_r"]]),
        caster_swivels=np.stack([origins["caster_fork_l"], origins["caster_fork_r"]]),
        caster_axle=joints["caster_wheel_l_joint"].origin.copy(),
        caster_wheel_radius=links["caster_wheel_l"].cylinders[0][0],
        mass=float(mass),
        com=com,
    )


# ------------------------------------------------------------------------------------------------------
# Outline seen from above
# ------------------------------------------------------------------------------------------------------

CASTER_LINKS = ("caster_fork", "caster_wheel")


@cache
def plan_outlines():
    """The chair's outline seen from above, as shapely polygons.

    Returns ``(body, caster)``: ``body`` is everything except the caster forks and wheels, in the chair frame;
    ``caster`` is one caster's fork + wheel, in its swivel frame (swivel axis at the origin, fork at zero:
    the wheel trails toward -x). Each mesh part's convex hull is merged, which is within ~13 mm of the exact
    projection and never smaller. Armrests are down; the rear and anti-tip wheels look the same at any spin.
    """
    import shapely  # noqa: PLC0415 - only the outline needs these
    import trimesh  # noqa: PLC0415
    from shapely.geometry import MultiPoint, Polygon  # noqa: PLC0415

    links, joints = load_urdf()
    origins = link_origins()

    def hulls(link: str, offset: np.ndarray) -> list:
        out = []
        for mesh_path in links[link].meshes:
            for part in trimesh.load(mesh_path).split(only_watertight=False):
                out.append(MultiPoint(part.vertices[:, :2] + offset[:2]).convex_hull)
        return out

    def solid(polys: list) -> Polygon:
        merged = shapely.union_all(polys)
        largest = max(getattr(merged, "geoms", [merged]), key=lambda g: g.area)
        return Polygon(largest.exterior)  # fill holes: only the outer edge can meet a wall

    body = solid([h for name in links if not name.startswith(CASTER_LINKS) for h in hulls(name, origins[name])])
    caster = solid(hulls("caster_fork_l", np.zeros(3)) + hulls("caster_wheel_l", joints["caster_wheel_l_joint"].origin))
    return body, caster
