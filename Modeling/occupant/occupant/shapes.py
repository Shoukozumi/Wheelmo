"""Mesh building blocks for the mannequin (numpy + trimesh): lofted superellipse sections, tapered limbs,
ellipsoids, and the mass properties of a set of solids."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
import trimesh


def _unit(v) -> np.ndarray:
    v = np.asarray(v, dtype=float)
    return v / np.linalg.norm(v)


def frame_from_axis(axis, hint=(0.0, 1.0, 0.0)) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Right-handed (u, v, w) with w along ``axis`` and u as close to ``hint`` as possible."""
    w = _unit(axis)
    u = np.asarray(hint, float) - np.dot(hint, w) * w
    if np.linalg.norm(u) < 1e-6:
        u = np.cross(w, [1.0, 0.0, 0.0]) if abs(w[0]) < 0.9 else np.cross(w, [0.0, 1.0, 0.0])
    u = _unit(u)
    return u, np.cross(w, u), w


@dataclass(frozen=True)
class Section:
    """A superellipse cross-section: centre, the section plane's axes u (half-size a) and v (half-size b)."""

    centre: tuple[float, float, float]
    u: tuple[float, float, float]
    v: tuple[float, float, float]
    a: float
    b: float
    n: float = 2.0  # superellipse exponent: 2 = ellipse, larger = boxier


def _ring(s: Section, k: int) -> np.ndarray:
    t = np.linspace(0.0, 2.0 * np.pi, k, endpoint=False)
    c, si = np.cos(t), np.sin(t)
    e = 2.0 / s.n
    x = s.a * np.sign(c) * np.abs(c) ** e
    y = s.b * np.sign(si) * np.abs(si) ** e
    return np.asarray(s.centre) + np.outer(x, s.u) + np.outer(y, s.v)


def loft(sections: list[Section], k: int = 48) -> trimesh.Trimesh:
    """Closed mesh through the sections in order, capped at both ends."""
    rings = [_ring(s, k) for s in sections]
    v = np.concatenate(rings + [np.asarray([sections[0].centre]), np.asarray([sections[-1].centre])])
    f = []
    for r in range(len(rings) - 1):
        for i in range(k):
            a, b = r * k + i, r * k + (i + 1) % k
            c, d = a + k, b + k
            f += [(a, b, d), (a, d, c)]
    c0, c1 = len(v) - 2, len(v) - 1
    last = (len(rings) - 1) * k
    for i in range(k):
        f.append((c0, (i + 1) % k, i))
        f.append((c1, last + i, last + (i + 1) % k))
    m = trimesh.Trimesh(v, np.asarray(f), process=True)
    if m.volume < 0:
        m.invert()
    return m


def limb(p0, p1, r0: float, r1: float, hint=(0.0, 1.0, 0.0), k: int = 32, flat: float = 1.0) -> trimesh.Trimesh:
    """Tapered limb from p0 (radius r0) to p1 (radius r1) with rounded ends.

    ``flat`` < 1 squashes the section along the second axis (e.g. a thigh pressed on a seat).
    """
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    u, v, w = frame_from_axis(p1 - p0, hint)
    secs = []
    for t in np.linspace(-1.0, 0.0, 6)[:-1]:  # hemispherical-ish cap at p0
        ang = (t + 1.0) * np.pi / 2
        secs.append(Section(tuple(p0 - w * r0 * np.cos(ang)), tuple(u), tuple(v),
                            max(r0 * np.sin(ang), 1e-4), max(r0 * np.sin(ang) * flat, 1e-4)))
    for t in np.linspace(0.0, 1.0, 6):
        r = r0 + t * (r1 - r0)
        secs.append(Section(tuple(p0 + t * (p1 - p0)), tuple(u), tuple(v), r, r * flat))
    for t in np.linspace(0.0, 1.0, 6)[1:]:
        ang = t * np.pi / 2
        secs.append(Section(tuple(p1 + w * r1 * np.sin(ang)), tuple(u), tuple(v),
                            max(r1 * np.cos(ang), 1e-4), max(r1 * np.cos(ang) * flat, 1e-4)))
    return loft(secs, k)


def ellipsoid(centre, radii, rot: np.ndarray | None = None, subdivisions: int = 3) -> trimesh.Trimesh:
    """Ellipsoid with semi-axes ``radii`` along the columns of ``rot`` (identity: x, y, z)."""
    m = trimesh.creation.icosphere(subdivisions=subdivisions)
    m.vertices *= np.asarray(radii, float)
    if rot is not None:
        m.vertices = m.vertices @ np.asarray(rot).T
    m.vertices += np.asarray(centre, float)
    return m


@dataclass
class MassProperties:
    mass: float
    com: np.ndarray       # (3,)
    inertia: np.ndarray   # (3, 3) about the centre of mass

    def principal(self) -> tuple[np.ndarray, np.ndarray]:
        """Principal moments (3,) and the rotation matrix whose columns are the principal axes (det +1)."""
        w, r = np.linalg.eigh(self.inertia)
        if np.linalg.det(r) < 0:
            r[:, 2] *= -1
        return w, r


def combine(parts: list[tuple[trimesh.Trimesh, float]]) -> MassProperties:
    """Mass properties of solids of uniform density, each scaled to the given mass."""
    total = sum(m for _, m in parts)
    com = sum(m * mesh.center_mass for mesh, m in parts) / total
    inertia = np.zeros((3, 3))
    for mesh, m in parts:
        i_c = mesh.moment_inertia * (m / mesh.mass)  # trimesh: about the mesh's own centre of mass, density 1
        d = mesh.center_mass - com
        inertia += i_c + m * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    return MassProperties(total, com, inertia)
