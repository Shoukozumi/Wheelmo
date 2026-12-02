"""Write a mannequin as a single USD rigid body: smooth visual meshes, simple colliders, explicit mass properties.

Needs ``pxr`` (in the Simulations environment). Layout of the file::

    /Occupant                       Xform, RigidBodyAPI, MassAPI (mass, centre of mass, principal inertia)
      /visuals/<segment>            Mesh per body segment (no physics; Isaac Lab's ray casters still hit them)
      /collisions/<name>            Cube / Capsule / Sphere with CollisionAPI, purpose = guide (hidden in viewers)
      /PhysicsMaterials/clothing    friction of clothing on the chair, bound to every collider

The body's frame is the chair frame of the seat it was posed on, so spawning it at the chair's pose seats it.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from .mannequin import Collider, Mannequin


def _quat_wxyz(rot: np.ndarray) -> tuple[float, float, float, float]:
    x, y, z, w = Rotation.from_matrix(rot).as_quat()
    return float(w), float(x), float(y), float(z)


def write_usd(m: Mannequin, path: Path, friction: float, restitution: float = 0.0) -> None:
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt  # noqa: PLC0415

    path = Path(path)
    if path.exists():
        path.unlink()
    stage = Usd.Stage.CreateNew(str(path))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    root = UsdGeom.Xform.Define(stage, "/Occupant")
    stage.SetDefaultPrim(root.GetPrim())
    root.GetPrim().SetCustomDataByKey("wheelmo:description", m.description)

    UsdPhysics.RigidBodyAPI.Apply(root.GetPrim())
    mp = m.mass_properties
    moments, axes = mp.principal()
    w, x, y, z = _quat_wxyz(axes)
    mass_api = UsdPhysics.MassAPI.Apply(root.GetPrim())
    mass_api.CreateMassAttr(float(mp.mass))
    mass_api.CreateCenterOfMassAttr(Gf.Vec3f(*map(float, mp.com)))
    mass_api.CreateDiagonalInertiaAttr(Gf.Vec3f(*map(float, moments)))
    mass_api.CreatePrincipalAxesAttr(Gf.Quatf(w, x, y, z))

    mat_path = "/Occupant/PhysicsMaterials/clothing"
    material = UsdShade.Material.Define(stage, mat_path)
    phys = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    phys.CreateStaticFrictionAttr(float(friction))
    phys.CreateDynamicFrictionAttr(float(friction))
    phys.CreateRestitutionAttr(float(restitution))

    UsdGeom.Scope.Define(stage, "/Occupant/visuals")
    for seg in m.segments:
        mesh = UsdGeom.Mesh.Define(stage, f"/Occupant/visuals/{seg.name}")
        v, f = seg.mesh.vertices, seg.mesh.faces
        mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(v, dtype=np.float32)))
        mesh.CreateFaceVertexCountsAttr(Vt.IntArray([3] * len(f)))
        mesh.CreateFaceVertexIndicesAttr(Vt.IntArray(f.reshape(-1).astype(int).tolist()))
        mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
        mesh.CreateDisplayColorAttr(Vt.Vec3fArray([Gf.Vec3f(*seg.color)]))
        lo, hi = v.min(0), v.max(0)
        mesh.CreateExtentAttr(Vt.Vec3fArray([Gf.Vec3f(*map(float, lo)), Gf.Vec3f(*map(float, hi))]))

    UsdGeom.Scope.Define(stage, "/Occupant/collisions")
    for c in m.colliders:
        _collider(stage, f"/Occupant/collisions/{c.name}", c, mat_path)
    stage.GetRootLayer().Save()


def _collider(stage, prim_path: str, c: Collider, material_path: str) -> None:
    from pxr import Gf, UsdGeom, UsdPhysics, UsdShade  # noqa: PLC0415

    if c.kind == "box":
        g = UsdGeom.Cube.Define(stage, prim_path)
        g.CreateSizeAttr(1.0)
        scale = Gf.Vec3f(*map(float, c.size))
    elif c.kind == "capsule":  # size = (radius, length between the end-sphere centres), axis = local z
        g = UsdGeom.Capsule.Define(stage, prim_path)
        g.CreateRadiusAttr(float(c.size[0]))
        g.CreateHeightAttr(float(c.size[1]))
        g.CreateAxisAttr(UsdGeom.Tokens.z)
        scale = None
    elif c.kind == "sphere":
        g = UsdGeom.Sphere.Define(stage, prim_path)
        g.CreateRadiusAttr(float(c.size[0]))
        scale = None
    else:
        raise ValueError(c.kind)
    xf = UsdGeom.Xformable(g)
    xf.AddTranslateOp().Set(Gf.Vec3d(*map(float, c.pos)))
    w, x, y, z = _quat_wxyz(c.rot)
    xf.AddOrientOp().Set(Gf.Quatf(w, x, y, z))
    if scale is not None:
        xf.AddScaleOp().Set(scale)
    g.CreatePurposeAttr(UsdGeom.Tokens.guide)
    UsdPhysics.CollisionAPI.Apply(g.GetPrim())
    UsdShade.MaterialBindingAPI.Apply(g.GetPrim()).Bind(
        UsdShade.Material(stage.GetPrimAtPath(material_path)), UsdShade.Tokens.weakerThanDescendants, "physics")
