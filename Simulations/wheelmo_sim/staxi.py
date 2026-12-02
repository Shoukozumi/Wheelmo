"""The Staxi wheelchair (built in ``../Modeling/staxi``) as an Isaac Lab articulation.

Import after the Isaac Lab launcher has parsed its arguments, like every Isaac Lab module.

On top of the bare USD this adds:

- **tyre material** on every wheel collider (rear, caster, anti-tip): one friction coefficient. Newton uses a
  single friction value per contact (it reads the material's *dynamic* friction), and MuJoCo combines two surfaces
  by taking the larger, so give the floor the same value (:func:`floor_material`). The collision tyres are
  cylinders that touch the floor along a line, which already resists twisting on the spot; an extra torsional
  coefficient (MuJoCo ``condim`` 4) is available but off by default so that isn't counted twice.
- **drive kit**: ``driven=True`` makes the rear wheels torque-driven (no built-in drive gains; the experiment
  computes torques with :class:`wheelmo_sim.motor.WheelSpeedController`) and adds the motor rotor's inertia.
- **occupant**: :func:`add_occupant` merges a seated person into ``base_link``'s mass, centre of mass and inertia.
- **wheel loads**: :func:`static_wheel_loads` for rolling resistance.
"""

from __future__ import annotations

import re
from collections.abc import Callable
from dataclasses import dataclass

import numpy as np
import torch
from pxr import Sdf, Usd, UsdPhysics

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import Articulation, ArticulationCfg
from isaaclab.sim.utils import clone
from isaaclab.utils import configclass
from isaaclab_newton.sim.schemas import NewtonArticulationCfg
from isaaclab_physx.sim.schemas import PhysxArticulationCfg

from .motor import MotorCfg
from .staxi_geometry import USD, check_usd, load_urdf, staxi_geometry  # noqa: F401 - check_usd re-exported

WHEEL_LINK = re.compile(r"(rear|caster|anti_tip)_wheel_[lr]$")
DRIVE_JOINTS = ["rear_wheel_l_joint", "rear_wheel_r_joint"]
CASTER_WHEEL_JOINTS = ["caster_wheel_l_joint", "caster_wheel_r_joint"]
CASTER_SWIVEL_JOINTS = ["caster_fork_l_joint", "caster_fork_r_joint"]
REAR_WHEELS = ["rear_wheel_l", "rear_wheel_r"]
CASTER_WHEELS = ["caster_wheel_l", "caster_wheel_r"]


def floor_material(friction: float, static_friction: float | None = None) -> sim_utils.RigidBodyMaterialCfg:
    """Floor material with the same friction as the tyres (Newton reads ``dynamic_friction`` only; PhysX also uses
    ``static_friction``, default = ``friction``)."""
    return sim_utils.RigidBodyMaterialCfg(static_friction=static_friction or friction, dynamic_friction=friction,
                                          restitution=0.0)


@clone
def spawn_staxi(prim_path: str, cfg: StaxiSpawnerCfg, *args, **kwargs):
    """Spawn the chair's USD, then give every wheel collider the tyre material (the URDF has no friction, and
    the USD spawner can't target child prims)."""
    prim = sim_utils.spawn_from_usd(prim_path, cfg, *args, **kwargs)
    material = f"{prim.GetPath()}/PhysicsMaterials/tyre"
    tyre = sim_utils.RigidBodyMaterialCfg(static_friction=cfg.tyre_static_friction or cfg.tyre_friction,
                                          dynamic_friction=cfg.tyre_friction, restitution=0.0)
    tyre.func(material, tyre)
    stage = prim.GetStage()
    if cfg.tyre_torsional_friction is not None:
        mat = stage.GetPrimAtPath(material)
        mat.AddAppliedSchema("NewtonMaterialAPI")
        mat.CreateAttribute("newton:torsionalFriction", Sdf.ValueTypeNames.Float).Set(cfg.tyre_torsional_friction)
    frame_material = None
    if cfg.frame_friction is not None:
        frame_material = f"{prim.GetPath()}/PhysicsMaterials/frame"
        frame = sim_utils.RigidBodyMaterialCfg(static_friction=cfg.frame_friction, dynamic_friction=cfg.frame_friction,
                                               restitution=0.0)
        frame.func(frame_material, frame)
    for p in Usd.PrimRange(prim):
        if not p.HasAPI(UsdPhysics.CollisionAPI):
            continue
        if WHEEL_LINK.search(p.GetParent().GetName()):
            sim_utils.bind_physics_material(str(p.GetPath()), material)
            if cfg.tyre_torsional_friction is not None:
                p.CreateAttribute("mjc:condim", Sdf.ValueTypeNames.Int).Set(4)
        elif frame_material is not None:
            sim_utils.bind_physics_material(str(p.GetPath()), frame_material)
    return prim


@configclass
class StaxiSpawnerCfg(sim_utils.UsdFileCfg):
    """The Staxi USD with tyre friction on every wheel."""

    func: Callable = spawn_staxi
    usd_path: str = str(USD)
    tyre_friction: float = 0.5
    """Friction coefficient Newton uses (written as the material's dynamic friction)."""
    tyre_static_friction: float | None = None
    """Static friction for PhysX, which separates the two; None = same as :attr:`tyre_friction`."""
    tyre_torsional_friction: float | None = None
    """Extra resistance to twisting on the spot [m] (torque = this x normal force; Newton's default is 0.005).
    None = off: the cylinder tyres' line contact already resists twisting."""
    frame_friction: float | None = None
    """Friction of every non-wheel collider (frame, cushion, armrests, footrests), e.g. for an occupant sitting on
    it. None = Newton's default (1.0); MuJoCo takes the larger of the two surfaces' values, so set this whenever
    something rests on the chair."""


def staxi_cfg(prim_path: str = "{ENV_REGEX_NS}/Staxi", tyre_friction: float = 0.5,
              tyre_static_friction: float | None = None, tyre_torsional_friction: float | None = None,
              motor: MotorCfg | None = None, pos: tuple[float, float, float] = (0.0, 0.0, 0.004),
              frame_friction: float | None = None) -> ArticulationCfg:
    """Articulation config for the Staxi. With ``motor`` the rear wheels are torque-driven (set efforts each
    physics step); without, every joint is passive (brake bar zip-tied, so the rear wheels turn freely)."""
    passive_rear = ["rear_wheel_.*"] if motor is None else []
    actuators = {
        # passive joints: no stiffness, only damping; the wheel bearings have very little friction
        "wheels": ImplicitActuatorCfg(joint_names_expr=passive_rear + ["caster_wheel_.*"], stiffness=0.0, damping=1e-4),
        "casters": ImplicitActuatorCfg(joint_names_expr=["caster_fork_.*"], stiffness=0.0, damping=0.002),
        # tiny wheels: keep damping tiny too, or they stop between bounces and skid
        "anti_tip": ImplicitActuatorCfg(joint_names_expr=["anti_tip_wheel_.*"], stiffness=0.0, damping=1e-5),
        "armrests": ImplicitActuatorCfg(joint_names_expr=["armrest_.*"], stiffness=0.0, damping=0.5),
    }
    if motor is not None:
        # torque pass-through: no gains, the efforts come from WheelSpeedController; armature = motor rotor
        actuators["drive"] = ImplicitActuatorCfg(joint_names_expr=["rear_wheel_.*"], stiffness=0.0, damping=0.0,
                                                 armature=motor.rotor_inertia, joint_effort_limit=motor.torque_limit)
    return ArticulationCfg(
        prim_path=prim_path,
        spawn=StaxiSpawnerCfg(
            tyre_friction=tyre_friction,
            tyre_static_friction=tyre_static_friction,
            tyre_torsional_friction=tyre_torsional_friction,
            frame_friction=frame_friction,
            articulation_props=[
                PhysxArticulationCfg(enabled_self_collisions=False, solver_position_iteration_count=8,
                                     solver_velocity_iteration_count=1, sleep_threshold=0.0),
                NewtonArticulationCfg(self_collision_enabled=False),
            ],
        ),
        init_state=ArticulationCfg.InitialStateCfg(pos=pos, joint_pos={".*": 0.0}),
        actuators=actuators,
    )


def rear_wheel_inertia() -> float:
    """Rear wheel's moment of inertia about its axle [kg·m^2] (without the motor rotor)."""
    return float(load_urdf()[0]["rear_wheel_l"].inertia[1, 1])


# ------------------------------------------------------------------------------------------------------
# Occupant
# ------------------------------------------------------------------------------------------------------


@dataclass
class Occupant:
    """A seated adult as a solid box, rigidly attached to the seat (no sway). [est]

    The centre of mass comes from body-segment fractions (trunk+head+arms 68 %, thighs 20 %, shanks+feet 12 %)
    placed on the Staxi's seat: trunk against the backrest (x ~0, z ~0.80), thighs along the seat (x ~0.25,
    z ~0.62), shanks down to the footrests (x ~0.56, z ~0.38).
    """

    mass: float = 80.0
    com: tuple[float, float, float] = (0.12, 0.0, 0.71)   # [m] chair frame
    size: tuple[float, float, float] = (0.50, 0.40, 0.80)  # [m] box for the inertia (depth, width, height)

    def inertia(self) -> np.ndarray:
        a, b, c = self.size
        return self.mass / 12.0 * np.diag([b * b + c * c, a * a + c * c, a * a + b * b])


def _shift(inertia: np.ndarray, mass: float, d: np.ndarray) -> np.ndarray:
    """Parallel-axis term: ``inertia`` about a point offset by ``d`` from the centre of mass."""
    return inertia + mass * (np.dot(d, d) * np.eye(3) - np.outer(d, d))


def add_occupant(chair: Articulation, occupant: Occupant, env_ids: list[int] | None = None) -> None:
    """Merge ``occupant`` into base_link's mass, centre of mass and inertia (all environments by default)."""
    base = chair.find_bodies("base_link")[0][0]
    m0 = chair.data.body_mass.torch[0, base].item()
    c0 = chair.data.body_com_pos_b.torch[0, base].cpu().numpy().astype(float)
    i0 = chair.data.body_inertia.torch[0, base].cpu().numpy().astype(float).reshape(3, 3)
    mo, co = occupant.mass, np.asarray(occupant.com, dtype=float)
    m = m0 + mo
    c = (m0 * c0 + mo * co) / m
    inertia = _shift(i0, m0, c0 - c) + _shift(occupant.inertia(), mo, co - c)
    dev = chair.device
    ids = torch.arange(chair.num_instances, device=dev) if env_ids is None else torch.tensor(env_ids, device=dev)
    n = len(ids)
    if n == 0:
        return
    chair.set_masses_index(masses=torch.full((n, 1), m, device=dev), body_ids=[base], env_ids=ids)
    coms = torch.tensor(c, dtype=torch.float32, device=dev).repeat(n, 1, 1)
    try:
        chair.set_coms_index(coms=coms, body_ids=[base], env_ids=ids)  # Newton: CoM position
    except AssertionError:  # PhysX: a CoM pose; keep its orientation, move the position
        pose = chair.data.body_com_pose_b.torch[ids][:, [base]].clone()
        pose[..., :3] = coms
        chair.set_coms_index(coms=pose, body_ids=[base], env_ids=ids)
    chair.set_inertias_index(inertias=torch.tensor(inertia.reshape(9), dtype=torch.float32, device=dev).repeat(n, 1, 1),
                             body_ids=[base], env_ids=ids)


# ------------------------------------------------------------------------------------------------------
# Loads
# ------------------------------------------------------------------------------------------------------


def chair_mass_properties(occupant: Occupant | None = None) -> tuple[float, np.ndarray]:
    """(total mass [kg], centre of mass [m] in the chair frame) with every joint at zero, from the URDF plus the
    occupant (no simulator reads, so it is the same on every physics engine)."""
    geo = staxi_geometry()
    if occupant is None:
        return geo.mass, geo.com.copy()
    mass = geo.mass + occupant.mass
    return mass, (geo.mass * geo.com + occupant.mass * np.asarray(occupant.com, dtype=float)) / mass


def base_com(occupant: Occupant | None = None) -> np.ndarray:
    """base_link's own centre of mass [m] in the chair frame (the point ``root_lin_vel_w`` refers to), with the
    occupant merged in when given."""
    link = load_urdf()[0]["base_link"]
    if occupant is None:
        return link.com.copy()
    return (link.mass * link.com + occupant.mass * np.asarray(occupant.com, dtype=float)) / (link.mass + occupant.mass)


def static_wheel_loads(mass: float, com: np.ndarray, g: float = 9.81) -> dict[str, float]:
    """Normal force on each rear wheel and each caster [N] with the chair standing still, casters trailing.
    The anti-tip wheels are off the floor."""
    geo = staxi_geometry()
    x_rear = float(geo.rear_wheels[:, 0].mean())
    x_front = float(geo.caster_swivels[:, 0].mean() + geo.caster_axle[0])
    front = mass * g * (com[0] - x_rear) / (x_front - x_rear)
    rear = mass * g - front
    return {"rear": float(rear) / 2.0, "caster": float(front) / 2.0}
