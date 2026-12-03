"""Every dimension of the Wheelmo kit on the Staxi, in mm, chair frame (X forward, Y left, Z up, origin on the floor
midway between the rear wheels). Tags:

    [study]  from the LiDAR-placement search (Simulations/experiments/lidar_placement, 2026-12-02)
    [staxi]  from the Staxi CAD (Modeling/staxi/params.py)
    [S]      Livox Mid-360S documents (Modeling/livox_mid360s)
    [est]    our design choice; change freely

Only the LiDAR mount for now. The drive kit and the cameras come later.
"""

import math
from pathlib import Path

ROOT = Path(__file__).resolve().parent
LIVOX_STEP = ROOT.parent / "livox_mid360s" / "source" / "cad" / "mid-360S.stp"  # Livox's official STEP (not in git)
OCCUPANT_STL = ROOT.parent / "occupant" / "out" / "obese_180cm_181kg.stl"           # metres, chair frame

# ---------------------------------------------------------------- the sensor: where the search put it
SENSOR_POS = (-181.2, -253.0, 1600.0)  # [study] optical centre: 80 mm ahead of the handle corner, over the right post
SENSOR_INVERTED = True                 # [study] dome down
SENSOR_PITCH = 5.0                     # [study] deg, plate tipped down at the front (0-10 all pass)
SENSOR_ROLL_OUT = 10.0                 # [study] deg, plate tipped down on the outer (right) side
SENSOR_YAW = 0.0                       # [study] deg, cable connector pointing back, toward the pole
# Sensor axes in the chair frame (columns x, y, z), from the study's code, to check the CAD against [study]
SENSOR_AXES = ((0.996195, 0.0, -0.087156),
               (0.015134, -0.984808, 0.172987),
               (-0.085832, -0.173648, -0.98106))

# ---------------------------------------------------------------- the push-handle post it clamps to [staxi]
POST_BOTTOM = (42.8, -255.0, 127.0)    # right post (the CAD's left one mirrored)
PUSH_CORNER = (-261.2, -253.0, 1000.0)
POST_W, POST_D = 24.0, 40.0            # oval: across (Y) x deep (fore-aft)
POST_BEND_START_Z = 943.0              # the bend into the crossbar starts ~60 mm below the corner (R 60, 90 deg)

# ---------------------------------------------------------------- the mount [est] unless noted
# The study modelled the pole rising out of the handle corner. A real pole can't go through the tube, and behind
# the post is the brake squeeze bar (its arms at |y| 230 swing up to the handle when squeezed), so the pole stands
# just outboard of the right post, clamped to it twice. The sensor stays exactly where the study put it.
POLE_OD, POLE_WALL = 25.0, 2.0         # aluminium tube, 25 x 2 (6061-T6)
CLAMP_WALL = 6.0                       # clamp jaws around the post and the pole
CLAMP_LEN = 30.0                       # along the post / pole
CLAMP_Z = (830.0, 915.0)               # two clamps on the straight part of the post (bend starts at 943)
POLE_Y = PUSH_CORNER[1] - (POST_W / 2 + CLAMP_WALL + CLAMP_WALL + POLE_OD / 2)   # -290.5: collar beside the post clamp
POLE_BOTTOM_Z = 800.0
PLATE = (100.0, 100.0, 4.0)            # [S] heat-sink plate: >= 3 mm metal, >= 100 cm2 exposed
SENSOR_BASE_Z_S = -47.0                # [S] mounting face, sensor frame (origin 47 mm above it)
FLANGE_D, FLANGE_T = 40.0, 6.0         # round flange screwed to the plate's top
STUB_LEN = 24.0                        # stub from the flange up to the arm (along the plate normal)
ARM_OD = 20.0                          # arm from the pole's top block to the stub
TOP_BLOCK = 36.0                       # cube at the pole top that holds the arm

# ---------------------------------------------------------------- checks the build makes
TOP_LIMIT = 1800.0                     # aircraft doors (~1.83 m); door closers hang to 1.98 m
CHAIR_HALF_WIDTH = 345.0               # [staxi] rear wheels
MIN_GAP_BRAKE = 5.0                    # pole and clamps vs the brake bar, at rest and squeezed
MIN_GAP_OCCUPANT = 100.0               # [study] sensor and bracket vs the occupant


def post_axis_at(z: float) -> tuple[float, float, float]:
    """Point on the right post's axis at height z (the straight part)."""
    (x0, y0, z0), (x1, y1, z1) = POST_BOTTOM, PUSH_CORNER
    t = (z - z0) / (z1 - z0)
    return (x0 + t * (x1 - x0), y0 + t * (y1 - y0), z)


def post_direction() -> tuple[float, float, float]:
    d = [b - a for a, b in zip(POST_BOTTOM, PUSH_CORNER)]
    n = math.sqrt(sum(c * c for c in d))
    return tuple(c / n for c in d)


# Pole axis 91 mm behind-and-outboard of the sensor axis: far enough that the 100 mm plate (half-diagonal 71) clears
# it, and close to the study's 80 mm, so the narrow wedge of view it blocks is about the same (~16 deg, rear-right).
# Outboard (|y| 290) it stays clear of the brake bar (|y| <= 240) however far back it goes.
POLE_X = -265.0
