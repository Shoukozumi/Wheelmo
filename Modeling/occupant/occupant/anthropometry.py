"""Body measurements for each mannequin preset, in metres and kilograms, tagged by source.

Source tags (full derivations in docs/research/anthropometry.md):
    [M]  measured near the target (NHANES men at BMI 51-61)
    [R]  regression within the data (ANSUR II, US Army 2012, 4,082 men)
    [X]  ANSUR II regression on stature and BMI, extrapolated past its BMI 43.5 limit (mean of linear and
         log-log fits, calibrated against NHANES where possible)
    [E]  estimate or geometric derivation
    [D]  segment masses from scan-based (DXA) studies of obese men (Merrill 2019/2020, Chambers 2010,
         Matrangola 2008), trends extended to the target BMI

Seated dimensions are above a hard, uncompressed seat ("erect" posture); the mannequin builder reclines the
trunk with the backrest.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field


def _r(circumference: float) -> float:
    """Radius of a circle with this circumference."""
    return circumference / (2 * math.pi)


@dataclass(frozen=True)
class Anthropometry:
    name: str
    stature: float
    mass: float
    # trunk and head, seated
    sitting_height: float          # seat to vertex
    shoulder_height_sitting: float  # seat to acromion
    elbow_rest_height: float       # seat to the underside of the elbow, forearm horizontal
    head_length: float
    head_breadth: float
    head_height: float             # vertex to chin
    neck_breadth: float
    biacromial_breadth: float      # between the shoulder joints' bony tips
    bideltoid_breadth: float       # across the shoulders, arms included
    chest_breadth: float           # torso at nipple level as a rounded box (width)
    chest_depth: float
    chest_height: float            # nipple level above the seat
    waist_breadth: float
    abdominal_depth_sitting: float  # backrest to the front of the abdomen
    abdomen_peak_height: float     # height of the abdomen's furthest point above the seat
    hip_breadth_sitting: float
    hip_depth: float               # trunk depth at hip level, back to where the thighs take over
    elbow_breadth: float           # elbow to elbow, forearms forward
    # hips and legs
    hip_joint_above_seat: float
    hip_joint_forward_of_back: float
    hip_joint_spacing: float
    hip_knee_length: float
    knee_ankle_length: float
    knee_knee_breadth: float
    thigh_radius: float            # near the hip
    thigh_flatness: float          # thickness / width of the thigh pressed on the seat
    knee_radius: float
    calf_radius: float
    ankle_radius: float
    ankle_height: float            # ankle joint above the shoe sole
    foot_length: float
    foot_breadth: float
    foot_height: float
    # arms
    upper_arm_length: float        # shoulder joint to elbow joint
    upper_arm_radius: float
    elbow_radius: float
    forearm_length: float
    forearm_radius: float
    wrist_radius: float
    hand_length: float
    hand_breadth: float
    hand_thickness: float
    # mass of each body part, both sides together [kg]
    segment_masses: dict[str, float] = field(default_factory=dict)
    # contact colliders
    thigh_collider_radius: float = 0.08

    @property
    def bmi(self) -> float:
        return self.mass / self.stature**2

    @property
    def segment_fractions(self) -> dict[str, float]:
        total = sum(self.segment_masses.values())
        return {k: v / total for k, v in self.segment_masses.items()}


LB = 0.45359237

OBESE_180CM_181KG = Anthropometry(
    name="obese_180cm_181kg",
    stature=1.80,                       # [user]
    mass=400 * LB,                      # [user] 400 lb = 181.4 kg, BMI 56
    sitting_height=0.946,               # [X] high confidence (weak BMI effect)
    shoulder_height_sitting=0.656,      # [X]
    elbow_rest_height=0.30,             # [X] low confidence
    head_length=0.212,                  # [X]
    head_breadth=0.166,                 # [X]
    head_height=0.24,                   # [E]
    neck_breadth=0.175,                 # [E] from neck circumference 53 cm [X]
    biacromial_breadth=0.467,           # [X]
    bideltoid_breadth=0.69,             # [X] about the chair's full width (0.686 m)
    chest_breadth=0.50,                 # [E] 50 x 40 rounded box matching chest girth 158 cm [X]
    chest_depth=0.405,                  # [X]
    chest_height=0.45,                  # [E]
    waist_breadth=0.527,                # [X] waist girth 160 cm [M]
    abdominal_depth_sitting=0.50,       # [X] 47 cm + 3 cm lumbar gap: abdomen front ~50 cm ahead of the backrest [E]
    abdomen_peak_height=0.25,           # [E] 20-30 cm; the abdomen rests on the thighs (thigh top 26.5 cm)
    hip_breadth_sitting=0.56,           # [X] 53-58; hip girth 153 cm [M]. 5 cm wider than the 51 cm seat
    hip_depth=0.42,                     # [E] buttock depth 40.4 cm [X]
    elbow_breadth=0.86,                 # [X] 83-89: ~9 cm past each side of the chair
    hip_joint_above_seat=0.115,         # [E] ~10 cm plus thicker tissue under the ischia
    hip_joint_forward_of_back=0.22,     # [E] buttock-knee 68.9 - thigh length 41 - knee tissue
    hip_joint_spacing=0.19,             # [E] skeletal, little BMI effect
    hip_knee_length=0.41,               # [X]
    knee_ankle_length=0.422,            # [X]
    knee_knee_breadth=0.50,             # [E] 45-60 natural sitting
    thigh_radius=_r(0.97),              # [X] proximal thigh girth 97 cm (mid-thigh 80 cm [M])
    thigh_flatness=0.85,                # [E] thigh thickness on the seat 26.5 cm [X]
    knee_radius=_r(0.585) - 0.008,      # [X] girth above the knee 58.5 cm
    calf_radius=_r(0.535),              # [M] calf girth 53.5 cm
    ankle_radius=_r(0.29),              # [X]
    ankle_height=0.09,                  # [E] in shoes
    foot_length=0.29,                   # [X]
    foot_breadth=0.116,                 # [X]
    foot_height=0.09,                   # [E] shod foot
    upper_arm_length=0.30,              # [E] acromion-radiale 35.0 [X] minus ~5 cm to the joint centre
    upper_arm_radius=_r(0.53),          # [E] girth 53 cm near the armpit (49 mid [M])
    elbow_radius=_r(0.40),              # [E] girth 40 cm above the elbow
    forearm_length=0.276,               # [R]
    forearm_radius=_r(0.42) * 0.95,     # [X] max forearm girth 42 cm
    wrist_radius=_r(0.21),              # [X]
    hand_length=0.205,                  # [X]
    hand_breadth=0.099,                 # [X]
    hand_thickness=0.037,               # [E]
    segment_masses=dict(                # [D] research table (181.0 kg), rescaled to the preset's mass
        trunk=100.7, head=5.6, neck=2.6, upper_arm=2 * 6.7, forearm=2 * 2.35, hand=2 * 0.6,
        thigh=2 * 19.0, shank=2 * 6.0, foot=2 * 1.4),
)

PRESETS = {p.name: p for p in (OBESE_180CM_181KG,)}
