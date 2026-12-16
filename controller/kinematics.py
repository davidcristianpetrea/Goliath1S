"""Analytic leg kinematics for the Alpha 1S (5-DOF legs, no hip yaw).

All quantities are SI (metres, radians) in the torso FLU frame used everywhere in
Goliath1S: +x forward, +y left, +z up, origin at the MuJoCo torso body origin.
Numbers below are measured from models/alpha1s_v5.xml at q = 0 (straight legs)
and are checked against MuJoCo forward kinematics by tests/test_kinematics.py.

Joint sign conventions (sim joint space, identical on both legs):
  hip roll / ankle roll : +q = abduction (foot moves outward), axes are mirrored
  hip pitch / knee / ankle pitch : rotation about +y (left), +knee = flexion,
                                   -hip pitch = hip flexion (leg forward)
Flat foot <=> hip_pitch + knee + ankle_pitch == foot pitch target.

The C++ port lives in firmware/goliath1s_esp32/src/core/kinematics.h and must stay
line-for-line equivalent (verified on target by the golden-vector self test).
"""
from __future__ import annotations

import math
from dataclasses import dataclass

# ---- geometry (metres) -------------------------------------------------------
HIP_ROLL_Y = 0.02933        # |y| of hip-roll axis
HIP_ROLL_Z = -0.06159       # z of hip-roll axis
HIP_PITCH_X = -0.03008      # x of hip-pitch axis
ROLL_TO_PITCH = 0.04582     # hip-roll axis -> hip-pitch axis, along the leg
ANKLE_TO_ROLL = 0.03553     # ankle-pitch axis -> ankle-roll axis, along the foot
ROLL_LAT_OFFSET = 0.00664   # ankle-roll axis sits this much inward of hip-roll axis
THIGH_X = 0.00031           # knee is 0.31 mm forward of hip pitch at q = 0
THIGH_Z = 0.04698
SHANK = 0.05921
ROLL_TO_SOLE = 0.02358      # ankle-roll axis -> sole plane
SOLE_Y_OUT = 0.02193        # sole centre is this much outward of the ankle point
FOOT_HALF_LEN = 0.05455
FOOT_HALF_WID = 0.03990

THIGH = math.hypot(THIGH_X, THIGH_Z)
THIGH_ANG = math.atan2(-THIGH_X, THIGH_Z)   # angle from "down", +backward

# Ankle point (on ankle-roll axis, below the ankle-pitch axis) at q = 0, |y|:
ANKLE0_Y = HIP_ROLL_Y - ROLL_LAT_OFFSET
ANKLE0_Z = HIP_ROLL_Z - (ROLL_TO_PITCH + THIGH_Z + SHANK + ANKLE_TO_ROLL)
LEG_LEN0 = ROLL_TO_PITCH + THIGH_Z + SHANK + ANKLE_TO_ROLL  # 0.18754 m


@dataclass
class FootTarget:
    """Ankle point position in torso frame + foot orientation relative to torso."""
    x: float
    y: float
    z: float
    roll: float = 0.0   # rotation about torso +x
    pitch: float = 0.0  # rotation about torso +y (+ = toes down)


def clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else hi if v > hi else v


def leg_ik(t: FootTarget, side: int) -> tuple[list[float], bool]:
    """Return ([hip_roll, hip_pitch, knee, ankle_pitch, ankle_roll], reachable).

    side = +1 for the left leg, -1 for the right leg.
    """
    s = 1.0 if side > 0 else -1.0
    # Leg-local lateral coordinates: outward positive.
    y_out = s * t.y - HIP_ROLL_Y
    z_rel = t.z - HIP_ROLL_Z
    # Point on the ankle-roll axis relative to the hip-roll axis, in the roll plane.
    r2 = y_out * y_out + z_rel * z_rel
    d = ROLL_LAT_OFFSET
    L = math.sqrt(max(r2 - d * d, 1e-9))
    beta = math.atan2(y_out, -z_rel)
    hip_roll = beta + math.atan2(d, L)

    # Pitch plane: ankle-pitch point relative to the hip-pitch point.
    # The foot pitch rotates the ankle-roll -> ankle-pitch lever.
    px = t.x - HIP_PITCH_X + ANKLE_TO_ROLL * math.sin(t.pitch)
    pz = -(L - ROLL_TO_PITCH - ANKLE_TO_ROLL * math.cos(t.pitch))
    a, b = THIGH, SHANK
    d2 = px * px + pz * pz
    c = (d2 - a * a - b * b) / (2.0 * a * b)
    reachable = -1.0 <= c <= 1.0
    c = clamp(c, -1.0, 1.0)
    gamma = math.acos(c)                       # >= 0  (knee flexion only)
    psi = math.atan2(-px, -pz)                 # target angle from down, +backward
    beta1 = psi - math.atan2(b * math.sin(gamma), a + b * math.cos(gamma))
    hip_pitch = beta1 - THIGH_ANG
    knee = gamma + THIGH_ANG
    ankle_pitch = t.pitch - hip_pitch - knee
    ankle_roll = s * t.roll - hip_roll
    return [hip_roll, hip_pitch, knee, ankle_pitch, ankle_roll], reachable


def default_ankle(side: int) -> tuple[float, float, float]:
    """Ankle point at q = 0 (straight leg) for side +1 (left) / -1 (right)."""
    return (HIP_PITCH_X + THIGH_X, side * ANKLE0_Y, ANKLE0_Z)
