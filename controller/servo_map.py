"""Joint <-> servo-degree mapping, exactly as the firmware does it (single source).

servo_deg = clamp(round(zero_deg + sign * degrees(q)), min_deg, max_deg)

Used by sim/hardware.py (so the sim sees the same rounding and clamping as the robot)
and by tools/export_firmware.py (robot_map.h).
"""
from __future__ import annotations

import json
import math
import os
from dataclasses import dataclass

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SPEC = os.path.join(ROOT, "config", "robot_spec.json")


@dataclass(frozen=True)
class JointMap:
    label: str
    servo_id: int
    sign: int
    zero_deg: float
    min_deg: int
    max_deg: int


def load(path: str = SPEC) -> list[JointMap]:
    spec = json.load(open(path, encoding="utf-8"))
    out = []
    for j in sorted(spec["joints"], key=lambda j: j["action_idx"]):
        sign = int(j["sim_to_servo_sign"])
        if j["action_idx"] < 10:
            zero = float(j["factory_stand_deg"])  # factory stand = straight legs = q 0
        else:  # arms: keep the pose the old mapping used (factory value at nominal_qpos)
            zero = round(float(j["factory_stand_deg"]) - sign * math.degrees(j["nominal_qpos"]), 2)
        out.append(JointMap(j["label"], int(j["servo_id"]), sign, zero,
                            int(j["safe_deg_min"]), int(j["safe_deg_max"])))
    return out


def c_round(x: float) -> int:
    """C lround(): halves away from zero (Python round() is banker's rounding)."""
    return int(math.floor(x + 0.5)) if x >= 0 else -int(math.floor(-x + 0.5))


def to_servo(jm: JointMap, q: float) -> tuple[int, bool]:
    """(servo degrees, clamped?) for joint angle q (rad)."""
    raw = c_round(jm.zero_deg + jm.sign * math.degrees(q))
    deg = min(max(raw, jm.min_deg), jm.max_deg)
    return deg, deg != raw


def to_q(jm: JointMap, deg: float) -> float:
    return math.radians((deg - jm.zero_deg) * jm.sign)


def q_limits(jm: JointMap) -> tuple[float, float]:
    a, b = to_q(jm, jm.min_deg), to_q(jm, jm.max_deg)
    return min(a, b), max(a, b)
