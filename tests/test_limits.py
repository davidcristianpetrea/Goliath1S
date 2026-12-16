"""The default posture and gait must fit inside the servo limits (with margin).

The firmware clamps every target to the servo range in config/robot_spec.json; a stance
that only works beyond it (e.g. a deep crouch needing 79 deg of knee) cannot work on the
robot.  Run: python tests/test_limits.py
"""
from __future__ import annotations

import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from controller import servo_map  # noqa: E402
from controller.core import MODE_WALK, Controller, Imu  # noqa: E402
from controller.params import Params  # noqa: E402

MARGIN = math.radians(4.0)   # room for calibration shifts of the zeros


def check(q, jm, what):
    bad = []
    for i in range(10):  # legs
        lo, hi = servo_map.q_limits(jm[i])
        if not (lo + MARGIN <= q[i] <= hi - MARGIN):
            bad.append(f"{what}: {jm[i].label} q={math.degrees(q[i]):+.1f} deg outside "
                       f"[{math.degrees(lo):+.1f}, {math.degrees(hi):+.1f}] - 4 deg margin")
    return bad


def main():
    p = Params()
    jm = servo_map.load()
    bad = []
    c = Controller(p)
    q = [0.0] * 16
    c.stance_q(q, p.stand_crouch, p.torso_pitch)
    bad += check(q, jm, "stance")
    # walk every direction for a few cycles with zero IMU feedback
    for cmd in [(p.max_vx, 0, 0), (-p.max_vx, 0, 0), (0, p.max_vy, 0), (0, -p.max_vy, 0), (0, 0, p.max_wz)]:
        c = Controller(Params(**vars(p)))
        c.request_stand(q)
        c.request_walk(True)
        c.set_cmd(*cmd)
        for _ in range(int(6.0 / p.dt)):
            qq = c.step(Imu())
            if c.mode == MODE_WALK:
                bad += check(qq, jm, f"walk {cmd}")
    for b in sorted(set(bad))[:20]:
        print("FAIL", b)
    print("limits:", "FAIL" if bad else "OK")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
