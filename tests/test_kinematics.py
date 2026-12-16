"""Leg IK vs MuJoCo forward kinematics.  Run: python tests/test_kinematics.py"""
import math, os, sys
import numpy as np
import mujoco
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from controller.kinematics import FootTarget, leg_ik, default_ankle

XML = os.path.join(ROOT, "models", "alpha1s_v5.xml")
LEGS = {+1: ["lefttleg5_joint", "lefttleg4_joint", "lefttleg3_joint", "lefttleg2_joint", "lefttleg1_joint"],
        -1: ["rightleg5_joint", "rightleg4_joint", "rightleg3_joint", "rightleg2_joint", "rightleg1_joint"]}
SOLE = {+1: "collision_leftleg1link", -1: "collision_rightleg1link"}


def flu(v):
    return np.array([-v[1], v[0], v[2]])


def fk(m, d, side, q):
    """Ankle point (on the ankle-roll axis, under the ankle-pitch axis) and foot roll/pitch, torso FLU."""
    d.qpos[:] = 0
    d.qpos[3:7] = [0, 1, 0, 0]          # torso upright (model convention)
    for name, v in zip(LEGS[side], q):
        d.qpos[m.jnt_qposadr[m.joint(name).id]] = v
    mujoco.mj_forward(m, d)
    tb = m.body("body").id
    j = m.joint(LEGS[side][4]).id
    axis = flu(d.xaxis[j])
    axis = axis if axis[0] > 0 else -axis
    p = flu(d.xanchor[j] - d.xpos[tb]) + 0.02096 * axis
    n = flu(d.geom_xmat[m.geom(SOLE[side]).id].reshape(3, 3) @ np.array([0.0, 1.0, 0.0]))  # sole normal
    pitch = math.atan2(n[0], n[2])       # normal tipped forward  => toes down
    roll = math.atan2(-n[1], n[2])
    return p, roll, pitch


def test_ik_matches_fk():
    m = mujoco.MjModel.from_xml_path(XML)
    d = mujoco.MjData(m)
    rng = np.random.default_rng(0)
    worst = worst_ang = 0.0
    for side in (+1, -1):
        x0, y0, z0 = default_ankle(side)
        p, r, pt = fk(m, d, side, [0, 0, 0, 0, 0])
        assert np.allclose(p, [x0, y0, z0], atol=2e-4), (side, p, (x0, y0, z0))
        assert abs(r) < 1e-4 and abs(pt) < 1e-4
        for _ in range(400):
            t = FootTarget(x0 + rng.uniform(-0.035, 0.035), y0 + side * rng.uniform(-0.01, 0.03),
                           z0 + rng.uniform(0.006, 0.04), rng.uniform(-0.15, 0.15), rng.uniform(-0.15, 0.15))
            q, ok = leg_ik(t, side)
            if not ok:
                continue
            p, r, pt = fk(m, d, side, q)
            err = float(np.linalg.norm(p - [t.x, t.y, t.z]))
            ang = max(abs(r - t.roll), abs(pt - t.pitch))
            worst, worst_ang = max(worst, err), max(worst_ang, ang)
    print("IK vs FK: worst position error %.3f mm, worst foot angle error %.3f deg"
          % (worst * 1000, math.degrees(worst_ang)))
    assert worst < 1e-3 and worst_ang < math.radians(1.0)


if __name__ == "__main__":
    test_ik_matches_fk()
