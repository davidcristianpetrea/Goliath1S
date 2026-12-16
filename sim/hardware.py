"""Hardware-faithful MuJoCo simulation of the Goliath1S (Alpha 1S + ESP32 + MPU-6050).

What is modelled, and why (see docs/SIMULATION.md for the evidence behind each number):
  * Gear play: a second, unactuated hinge in series with every servo joint, free inside
    +-play/2 (zero stiffness, ~zero damping).  This is real backlash: no torque and no
    damping inside the gap (the V5 sim kept damping inside its "freeplay").
  * UBT-12HC servo: integer-degree targets, each command arrives at its own bus slot
    (16 x ~1.53 ms sequential half-duplex bus), plus an internal latency; the servo then
    ramps linearly to the target over the commanded move time (40 ms), limited to its
    no-load speed (0.2 s / 60 deg), and holds it with a stiff internal P loop and a
    torque limit.  Per-joint calibration (horn) errors are added.
  * IMU: MuJoCo accelerometer + gyro at the head-mounted MPU site, mounting misalignment,
    gyro bias/noise, 44 Hz DLPF, sampled at 100 Hz and fused by the *same* complementary
    filter as the firmware (controller/imu_filter.py).  Linear acceleration leaks into
    the attitude estimate exactly like on the robot.
  * Body: link-mass, torso-COM, payload, friction and floor-slope randomisation.
"""
from __future__ import annotations

import math
import os
from dataclasses import dataclass, field

import mujoco
import numpy as np

from controller import servo_map
from controller.imu_filter import ImuFilter

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BASE_XML = os.path.join(ROOT, "models", "alpha1s_v5.xml")

JOINTS = ["rightleg5_joint", "rightleg4_joint", "rightleg3_joint", "rightleg2_joint", "rightleg1_joint",
          "lefttleg5_joint", "lefttleg4_joint", "lefttleg3_joint", "lefttleg2_joint", "lefttleg1_joint",
          "righthand3_joint", "righthand2_joint", "righthand1_joint",
          "lefthand3_joint", "lefthand2_joint", "lefthand1_joint"]
# Firmware TX order (indices into JOINTS): legs paired R/L, then arms.
TX_ORDER = [0, 5, 1, 6, 2, 7, 3, 8, 4, 9, 10, 13, 11, 14, 12, 15]
SLOT_S = 0.00153          # measured: 24.5 ms for 16 servos on hardware
PHYS_DT = 0.002


@dataclass
class HwConfig:
    """One sampled hardware instance.  `nominal()` = best guess, `randomize()` = spread."""
    play_leg: float = math.radians(1.5)     # full backlash width per leg joint
    play_arm: float = math.radians(2.0)
    kp_leg: float = 25.0                    # N.m/rad internal servo stiffness
    kp_arm: float = 15.0
    kv: float = 0.12                        # servo output damping N.m.s/rad
    torque: float = 1.0                     # N.m (8-12 kg.cm at 6.5-8.5 V)
    speed: float = math.radians(300.0)      # no-load speed (0.2 s / 60 deg)
    move_time: float = 0.040                # commanded move duration (firmware: 40 ms)
    servo_latency: float = 0.006            # s, inside the servo after its packet
    compute_latency: float = 0.002          # s, IMU read + controller before first packet
    calib_err: np.ndarray = field(default_factory=lambda: np.zeros(16))   # rad
    mass_scale: np.ndarray = field(default_factory=lambda: np.ones(17))
    torso_com: np.ndarray = field(default_factory=lambda: np.zeros(3))   # m (FLU)
    payload: float = 0.0
    friction: float = 0.9
    slope: tuple = (0.0, 0.0)               # rad (about x, about y)
    imu_mount: tuple = (0.0, 0.0)           # rad (roll, pitch) misalignment after tare error
    gyro_bias: np.ndarray = field(default_factory=lambda: np.zeros(3))
    gyro_noise: float = 0.004               # rad/s rms per sample
    acc_noise: float = 0.05                 # m/s^2 rms per sample
    vib_acc: float = 0.3                    # m/s^2 rms servo vibration on the accelerometer

    @staticmethod
    def randomize(rng: np.random.Generator, level: float = 1.0) -> "HwConfig":
        u = lambda a, b: a + (b - a) * rng.random()
        c = HwConfig()
        L = level
        c.play_leg = math.radians(u(0.5, 0.5 + 3.0 * L))
        c.play_arm = math.radians(u(0.5, 0.5 + 3.5 * L))
        c.kp_leg = u(25 - 10 * L, 25 + 15 * L)
        c.kp_arm = u(15 - 6 * L, 15 + 10 * L)
        c.kv = u(0.04, 0.12 + 0.15 * L)
        c.torque = u(1.0 - 0.3 * L, 1.0 + 0.15 * L)
        c.speed = math.radians(u(300 - 90 * L, 300 + 40 * L))
        c.servo_latency = u(0.002, 0.006 + 0.014 * L)
        c.compute_latency = u(0.001, 0.002 + 0.004 * L)
        c.calib_err = rng.normal(0.0, math.radians(1.2 * L), 16)
        c.mass_scale = np.clip(rng.normal(1.0, 0.08 * L, 17), 0.75, 1.3)
        c.torso_com = np.array([u(-0.010, 0.010), u(-0.006, 0.006), u(-0.01, 0.01)]) * L
        c.payload = u(-0.05, 0.15) * L
        c.friction = u(0.5, 1.2) if L > 0 else 0.9
        c.slope = (math.radians(u(-2.5, 2.5) * L), math.radians(u(-2.5, 2.5) * L))
        c.imu_mount = (math.radians(u(-1.5, 1.5) * L), math.radians(u(-1.5, 1.5) * L))
        c.gyro_bias = rng.normal(0.0, 0.01 * L, 3)
        c.gyro_noise = u(0.002, 0.006 + 0.006 * L)
        c.acc_noise = u(0.02, 0.05 + 0.1 * L)
        c.vib_acc = u(0.1, 0.3 + 0.7 * L)
        return c


def build_model(cfg: HwConfig) -> mujoco.MjModel:
    """Base XML + series play joints + servo actuators + randomised physics."""
    spec = mujoco.MjSpec.from_file(BASE_XML)
    for i, name in enumerate(JOINTS):
        j = spec.joint(name)
        body = j.parent
        play = (cfg.play_leg if i < 10 else cfg.play_arm)
        pj = body.add_joint()
        pj.name = name + "_play"
        pj.type = mujoco.mjtJoint.mjJNT_HINGE
        pj.axis = j.axis
        pj.pos = j.pos
        pj.range = [-0.5 * play, 0.5 * play]
        pj.limited = mujoco.mjtLimited.mjLIMITED_TRUE
        pj.damping = [0.0005, 0.0, 0.0]
        pj.armature = 0.0005
        pj.frictionloss = 0.0
        pj.stiffness = [0.0, 0.0, 0.0]
    # Replace the V5 soft actuators with the stiff UBT-12HC model (position target is
    # fed by our servo ramp; kv acts as output damping).
    for a in list(spec.actuators):
        spec.delete(a)
    for i, name in enumerate(JOINTS):
        a = spec.add_actuator()
        a.name = "srv_" + name
        a.target = name
        a.trntype = mujoco.mjtTrn.mjTRN_JOINT
        kp = cfg.kp_leg if i < 10 else cfg.kp_arm
        a.set_to_position(kp=kp, kv=cfg.kv)
        a.forcelimited = mujoco.mjtLimited.mjLIMITED_TRUE
        a.forcerange = [-cfg.torque, cfg.torque]
        a.ctrllimited = mujoco.mjtLimited.mjLIMITED_FALSE
    for i, name in enumerate(JOINTS):
        j = spec.joint(name)
        j.damping = [0.02, 0.0, 0.0]
        j.frictionloss = 0.01
    m = spec.compile()
    # physics randomisation
    for b in range(1, min(m.nbody, 18)):
        m.body_mass[b] *= cfg.mass_scale[b - 1]
        m.body_inertia[b] *= cfg.mass_scale[b - 1]
    tb = m.body("body").id
    m.body_mass[tb] += cfg.payload
    # torso COM offset given in FLU; torso frame: FLU x = -Y_world.. body frame is rotated,
    # so convert through the body's own orientation at the upright pose (flip y,z).
    m.body_ipos[tb] += np.array([cfg.torso_com[1], cfg.torso_com[0], -cfg.torso_com[2]]) * np.array([1, 1, 1])
    m.geom_friction[:, 0] = cfg.friction
    gx, gy = cfg.slope
    g = 9.81
    # Slope as a tilted gravity vector: rotation about FLU x and FLU y
    # (FLU x = -Y_world, FLU y = +X_world).
    rx = np.array([[1, 0, 0], [0, math.cos(gx), -math.sin(gx)], [0, math.sin(gx), math.cos(gx)]])
    ry = np.array([[math.cos(gy), 0, math.sin(gy)], [0, 1, 0], [-math.sin(gy), 0, math.cos(gy)]])
    gv_flu = ry @ rx @ np.array([0.0, 0.0, -g])
    m.opt.gravity[:] = [gv_flu[1], -gv_flu[0], gv_flu[2]]
    return m


class Servo:
    """UBT-12HC behaviour between packets: delayed integer target, linear timed ramp, speed limit."""

    def __init__(self, q0, cfg: HwConfig, idx: int):
        self.cfg = cfg
        self.idx = idx
        self.setpoint = q0
        self.ramp_from = q0
        self.ramp_to = q0
        self.ramp_t = 1.0
        self.ramp_T = cfg.move_time
        self.pending = []   # (arrival_time, target)

    def update(self, t, dt):
        while self.pending and self.pending[0][0] <= t:
            _, tgt = self.pending.pop(0)
            self.ramp_from = self.setpoint
            self.ramp_to = tgt
            self.ramp_t = 0.0
        if self.ramp_t < 1.0:
            self.ramp_t = min(1.0, self.ramp_t + dt / max(self.ramp_T, 1e-6))
        want = self.ramp_from + (self.ramp_to - self.ramp_from) * self.ramp_t
        step = self.cfg.speed * dt
        self.setpoint += max(-step, min(step, want - self.setpoint))
        return self.setpoint


class HardwareSim:
    def __init__(self, cfg: HwConfig | None = None, seed: int = 0, ctrl_dt: float = 0.05):
        self.cfg = cfg or HwConfig()
        self.rng = np.random.default_rng(seed)
        self.m = build_model(self.cfg)
        self.d = mujoco.MjData(self.m)
        self.ctrl_dt = ctrl_dt
        self.jid = [self.m.joint(n).id for n in JOINTS]
        self.qadr = [self.m.jnt_qposadr[j] for j in self.jid]
        self.vadr = [self.m.jnt_dofadr[j] for j in self.jid]
        self.pid = [self.m.joint(n + "_play").id for n in JOINTS]
        self.pqadr = [self.m.jnt_qposadr[j] for j in self.pid]
        self.aid = [self.m.actuator("srv_" + n).id for n in JOINTS]
        self.torso = self.m.body("body").id
        self.imu_filter = ImuFilter()
        self.t = 0.0
        self.push = np.zeros(3)
        self.push_until = -1.0
        self.servos = None
        self.dlpf_acc = np.zeros(3)
        self.dlpf_gyr = np.zeros(3)
        self.jmap = servo_map.load()
        self.clamp_ticks = 0          # control ticks in which any joint hit its servo limit
        self.clamp_joints = 0         # total joint-clamp events
        # Gravity seen by a level robot on this slope (FLU): the firmware tares on level
        # ground, so a slope must show up as tilt instead of being tared away.
        gw = self.m.opt.gravity
        f = -np.array([-gw[1], gw[0], gw[2]])            # world -> FLU specific force
        self.slope_rp = (math.atan2(f[1], f[2]), math.atan2(-f[0], math.hypot(f[1], f[2])))

    # ---- setup -------------------------------------------------------------------
    def reset(self, q_init):
        m, d = self.m, self.d
        mujoco.mj_resetData(m, d)
        d.qpos[3:7] = [0, 1, 0, 0]
        for i in range(16):
            d.qpos[self.qadr[i]] = q_init[i] + self.cfg.calib_err[i]
        # drop onto the floor: place lowest geom at z = 0
        d.qpos[2] = 0.4
        mujoco.mj_forward(m, d)
        zmin = min(d.geom_xpos[g][2] - self._geom_halfz(g) for g in range(m.ngeom) if m.geom_bodyid[g] != 0)
        d.qpos[2] -= zmin - 0.0005
        mujoco.mj_forward(m, d)
        self.servos = [Servo(q_init[i] + self.cfg.calib_err[i], self.cfg, i) for i in range(16)]
        for i in range(16):
            d.ctrl[self.aid[i]] = self.servos[i].setpoint
        self.t = 0.0
        acc, gyr = self._raw_imu()
        self.dlpf_acc, self.dlpf_gyr = acc.copy(), gyr.copy()
        self.imu_filter.reset(acc, gyr)
        # settle 0.6 s holding the initial pose
        for _ in range(int(1.2 / PHYS_DT)):
            self._physics_step()
        # Like the firmware tare: re-seed attitude from 0.3 s of averaged accelerometer, then zero it.
        acc_sum = np.zeros(3)
        n = int(0.3 / PHYS_DT)
        for _ in range(n):
            self._physics_step()
            acc_sum += self._raw_imu()[0]
        acc, gyr = self._raw_imu()
        self.imu_filter.reset(acc_sum / n, gyr)
        self.imu_filter.tare_from_current()
        # Tare as if taken on level ground: put the slope back, and leave the IMU mount
        # misalignment in as a tare error (cfg.imu_mount).
        self.imu_filter.tare_r -= self.slope_rp[0] - self.cfg.imu_mount[0]
        self.imu_filter.tare_p -= self.slope_rp[1] - self.cfg.imu_mount[1]

    def _geom_halfz(self, g):
        m, d = self.m, self.d
        if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX:
            R = d.geom_xmat[g].reshape(3, 3)
            return float(np.abs(R[2, :]) @ m.geom_size[g])
        return m.geom_rbound[g]

    # ---- sensors -------------------------------------------------------------------
    def _raw_imu(self):
        acc = self.d.sensor("imu_accel").data.copy()
        gyr = self.d.sensor("imu_gyro").data.copy()
        r, p = self.cfg.imu_mount
        Rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
        Ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
        M = Ry @ Rx
        return M @ acc, M @ gyr

    def true_tilt(self):
        """True torso roll/pitch (FLU) for scoring."""
        R = self.d.xmat[self.torso].reshape(3, 3)
        up = R.T @ np.array([0, 0, 1.0])          # world up in torso body coords
        # body coords -> FLU: body frame is rotated 180 deg about x relative to "upright"
        # quaternion [0,1,0,0]; FLU x = -Y_world. Use the IMU site frame instead (exact FLU).
        sid = self.m.site("imu_site").id
        Rs = self.d.site_xmat[sid].reshape(3, 3)
        up = Rs.T @ np.array([0, 0, 1.0])
        roll = math.atan2(up[1], up[2])
        pitch = math.atan2(-up[0], math.hypot(up[1], up[2]))
        return roll, pitch

    def com(self):
        return self.d.subtree_com[self.torso].copy()

    # ---- stepping ----------------------------------------------------------------
    def apply_push(self, force_flu, duration):
        """Force on the torso in FLU (N) for `duration` seconds."""
        f = np.asarray(force_flu, float)
        self.push = np.array([f[1], -f[0], f[2]])  # FLU -> world (x_w = y_flu, y_w = -x_flu)
        self.push_until = self.t + duration

    def _physics_step(self):
        m, d, cfg = self.m, self.d, self.cfg
        for i, s in enumerate(self.servos):
            d.ctrl[self.aid[i]] = s.update(self.t, PHYS_DT)
        d.xfrc_applied[self.torso, :3] = self.push if self.t < self.push_until else 0.0
        mujoco.mj_step(m, d)
        self.t += PHYS_DT
        # IMU at 100 Hz with first-order 44 Hz DLPF
        acc, gyr = self._raw_imu()
        acc = acc + self.rng.normal(0, cfg.vib_acc, 3)
        a = 1.0 - math.exp(-2 * math.pi * 44.0 * PHYS_DT)
        self.dlpf_acc += a * (acc - self.dlpf_acc)
        self.dlpf_gyr += a * (gyr - self.dlpf_gyr)
        k = int(round(self.t / PHYS_DT))
        if k % 5 == 0:
            self.imu_filter.update(self.dlpf_acc + self.rng.normal(0, cfg.acc_noise, 3),
                                   self.dlpf_gyr + cfg.gyro_bias + self.rng.normal(0, cfg.gyro_noise, 3),
                                   0.01)

    def send(self, q_cmd):
        """Send 16 joint targets (radians, sim joint space) like the firmware does."""
        t0 = self.t + self.cfg.compute_latency
        clamped = 0
        for slot, i in enumerate(TX_ORDER):
            # exactly the firmware mapping: integer degrees, clamped to the servo limits
            deg, c = servo_map.to_servo(self.jmap[i], q_cmd[i])
            clamped += c
            q_eff = servo_map.to_q(self.jmap[i], deg)
            arrive = t0 + (slot + 1) * SLOT_S + self.cfg.servo_latency
            # calibration error: the servo's idea of "deg" is offset from the true joint
            self.servos[i].pending.append((arrive, q_eff + self.cfg.calib_err[i]))
        self.clamp_joints += clamped
        self.clamp_ticks += clamped > 0

    def advance(self, seconds):
        n = int(round(seconds / PHYS_DT))
        for _ in range(n):
            self._physics_step()

    def imu(self):
        return self.imu_filter.output()

    def fallen(self):
        r, p = self.true_tilt()
        return abs(r) > math.radians(50) or abs(p) > math.radians(50) or self.d.xpos[self.torso][2] < 0.12
