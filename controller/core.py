"""Goliath1S controller core (reference implementation).

One `Controller.step()` call per control tick (20 Hz).  Inputs: filtered IMU attitude
and rates in the FLU frame, a velocity command and mode requests.  Output: 16 joint
targets in sim joint space (radians).  Servo mapping/calibration happens outside.

Structure (each piece is a few dozen lines, on purpose):
  * stance()      - standing posture as foot targets + leg IK
  * Balance       - ankle / hip / arm strategies with smooth deadbands, leaky trim,
                    capture-point step trigger
  * Gait          - state-based omnidirectional walking pattern (no foot slip in
                    double support), command slew limiting, ramp in / ramp out,
                    stability pause
  * Controller    - mode state machine IDLE -> RAMP -> STAND <-> WALK, fall -> LIMP

The firmware port (firmware/goliath1s_esp32/src/core/*.h) mirrors this file function
by function; tools/export_firmware.py writes golden vectors so the ESP32 can prove
on-target that it computes the same numbers (serial command `T`).
"""
from __future__ import annotations

import math

from .kinematics import (ANKLE0_Y, ANKLE0_Z, FOOT_HALF_WID, HIP_PITCH_X, SOLE_Y_OUT,
                         THIGH_X, FootTarget, leg_ik)
from .params import Params

NJ = 16
# joint order (action index): R leg 0-4, L leg 5-9, R arm 10-12, L arm 13-15
R_LEG, L_LEG, R_ARM, L_ARM = 0, 5, 10, 13

MODE_IDLE, MODE_RAMP, MODE_STAND, MODE_WALK, MODE_LIMP = 0, 1, 2, 3, 4
MODE_NAMES = ["IDLE", "RAMP", "STAND", "WALK", "LIMP"]

HIP_PIVOT_Z = -0.10741   # torso pitch pivot (hip-pitch axis height)
G = 9.81


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def sdz(x, r):
    """Smooth deadband (Allgeuer & Behnke 2018): quadratic inside 2r, then x - r*sign."""
    if r <= 0.0:
        return x
    ax = abs(x)
    sg = 1.0 if x >= 0.0 else -1.0
    if ax < 2.0 * r:
        return sg * ax * ax / (4.0 * r)
    return x - r * sg


def slew(cur, tgt, step):
    d = tgt - cur
    if d > step:
        return cur + step
    if d < -step:
        return cur - step
    return tgt


def smooth01(u):
    u = clamp(u, 0.0, 1.0)
    return 0.5 - 0.5 * math.cos(math.pi * u)


class Imu:
    """Filtered IMU sample handed to the controller (FLU, radians, rad/s)."""
    __slots__ = ("roll", "pitch", "gx", "gy", "gz")

    def __init__(self, roll=0.0, pitch=0.0, gx=0.0, gy=0.0, gz=0.0):
        self.roll, self.pitch, self.gx, self.gy, self.gz = roll, pitch, gx, gy, gz


def body_to_feet(p: Params, lx, ly, lz, rx, ry, rz, torso_pitch, foot_pitch_l, foot_pitch_r,
                 foot_roll_l, foot_roll_r, q):
    """Apply torso pitch (rotation about the hip pivot) and solve both legs into q[0:10]."""
    c, s = math.cos(-torso_pitch), math.sin(-torso_pitch)
    ok = True
    for side, (x, y, z, fp, fr, base) in ((+1, (lx, ly, lz, foot_pitch_l, foot_roll_l, L_LEG)),
                                         (-1, (rx, ry, rz, foot_pitch_r, foot_roll_r, R_LEG))):
        dx, dz = x - HIP_PITCH_X, z - HIP_PIVOT_Z
        # rotation about +y by angle a: x' = x c + z s ; z' = -x s + z c
        xr = HIP_PITCH_X + dx * c + dz * s
        zr = HIP_PIVOT_Z - dx * s + dz * c
        leg, reach = leg_ik(FootTarget(xr, y, zr, fr, fp - torso_pitch), side)
        ok = ok and reach
        for i in range(5):
            q[base + i] = leg[i]
    return ok


class Balance:
    """Standing balance: ankle strategy + leaky trim, hip strategy, arm reaction, give."""

    def __init__(self, p: Params):
        self.p = p
        self.reset()

    def reset(self):
        self.i_pitch = 0.0
        self.i_roll = 0.0
        self.ankle_pitch = 0.0
        self.ankle_roll = 0.0
        self.hip_roll = 0.0
        self.torso = 0.0
        self.arm_pitch = 0.0
        self.arm_roll = 0.0
        self.absorb = 0.0

    def update(self, imu: Imu):
        p = self.p
        ep = sdz(imu.pitch, p.bal_dz_ang)
        er = sdz(imu.roll, p.bal_dz_ang)
        wy = sdz(imu.gy, p.bal_dz_rate)
        wx = sdz(imu.gx, p.bal_dz_rate)
        leak = 0.5 ** (p.dt / max(p.bal_i_halflife, 1e-3))
        self.i_pitch = clamp(self.i_pitch * leak + p.bal_ki * ep * p.dt, -p.bal_i_max, p.bal_i_max)
        self.i_roll = clamp(self.i_roll * leak + p.bal_ki * er * p.dt, -p.bal_i_max, p.bal_i_max)
        # + pitch (falling forward) -> toes down (+ foot pitch) pushes the body back.
        self.ankle_pitch = clamp(p.bal_kp_pitch * ep + p.bal_kd_pitch * wy + self.i_pitch,
                                 -p.bal_ankle_max, p.bal_ankle_max)
        # + roll (right side down) -> press the right edge down: foot roll about +x is -.
        self.ankle_roll = clamp(-(p.bal_kp_roll * er + p.bal_kd_roll * wx + self.i_roll),
                                -p.bal_ankle_max, p.bal_ankle_max)
        self.hip_roll = clamp(-p.bal_hip_roll_kd * wx, -p.bal_ankle_max, p.bal_ankle_max)
        self.torso = clamp(p.bal_hip_k * sdz(imu.pitch, p.bal_hip_dz), -p.bal_hip_max, p.bal_hip_max)
        self.arm_pitch = clamp(p.bal_arm_k * sdz(imu.pitch, p.bal_arm_dz), -p.bal_arm_max, p.bal_arm_max)
        self.arm_roll = clamp(p.bal_arm_roll_k * sdz(imu.roll, p.bal_arm_dz), -p.bal_arm_max, p.bal_arm_max)
        rate = math.hypot(wx, wy)
        self.absorb = clamp(p.bal_absorb_k * rate, 0.0, p.bal_absorb_max)

    def capture_point(self, imu: Imu):
        """Predicted capture-point offset (x fwd, y left) of the COM, metres."""
        p = self.p
        h = p.com_height
        w0 = math.sqrt(G / h)
        th_p = imu.pitch + imu.gy * p.rec_lat
        th_r = imu.roll + imu.gx * p.rec_lat
        cpx = h * (math.sin(th_p) + imu.gy / w0)
        cpy = -h * (math.sin(th_r) + imu.gx / w0)
        return cpx, cpy


class Gait:
    """State-based walking pattern. Feet are tracked in the torso frame (before torso pitch)."""

    def __init__(self, p: Params):
        self.p = p
        self.reset()

    def neutral(self, side):
        p = self.p
        return (HIP_PITCH_X + THIGH_X + p.stand_x, side * (ANKLE0_Y + p.stand_width))

    def reset(self):
        self.phase = 0.0          # 0..1 over a full cycle; [0,.5) left swings, [.5,1) right swings
        self.amp = 0.0            # sway/lift ramp 0..1
        self.vx = self.vy = self.wz = 0.0
        self.active = False       # True while stepping
        self.stop_req = False
        self.hold = 0.0
        self.step_sx = [0.0, 0.0]  # per-foot stride of current step [left, right]
        self.step_sy = 0.0
        nx, nyl = self.neutral(+1)
        _, nyr = self.neutral(-1)
        self.foot = [[nx, nyl, 0.0], [nx, nyr, 0.0]]   # [left, right] x, y, lift
        self.lift_off = [[nx, nyl], [nx, nyr]]
        self.steps_done = 0
        self.recovering = False
        self.force_n = 0           # recovery: number of forced steps left
        self.force_sx = 0.0
        self.force_sy = 0.0

    def start(self, phase=0.0, amp=0.0):
        if not self.active:
            self.active = True
            self.phase = phase
            self.amp = amp
            self.stop_req = False
            self.hold = 0.0
            self.steps_done = 0
            self._latch()

    def _latch(self):
        """Latch the stride for the step that is starting."""
        p = self.p
        if self.force_n > 0:
            self.force_n -= 1
            self.step_sx = [self.force_sx, self.force_sx]
            self.step_sy = self.force_sy
            return
        ts = 0.5 * self.period()
        dsx = self.wz * p.turn_radius * ts
        self.step_sx = [self.vx * ts - dsx, self.vx * ts + dsx]
        self.step_sy = self.vy * ts

    def update(self, cmd_vx, cmd_vy, cmd_wz, walking, tilt):
        """Advance one tick. Returns True while the gait is active."""
        p = self.p
        dt = p.dt
        tgt = (clamp(cmd_vx, -p.max_vx, p.max_vx), clamp(cmd_vy, -p.max_vy, p.max_vy),
               clamp(cmd_wz, -p.max_wz, p.max_wz)) if walking else (0.0, 0.0, 0.0)
        self.vx = slew(self.vx, tgt[0], p.acc_vx * dt)
        self.vy = slew(self.vy, tgt[1], p.acc_vy * dt)
        self.wz = slew(self.wz, tgt[2], p.acc_wz * dt)
        amp_rate = dt / max(p.gait_start_cycles * p.gait_period, dt)
        moving = (abs(self.vx) > 1e-4 or abs(self.vy) > 1e-4 or abs(self.wz) > 1e-4
                  or self.force_n > 0)
        self.amp = clamp(self.amp + (amp_rate if (walking or moving) else -amp_rate), 0.0, 1.0)
        if not self.active:
            return False

        ts = 0.5 * self.period()
        dsp = self.dsp()
        half = 0 if self.phase < 0.5 else 1          # 0: left swings, 1: right swings
        s = (self.phase - 0.5 * half) * 2.0          # 0..1 within the step
        in_dsp = s < 0.5 * dsp or s > 1.0 - 0.5 * dsp

        # Stability pause: hold double support while the torso is far from upright.
        if in_dsp and tilt > p.walk_stop_tilt and self.hold < p.walk_stop_time:
            self.hold += dt
            return True
        if not in_dsp:
            self.hold = 0.0

        swing = 0 if half == 0 else 1                 # index into self.foot ([left, right])
        stance = 1 - swing
        sxv = [self.step_sx[0] / ts, self.step_sx[1] / ts]
        syv = self.step_sy / ts
        # Stance foot (and the swing foot while still on the ground) move with the body.
        for f in (0, 1):
            if f == stance or in_dsp:
                self.foot[f][0] -= sxv[f] * dt
                self.foot[f][1] -= syv * dt
        # Swing foot: smooth transfer to the landing target during single support.
        u0, u1 = 0.5 * dsp, 1.0 - 0.5 * dsp
        s_next = s + dt / ts
        if not in_dsp:
            side = +1 if swing == 0 else -1
            nx, ny = self.neutral(side)
            land_x = nx + 0.5 * self.step_sx[swing] * (1.0 + dsp)
            land_y = ny + 0.5 * self.step_sy * (1.0 + dsp)
            u = clamp((s_next - u0) / max(u1 - u0, 1e-6), 0.0, 1.0)
            k = smooth01(u)
            self.foot[swing][0] = self.lift_off[swing][0] + (land_x - self.lift_off[swing][0]) * k
            self.foot[swing][1] = self.lift_off[swing][1] + (land_y - self.lift_off[swing][1]) * k
            self.foot[swing][2] = self.lift() * self.amp * math.sin(math.pi * u)
        else:
            self.foot[swing][2] = 0.0
            self.foot[stance][2] = 0.0
        self._enforce_gap()

        # Advance the phase; handle lift-off and step boundaries.
        prev_s = s
        self.phase += dt / self.period()
        if self.phase >= 1.0:
            self.phase -= 1.0
        half_n = 0 if self.phase < 0.5 else 1
        s_n = (self.phase - 0.5 * half_n) * 2.0
        if half_n != half:                             # new step begins
            self.steps_done += 1
            self.foot[0][2] = self.foot[1][2] = 0.0
            if self.stop_req and self.amp <= 0.0 and self._near_neutral():
                self.active = False
                return False
            self._latch()
        elif prev_s < u0 <= s_n:                       # lift-off of the swing foot
            self.lift_off[swing] = [self.foot[swing][0], self.foot[swing][1]]
        if half_n != half and s_n >= u0:               # dsp shorter than one tick
            sw = 0 if half_n == 0 else 1
            self.lift_off[sw] = [self.foot[sw][0], self.foot[sw][1]]
        self.stop_req = not walking and not moving
        return True

    def _near_neutral(self):
        for f, side in ((0, +1), (1, -1)):
            nx, ny = self.neutral(side)
            if abs(self.foot[f][0] - nx) > 0.004 or abs(self.foot[f][1] - ny) > 0.004:
                return False
        return True

    def _enforce_gap(self):
        min_dy = 2.0 * (FOOT_HALF_WID - SOLE_Y_OUT) + self.p.min_foot_gap
        dy = self.foot[0][1] - self.foot[1][1]
        if dy < min_dy:
            fix = 0.5 * (min_dy - dy)
            self.foot[0][1] += fix
            self.foot[1][1] -= fix

    # Recovery steps use their own (faster) timing and lift.
    def period(self):
        return self.p.rec_period if self.recovering else self.p.gait_period

    def dsp(self):
        return clamp(self.p.rec_dsp if self.recovering else self.p.gait_dsp, 0.0, 0.8)

    def lift(self):
        return self.p.rec_lift if self.recovering else self.p.gait_lift

    def sway(self):
        """Lateral body offset (+ = body left). Left swings in [0,.5) -> body over right foot."""
        p = self.p
        k = p.rec_sway if self.recovering else 1.0
        return -p.gait_sway * k * self.amp * math.sin(2.0 * math.pi * (self.phase + p.gait_sway_phase))


class Controller:
    def __init__(self, p: Params | None = None):
        self.p = p or Params()
        self.bal = Balance(self.p)
        self.gait = Gait(self.p)
        self.mode = MODE_IDLE
        self.q = [0.0] * NJ
        self.q_from = [0.0] * NJ
        self.t_mode = 0.0
        self.cmd = [0.0, 0.0, 0.0]
        self.walk_req = False
        self.rec_steps_left = 0
        self.rec_cmd = [0.0, 0.0]
        self.fall_ticks = 0
        self.ik_ok = True

    # ---- requests -------------------------------------------------------------
    def request_stand(self, q_now):
        self.q_from = list(q_now)
        self.mode = MODE_RAMP
        self.rec_steps_left = 0
        self.fall_ticks = 0
        self.t_mode = 0.0
        self.bal.reset()
        self.gait.reset()
        self.walk_req = False
        self.cmd = [0.0, 0.0, 0.0]

    def request_walk(self, on: bool):
        self.walk_req = on

    def set_cmd(self, vx, vy, wz):
        self.cmd = [vx, vy, wz]

    def limp(self):
        self.mode = MODE_LIMP

    # ---- posture --------------------------------------------------------------
    def _arms(self, q, swing_l, swing_r, arm_pitch, arm_roll):
        p = self.p
        # + arm_roll (body rolling right-down) -> raise the left arm, lower the right
        q[R_ARM + 0] = p.arm_fwd + swing_r + arm_pitch
        q[R_ARM + 1] = p.arm_out + max(0.0, -arm_roll)
        q[R_ARM + 2] = p.arm_elbow
        q[L_ARM + 0] = p.arm_fwd + swing_l + arm_pitch
        q[L_ARM + 1] = p.arm_out + max(0.0, arm_roll)
        q[L_ARM + 2] = p.arm_elbow

    def stance_q(self, q, crouch, torso_pitch, fp=0.0, fr_l=0.0, fr_r=0.0, hip_roll=0.0):
        p = self.p
        z = ANKLE0_Z + crouch
        x = HIP_PITCH_X + THIGH_X + p.stand_x
        ok = body_to_feet(p, x, ANKLE0_Y + p.stand_width, z, x, -(ANKLE0_Y + p.stand_width), z,
                          torso_pitch, fp, fp, fr_l, fr_r, q)
        q[R_LEG] += hip_roll
        q[L_LEG] -= hip_roll
        return ok

    # ---- main tick ------------------------------------------------------------
    def step(self, imu: Imu):
        p = self.p
        dt = p.dt
        self.t_mode += dt
        q = self.q
        tilt = math.hypot(imu.roll, imu.pitch)

        if self.mode in (MODE_STAND, MODE_WALK):
            self.fall_ticks = self.fall_ticks + 1 if tilt > p.fall_tilt else 0
            if self.fall_ticks >= 3:
                self.mode = MODE_LIMP
                return q

        if self.mode == MODE_RAMP:
            tgt = [0.0] * NJ
            self.ik_ok = self.stance_q(tgt, p.stand_crouch, p.torso_pitch)
            self._arms(tgt, 0.0, 0.0, 0.0, 0.0)
            k = smooth01(self.t_mode / max(p.ramp_time, dt))
            for i in range(NJ):
                q[i] = self.q_from[i] + (tgt[i] - self.q_from[i]) * k
            if self.t_mode >= p.ramp_time:
                self.mode = MODE_STAND
                self.t_mode = 0.0
            return q

        if self.mode == MODE_STAND:
            self.bal.update(imu)
            cpx, cpy = self.bal.capture_point(imu)
            trig = p.rec_enable > 0.5 and (abs(cpx) > p.rec_cp_x or abs(cpy) > p.rec_cp_y)
            if self.walk_req or trig:
                self.mode = MODE_WALK
                self.t_mode = 0.0
                self.gait.reset()
                if trig and not self.walk_req:
                    g = self.gait
                    g.recovering = True
                    g.force_n = int(p.rec_steps)
                    g.force_sx = clamp(p.rec_gain * cpx, -p.rec_max_step, p.rec_max_step)
                    g.force_sy = clamp(p.rec_gain * cpy, -p.rec_max_step_y, p.rec_max_step_y)
                    self.rec_steps_left = int(p.rec_steps) + 1
                    # Lateral: swing the foot on the falling side first. Start right at lift-off.
                    first = 0.5 if cpy < 0.0 else 0.0
                    if abs(cpy) * p.rec_cp_x < abs(cpx) * p.rec_cp_y:
                        first = 0.0
                    g.start(phase=first + 0.25 * g.dsp(), amp=1.0)
                    g.lift_off = [[g.foot[0][0], g.foot[0][1]], [g.foot[1][0], g.foot[1][1]]]
                else:
                    self.gait.start()
            else:
                b = self.bal
                ok = self.stance_q(q, p.stand_crouch + b.absorb, p.torso_pitch + b.torso,
                                   b.ankle_pitch, b.ankle_roll, b.ankle_roll, b.hip_roll)
                self.ik_ok = ok
                self._arms(q, 0.0, 0.0, b.arm_pitch, b.arm_roll)
                return q

        if self.mode == MODE_WALK:
            recovering = self.rec_steps_left > 0
            if recovering:
                vx, vy, wz, want = 0.0, 0.0, 0.0, self.gait.force_n > 0
            else:
                vx, vy, wz, want = self.cmd[0], self.cmd[1], self.cmd[2], self.walk_req
            steps_before = self.gait.steps_done
            active = self.gait.update(vx, vy, wz, want, tilt)
            if recovering and self.gait.steps_done != steps_before:
                self.rec_steps_left -= 1
            if not active:
                self.mode = MODE_STAND
                self.t_mode = 0.0
                self.bal.reset()
                self.rec_steps_left = 0
                self.gait.recovering = False
                self.stance_q(q, p.stand_crouch, p.torso_pitch)
                self._arms(q, 0.0, 0.0, 0.0, 0.0)
                return q
            g = self.gait
            # Walking feedback: OP3-style gyro damping + deadbanded attitude P.
            wy = sdz(imu.gy, p.walk_dz_rate)
            wx = sdz(imu.gx, p.walk_dz_rate)
            fb_p = clamp(p.walk_kd_pitch * wy + p.walk_kp_pitch * sdz(imu.pitch, p.walk_dz_ang),
                         -p.walk_fb_max, p.walk_fb_max)
            fb_r = clamp(-(p.walk_kd_roll * wx + p.walk_kp_roll * sdz(imu.roll, p.walk_dz_ang)),
                         -p.walk_fb_max, p.walk_fb_max)
            fb_hr = clamp(-p.walk_kd_hip_roll * wx, -p.walk_fb_max, p.walk_fb_max)
            sway = g.sway()
            crouch = p.stand_crouch + (p.gait_crouch - p.stand_crouch) * g.amp
            torso = p.torso_pitch + (p.gait_torso_pitch - p.torso_pitch) * g.amp
            dx = 0.0 if g.recovering else (p.walk_x - p.stand_x) * g.amp
            zl = ANKLE0_Z + crouch + g.foot[0][2]
            zr = ANKLE0_Z + crouch + g.foot[1][2]
            ok = body_to_feet(p, g.foot[0][0] + dx, g.foot[0][1] - sway, zl,
                              g.foot[1][0] + dx, g.foot[1][1] - sway, zr,
                              torso, fb_p, fb_p, fb_r, fb_r, q)
            q[R_LEG] += fb_hr
            q[L_LEG] -= fb_hr
            self.ik_ok = ok
            swing = p.gait_arm_swing * (g.foot[0][0] - g.foot[1][0])
            self._arms(q, -swing, swing, 0.0, 0.0)
            return q

        return q  # IDLE / LIMP: caller does not send targets
