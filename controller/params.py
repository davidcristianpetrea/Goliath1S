"""Every tunable number of the Goliath1S controller, in one place.

This table is the single source of truth: tools/export_firmware.py turns it into
firmware/goliath1s_esp32/src/core/params_default.h, and the firmware exposes every
entry over serial (`p` prints them, `=name value` sets one, `W` saves to flash).

Units: metres, radians, seconds, rad/s.  Angles in comments are in degrees.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, fields

D = math.radians


@dataclass
class Params:
    # ---- control loop -------------------------------------------------------
    dt: float = 0.05                 # control period (20 Hz, bus-limited)

    # ---- stance (standing posture) -------------------------------------------
    stand_crouch: float = 0.012 # ankle raised vs straight leg (12 mm = 55 deg knee; knee limit ~66 deg => crouch+lift <= 15 mm)
    stand_width: float = 0.016 # extra outward offset per foot (feet are only ~5 mm apart otherwise)
    stand_x: float = 0.0064791 # feet x offset (+ = feet forward of hips)
    torso_pitch: float = D(1.375) # forward trunk lean (keeps ankle-pitch gears loaded one way)
    arm_out: float = D(8.0)          # shoulder abduction at rest
    arm_elbow: float = D(0.0)        # elbow at rest
    arm_fwd: float = D(0.0)          # shoulder pitch at rest

    # ---- standing balance ----------------------------------------------------
    # Corrections are foot-orientation offsets relative to the torso (ankle strategy),
    # torso pitch (hip strategy) and arm swing.  Gains are deliberately < 1 rad/rad:
    # with stiff position servos the ankle strategy is almost kinematic, and a loop gain
    # >= 1 through ~100 ms of delay + 3-4 deg of gear play is exactly the V5 limit cycle.
    bal_dz_ang: float = D(1.5)       # smooth deadband on tilt (>= gear play)
    bal_dz_rate: float = 0.20        # smooth deadband on gyro (rad/s)
    bal_kp_pitch: float = 0.1 # ankle pitch: rad per rad of tilt
    bal_kd_pitch: float = 0.053028 # ankle pitch: rad per rad/s
    bal_kp_roll: float = 0.6 # ankle roll
    bal_kd_roll: float = 0.0106
    bal_hip_roll_kd: float = 0.013447 # hip roll damping (rad per rad/s)
    bal_ki: float = 0.15             # slow trim integrator (rad/s per rad)
    bal_i_halflife: float = 4.0      # leaky integrator half-life (s)
    bal_i_max: float = D(4.0)
    bal_ankle_max: float = D(8.0)    # clip on ankle corrections
    bal_hip_dz: float = D(4.0)       # hip strategy only beyond this tilt
    bal_hip_k: float = 0.17076 # torso pitch per rad beyond the hip deadband
    bal_hip_max: float = D(12.0)
    bal_arm_dz: float = D(3.0)       # arm reaction beyond this tilt
    bal_arm_k: float = 0.40958 # shoulder pitch per rad beyond arm deadband (pitch)
    bal_arm_roll_k: float = -1.9992 # shoulder roll per rad beyond arm deadband (roll)
    bal_arm_max: float = D(35.0)
    bal_absorb_k: float = 0.013434 # crouch (m) per rad/s of tilt rate, visible "give"
    bal_absorb_max: float = 0.0016869 # ---- step recovery (capture point) ---------------------------------------
    rec_enable: float = 0.0 # > 0.5 = on. Off: two server tuning runs both turned stepping off (see docs/tuning.md)
    com_height: float = 0.23         # COM height above the soles (m)
    rec_lat: float = 0.083639 # IMU-based latency compensation (s)
    rec_cp_x: float = 0.036685 # trigger when |capture point x| exceeds (m)
    rec_cp_y: float = 0.052462 # trigger when |capture point y| exceeds (m)
    rec_steps: float = 3 # recovery steps before returning to stand
    rec_gain: float = 0.63784 # step length per m of capture-point offset
    rec_max_step: float = 0.055178 # m, sagittal recovery step limit
    rec_max_step_y: float = 0.035109 # m, lateral recovery step limit
    rec_sway: float = 0 # lateral sway scale during recovery steps
    rec_period: float = 0.72529 # full cycle time of recovery steps (s) - faster than walking
    rec_dsp: float = 0.4 # double-support fraction of recovery steps
    rec_lift: float = 0.004 # recovery step foot lift (m)

    # ---- gait (omnidirectional, no hip yaw) -----------------------------------
    gait_period: float = 0.69376 # full cycle = two steps (s)
    gait_dsp: float = 0.45 # double-support fraction of each step
    gait_lift: float = 0.0050349 # swing foot lift (m)
    gait_sway: float = 0.0098265 # lateral body sway amplitude (m)
    gait_sway_phase: float = 0.10731 # sway lead (fraction of cycle)
    gait_crouch: float = 0.008 # ankle raise while walking (m)
    gait_torso_pitch: float = D(-1.765)
    walk_x: float = -0.0084789 # feet x offset while walking (blended in with the gait amplitude; stand_x when standing)
    gait_arm_swing: float = 4.5913 # shoulder pitch (rad) per m of foot x difference
    gait_start_cycles: float = 1.0   # sway/lift ramp-in time (cycles)
    max_vx: float = 0.06             # m/s
    max_vy: float = 0.03
    max_wz: float = 0.40             # rad/s (differential stride, feet slip to turn)
    acc_vx: float = 0.10             # command slew limits (per second)
    acc_vy: float = 0.06
    acc_wz: float = 0.60
    turn_radius: float = 0.01 # lever used to convert wz into differential stride
    min_foot_gap: float = 0.006      # inner sole edges never closer than this (m)

    # ---- walking feedback (OP3-style gyro damping + deadbanded P) ------------
    walk_kd_pitch: float = 0.059386
    walk_kd_roll: float = 0.00045614
    walk_kd_hip_roll: float = 0.029562
    walk_kp_pitch: float = 0
    walk_kp_roll: float = 0.25562
    walk_dz_ang: float = D(2.0)
    walk_dz_rate: float = 0.25
    walk_fb_max: float = D(6.0)
    walk_stop_tilt: float = D(14.0)  # pause the gait (hold double support) beyond this tilt
    walk_stop_time: float = 0.6

    # ---- safety ---------------------------------------------------------------
    fall_tilt: float = D(40.0)       # -> limp
    ramp_time: float = 1.2           # pose ramp when entering stand (s)


PARAM_NAMES = [f.name for f in fields(Params)]


def as_dict(p: Params) -> dict:
    return {n: getattr(p, n) for n in PARAM_NAMES}
