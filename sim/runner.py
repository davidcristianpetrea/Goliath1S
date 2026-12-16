"""Closed-loop runner: controller <-> hardware sim, exactly like the firmware loop.

Each 50 ms tick: read the filtered IMU -> Controller.step() -> send 16 targets over the
simulated bus -> advance physics 50 ms.  Optional events (pushes, commands) are applied
at given times.  Returns a trace with true tilt, IMU estimate, COM path, foot clearance.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from controller.core import MODE_LIMP, MODE_STAND, MODE_WALK, Controller, Imu
from controller.params import Params
from sim.hardware import HardwareSim, HwConfig


@dataclass
class Event:
    t: float
    kind: str               # "push" | "cmd" | "walk" | "stand"
    a: tuple = ()
    dur: float = 0.0


@dataclass
class Trace:
    t: list = field(default_factory=list)
    roll: list = field(default_factory=list)
    pitch: list = field(default_factory=list)
    est_roll: list = field(default_factory=list)
    est_pitch: list = field(default_factory=list)
    com: list = field(default_factory=list)
    mode: list = field(default_factory=list)
    q: list = field(default_factory=list)
    yaw: list = field(default_factory=list)
    qpos_log: list = field(default_factory=list)
    fell: bool = False
    t_fall: float = -1.0


def torso_yaw(hw: HardwareSim) -> float:
    sid = hw.m.site("imu_site").id
    R = hw.d.site_xmat[sid].reshape(3, 3)
    fwd = R[:, 0]
    return math.atan2(fwd[1], fwd[0])


def run(params: Params, cfg: HwConfig, duration: float, events=(), seed=0, frames=None,
        settle_stand=True) -> Trace:
    ctl = Controller(params)
    # start already in the standing pose (the firmware ramps from the factory pose first)
    q0 = [0.0] * 16
    ctl.stance_q(q0, params.stand_crouch, params.torso_pitch)
    ctl._arms(q0, 0, 0, 0, 0)
    hw = HardwareSim(cfg, seed=seed, ctrl_dt=params.dt)
    hw.reset(q0)
    ctl.request_stand(q0)
    if settle_stand:
        ctl.p.ramp_time, rt = params.dt, params.ramp_time
    ev = sorted(events, key=lambda e: e.t)
    ei = 0
    tr = Trace()
    n = int(round(duration / params.dt))
    for k in range(n):
        t = k * params.dt
        while ei < len(ev) and ev[ei].t <= t + 1e-9:
            e = ev[ei]
            if e.kind == "push":
                hw.apply_push(e.a, e.dur)
            elif e.kind == "cmd":
                ctl.set_cmd(*e.a)
            elif e.kind == "walk":
                ctl.request_walk(True)
            elif e.kind == "stand":
                ctl.request_walk(False)
            ei += 1
        r, p, gx, gy, gz = hw.imu()
        q = ctl.step(Imu(r, p, gx, gy, gz))
        if ctl.mode == MODE_LIMP:
            tr.fell = True
            tr.t_fall = t
            break
        hw.send(q)
        hw.advance(params.dt)
        tr_r, tr_p = hw.true_tilt()
        tr.t.append(t)
        tr.roll.append(tr_r)
        tr.pitch.append(tr_p)
        tr.est_roll.append(r)
        tr.est_pitch.append(p)
        tr.com.append(hw.com())
        tr.mode.append(ctl.mode)
        tr.q.append(list(q))
        tr.yaw.append(torso_yaw(hw))
        tr.qpos_log.append(hw.d.qpos.copy())
        if frames is not None:
            frames.append(hw)
        if hw.fallen():
            tr.fell = True
            tr.t_fall = t
            break
    if settle_stand:
        ctl.p.ramp_time = rt
    tr.clamp_ticks = hw.clamp_ticks
    tr.hw = hw
    tr.ctl = ctl
    return tr


def metrics(tr: Trace, t_from=0.0):
    t = np.array(tr.t)
    if len(t) == 0:
        return {"fell": True}
    sel = t >= t_from
    r = np.degrees(np.array(tr.roll))[sel]
    p = np.degrees(np.array(tr.pitch))[sel]
    com = np.array(tr.com)
    tilt = np.hypot(r, p)
    # oscillation: rms of tick-to-tick tilt change
    osc = float(np.sqrt(np.mean(np.diff(p) ** 2 + np.diff(r) ** 2))) if len(p) > 2 else 0.0
    out = {
        "fell": tr.fell, "t_fall": tr.t_fall,
        "peak_tilt": float(tilt.max()) if len(tilt) else 0.0,
        "std_pitch": float(p.std()) if len(p) else 0.0,
        "std_roll": float(r.std()) if len(r) else 0.0,
        "osc": osc,
        "dx": float(-(com[-1][1] - com[0][1])),   # FLU x = -Y_world
        "dy": float(com[-1][0] - com[0][0]),
        "dyaw": float(tr.yaw[-1] - tr.yaw[0]) if tr.yaw else 0.0,
        "clamp_frac": float(getattr(tr, "clamp_ticks", 0)) / max(len(tr.t), 1),
        "dur": float(t[-1] - t[0]) if len(t) > 1 else 0.0,
    }
    return out
