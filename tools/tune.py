"""Robust parameter tuning against the hardware-faithful sim.

    python tools/tune.py walk  --iters 40 --pop 16
    python tools/tune.py stand --iters 30 --pop 16

A (mu, lambda) evolution strategy in normalised parameter space.  Every candidate is
scored on the full scenario suite on several *fixed* hardware samples (nominal + random
play/stiffness/latency/mass/friction/calibration/IMU errors), so a parameter set only
wins if it is robust - not if it exploits one exact sim.  Best params are written to
config/tuned_<suite>.json and can be merged with tools/apply_tuned.py.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
from multiprocessing import Pool

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from controller.params import Params  # noqa: E402
from sim.hardware import HwConfig  # noqa: E402
from sim.runner import Event, metrics, run  # noqa: E402

D = math.radians

SPACES = {
    "walk": {
        "gait_period": (0.55, 1.2), "gait_dsp": (0.1, 0.45), "gait_lift": (0.004, 0.010),
        "gait_sway": (0.004, 0.03), "gait_sway_phase": (-0.08, 0.12), "gait_crouch": (0.003, 0.008),
        "gait_torso_pitch": (D(-2), D(10)), "walk_x": (-0.012, 0.012), "stand_width": (0.0, 0.016),
        "walk_kd_pitch": (0.0, 0.06), "walk_kd_roll": (0.0, 0.06), "walk_kd_hip_roll": (-0.03, 0.03),
        "walk_kp_pitch": (0.0, 0.4), "walk_kp_roll": (0.0, 0.4), "turn_radius": (0.01, 0.12),
        "gait_arm_swing": (0.0, 10.0),
    },
    "stand": {
        "bal_kp_pitch": (-0.2, 0.6), "bal_kd_pitch": (-0.02, 0.08), "bal_kp_roll": (-0.2, 0.6),
        "bal_kd_roll": (-0.02, 0.08), "bal_hip_roll_kd": (-0.04, 0.04), "bal_hip_k": (-1.0, 1.0),
        "bal_arm_k": (-3.0, 3.0), "bal_arm_roll_k": (-3.0, 3.0), "bal_absorb_k": (0.0, 0.02),
        "rec_enable": (0.0, 1.0), "rec_cp_x": (0.015, 0.07), "rec_cp_y": (0.02, 0.09),
        "rec_gain": (0.3, 2.5), "rec_max_step": (0.015, 0.06), "rec_max_step_y": (0.01, 0.04),
        "rec_sway": (0.0, 1.0), "rec_steps": (1.0, 3.0), "rec_lat": (0.0, 0.12),
        "stand_crouch": (0.003, 0.012), "stand_x": (-0.006, 0.012), "torso_pitch": (D(-3), D(8)), "bal_absorb_max": (0.0, 0.004),
        "rec_period": (0.3, 0.8), "rec_dsp": (0.05, 0.4), "rec_lift": (0.004, 0.010),
    },
}

WALK_CMDS = [(0.0, 0.0, 0.0), (0.04, 0.0, 0.0), (-0.03, 0.0, 0.0), (0.0, 0.02, 0.0),
             (0.0, -0.02, 0.0), (0.0, 0.0, 0.3), (0.0, 0.0, -0.3)]
STAND_PUSHES = [(2.5, 0, 0), (-2.5, 0, 0), (4, 0, 0), (-4, 0, 0), (0, 5, 0), (0, -5, 0),
                (0, 8, 0), (0, -8, 0)]
STAND_PUSHES_BIG = STAND_PUSHES + [(5.5, 0, 0), (-5.5, 0, 0), (0, 11, 0), (0, -11, 0)]
N_RAND = 2
PUSHES = STAND_PUSHES


def hw_set(n_rand=None, level=0.6, seed=1234):
    n_rand = N_RAND if n_rand is None else n_rand
    rng = np.random.default_rng(seed)
    return [HwConfig()] + [HwConfig.randomize(rng, level) for _ in range(n_rand)]


def make_params(base: dict, x: dict) -> Params:
    p = Params()
    for k, v in base.items():
        setattr(p, k, v)
    for k, v in x.items():
        setattr(p, k, float(v))
    return p


def score_walk(p: Params, cfgs):
    total, falls = 0.0, 0
    for ci, cfg in enumerate(cfgs):
        for cmd in WALK_CMDS:
            tr = run(make_params({}, vars(p)), cfg, 7.0,
                     [Event(0.5, "walk"), Event(0.5, "cmd", cmd)], seed=ci)
            m = metrics(tr, 1.5)
            if m["fell"]:
                falls += 1
                total -= 60.0 + 20.0 * (1.0 - min(1.0, max(m.get("t_fall", 0), 0) / 7.0))
                continue
            T = max(m["dur"] - 1.0, 1.0)
            vx, vy, wz = m["dx"] / T, m["dy"] / T, m["dyaw"] / T
            # tracking terms (velocities measured over the whole walk incl. ramp-in)
            err = abs(vx - cmd[0]) / 0.04 + abs(vy - cmd[1]) / 0.02 + abs(wz - cmd[2]) / 0.3
            total -= 4.0 * err
            total -= 0.8 * (m["std_pitch"] + m["std_roll"]) + 1.5 * m["osc"]
            total -= 0.15 * max(0.0, m["peak_tilt"] - 8.0)
            total -= 150.0 * m["clamp_frac"]          # never rely on joints beyond the servo limits
    return total, falls


def score_stand(p: Params, cfgs):
    total, falls = 0.0, 0
    for ci, cfg in enumerate(cfgs):
        tr = run(make_params({}, vars(p)), cfg, 4.0, seed=ci)
        m = metrics(tr, 1.0)
        if m["fell"]:
            falls += 1
            total -= 100
        else:
            total -= 5.0 * (m["std_pitch"] + m["std_roll"]) + 10.0 * m["osc"]
            total -= 20.0 * (any(md == 3 for md in tr.mode))   # no stepping when calm
            total -= 300.0 * m["clamp_frac"]
        for f in PUSHES:
            tr = run(make_params({}, vars(p)), cfg, 5.0, [Event(1.0, "push", f, 0.15)], seed=ci)
            m = metrics(tr, 1.0)
            if m["fell"]:
                falls += 1
                total -= 40.0
            else:
                total -= 0.2 * m["peak_tilt"] + 2.0 * m["osc"]
                total -= 10.0 * math.hypot(m["dx"], m["dy"])
                total -= 100.0 * m["clamp_frac"]
    return total, falls


def evaluate(args):
    global N_RAND, PUSHES
    suite, base, x, cfg_seed, n_rand, big = args
    N_RAND = n_rand
    PUSHES = STAND_PUSHES_BIG if big else STAND_PUSHES
    p = make_params(base, x)
    cfgs = hw_set(seed=cfg_seed)
    try:
        if suite == "walk":
            return score_walk(p, cfgs)
        return score_stand(p, cfgs)
    except Exception as e:  # unreachable IK etc. -> very bad score
        return -1e4, 99


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("suite", choices=list(SPACES))
    ap.add_argument("--iters", type=int, default=30)
    ap.add_argument("--pop", type=int, default=16)
    ap.add_argument("--sigma", type=float, default=0.18)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--base", default="", help="json of params fixed for this run")
    ap.add_argument("--start", default="", help="json of starting values")
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) - 1))
    ap.add_argument("--nrand", type=int, default=2, help="random robots per candidate")
    ap.add_argument("--big", action="store_true", help="add 5.5 N sagittal / 11 N lateral pushes")
    ap.add_argument("--out", default="", help="output json (default config/tuned_<suite>.json)")
    a = ap.parse_args()
    space = SPACES[a.suite]
    keys = list(space)
    lo = np.array([space[k][0] for k in keys])
    hi = np.array([space[k][1] for k in keys])
    base = json.load(open(a.base)) if a.base else {}
    p0 = make_params(base, json.load(open(a.start)) if a.start else {})
    x0 = np.array([(getattr(p0, k) - space[k][0]) / (space[k][1] - space[k][0]) for k in keys])
    mean = np.clip(x0, 0, 1)
    sigma = a.sigma
    rng = np.random.default_rng(a.seed)
    mu = max(2, a.pop // 4)
    w = np.log(mu + 0.5) - np.log(np.arange(1, mu + 1))
    w /= w.sum()
    best = (-1e9, None, None)
    out = a.out or os.path.join(ROOT, "config", f"tuned_{a.suite}.json")
    with Pool(a.workers) as pool:
        for it in range(a.iters):
            Z = rng.standard_normal((a.pop, len(keys)))
            Z[0] = 0.0                                  # always re-evaluate the mean
            X = np.clip(mean + sigma * Z, 0, 1)
            cand = [{k: float(lo[i] + X[j, i] * (hi[i] - lo[i])) for i, k in enumerate(keys)}
                    for j in range(a.pop)]
            res = pool.map(evaluate, [(a.suite, base, c, 1234, a.nrand, a.big) for c in cand])
            scores = np.array([r[0] for r in res])
            order = np.argsort(-scores)
            if scores[order[0]] > best[0]:
                best = (float(scores[order[0]]), cand[order[0]], res[order[0]][1])
                json.dump({"score": best[0], "falls": best[2], "params": best[1], "base": base},
                          open(out, "w"), indent=2)
            sel = X[order[:mu]]
            new_mean = (w[:, None] * sel).sum(0)
            # simple success-based step size control
            sigma *= 1.05 if scores[order[0]] > scores[0] else 0.9
            sigma = float(np.clip(sigma, 0.03, 0.35))
            mean = new_mean
            print(f"[{a.suite} it {it + 1:3d}] best {best[0]:9.2f} (falls {best[2]})  gen-best "
                  f"{scores[order[0]]:9.2f} falls {res[order[0]][1]}  mean-score {scores[0]:9.2f}  "
                  f"sigma {sigma:.3f}", flush=True)
    print("best", json.dumps(best[1], indent=1))


if __name__ == "__main__":
    main()
