"""Evaluate the controller on the hardware-faithful sim.

    python tools/eval_suite.py                    # nominal + 8 random robots, summary table
    python tools/eval_suite.py --rand 20 --level 1.0
    python tools/eval_suite.py --gif              # also render docs/media/*.gif (nominal robot)

Scenarios: calm stand, sagittal/lateral pushes, walking in every direction.  "Random
robots" are HwConfig.randomize() samples NOT used by the tuner (different seed), so this
is a held-out robustness check.
"""
from __future__ import annotations

import argparse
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

SCEN = {
    # name: (duration, events, t_metric_from)
    "stand_calm": (5.0, [], 1.0),
    "push_fwd_3N": (5.0, [Event(1.0, "push", (3.0, 0, 0), 0.15)], 1.0),
    "push_back_3N": (5.0, [Event(1.0, "push", (-3.0, 0, 0), 0.15)], 1.0),
    "push_fwd_5N": (5.0, [Event(1.0, "push", (5.0, 0, 0), 0.15)], 1.0),
    "push_left_6N": (5.0, [Event(1.0, "push", (0, 6.0, 0), 0.15)], 1.0),
    "push_right_6N": (5.0, [Event(1.0, "push", (0, -6.0, 0), 0.15)], 1.0),
    "push_left_10N": (5.0, [Event(1.0, "push", (0, 10.0, 0), 0.15)], 1.0),
    "walk_fwd": (8.0, [Event(0.5, "walk"), Event(0.5, "cmd", (0.04, 0, 0))], 1.5),
    "walk_back": (8.0, [Event(0.5, "walk"), Event(0.5, "cmd", (-0.03, 0, 0))], 1.5),
    "walk_left": (8.0, [Event(0.5, "walk"), Event(0.5, "cmd", (0, 0.02, 0))], 1.5),
    "walk_right": (8.0, [Event(0.5, "walk"), Event(0.5, "cmd", (0, -0.02, 0))], 1.5),
    "walk_turn_l": (8.0, [Event(0.5, "walk"), Event(0.5, "cmd", (0, 0, 0.3))], 1.5),
    "walk_in_place": (8.0, [Event(0.5, "walk")], 1.5),
    "walk_stop": (8.0, [Event(0.5, "walk"), Event(0.5, "cmd", (0.04, 0, 0)), Event(4.0, "stand")], 1.5),
    "walk_push_lat": (8.0, [Event(0.5, "walk"), Event(0.5, "cmd", (0.03, 0, 0)),
                            Event(3.0, "push", (0, 4.0, 0), 0.15)], 1.5),
}
GIFS = ["stand_calm", "push_fwd_3N", "push_left_10N", "walk_fwd", "walk_back", "walk_left",
        "walk_turn_l", "walk_push_lat"]


def load_params(paths):
    import json
    p = Params()
    for path in paths:
        d = json.load(open(path))
        for k, v in {**d.get("base", {}), **d.get("params", d)}.items():
            if hasattr(p, k):
                setattr(p, k, float(v))
    return p


def job(args):
    name, ci, cfg, p = args
    dur, ev, t0 = SCEN[name]
    tr = run(p, cfg, dur, ev, seed=ci)
    m = metrics(tr, t0)
    m["stepped"] = any(md == 3 for md in tr.mode)
    return name, ci, m


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--params", nargs="*", default=[], help="tuned json files to overlay")
    ap.add_argument("--rand", type=int, default=8)
    ap.add_argument("--level", type=float, default=0.6)
    ap.add_argument("--seed", type=int, default=777)
    ap.add_argument("--gif", action="store_true")
    ap.add_argument("--only", nargs="*", default=None)
    a = ap.parse_args()
    p = load_params(a.params)
    rng = np.random.default_rng(a.seed)
    cfgs = [HwConfig()] + [HwConfig.randomize(rng, a.level) for _ in range(a.rand)]
    names = a.only or list(SCEN)
    jobs = [(n, ci, c, p) for n in names for ci, c in enumerate(cfgs)]
    with Pool(max(1, (os.cpu_count() or 2) - 1)) as pool:
        res = pool.map(job, jobs)
    print(f"{'scenario':16s} {'nominal':>34s}   random robots ({a.rand}, level {a.level})")
    for n in names:
        rows = [m for (nn, ci, m) in res if nn == n]
        nom = rows[0]
        rest = rows[1:]
        fell = sum(r["fell"] for r in rest)
        def fmt(m):
            if m["fell"]:
                return f"FELL t={m['t_fall']:.1f}s"
            s = f"pk {m['peak_tilt']:4.1f}° osc {m['osc']:.2f}"
            if n.startswith("walk"):
                T = max(m["dur"] - 1.0, 1.0)
                s += f" v({m['dx']/T:+.3f},{m['dy']/T:+.3f},{m['dyaw']/T:+.2f})"
            elif m.get("stepped"):
                s += " step"
            return s
        ok = [r for r in rest if not r["fell"]]
        pk = np.mean([r["peak_tilt"] for r in ok]) if ok else float("nan")
        print(f"{n:16s} {fmt(nom):>34s}   falls {fell}/{len(rest)}  mean pk {pk:4.1f}°")
    if a.gif:
        from sim.render import render
        out = os.path.join(ROOT, "docs", "media")
        os.makedirs(out, exist_ok=True)
        for n in GIFS:
            dur, ev, _ = SCEN[n]
            tr = run(p, HwConfig(), dur, ev, seed=0)
            az = 90.0 if "left" in n or "right" in n or "lat" in n else 135.0
            render(tr.hw, tr.qpos_log, os.path.join(out, f"{n}.gif"), None, every=2,
                   size=(280, 280), azimuth=az, fps=20)
            print("rendered", n)


if __name__ == "__main__":
    main()
