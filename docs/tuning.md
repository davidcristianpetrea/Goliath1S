# Tuning

All controller numbers live in `controller/params.py` (one `Params` dataclass). The same
table is compiled into the firmware and can be changed live over serial.

## In simulation (preferred)

```powershell
python tools\tune.py walk  --iters 40 --pop 14                    # gait + walking feedback
python tools\tune.py stand --iters 30 --pop 14 --base base.json   # balance + recovery
python tools\eval_suite.py --params config\tuned_walk.json config\tuned_stand.json --rand 8
python tools\apply_tuned.py config\tuned_walk.json config\tuned_stand.json
python tools\export_firmware.py
```

* `tune.py` is a (mu, lambda) evolution strategy in normalised parameter space. Each
  candidate is scored on the whole scenario suite, on the nominal robot plus two fixed
  randomized robots. A parameter set therefore only wins if it is robust.
* `eval_suite.py` checks the result on *other* random robots (held out).
* Don't tune standing with `--big`. Those pushes (5.5 N sagittal, 11 N lateral) knock
  over every candidate, so all scores look alike and the search stalls. A run on the
  server stayed at the same fall count from iteration 3 to iteration 45.
* The walk tuner owns `walk_x` and the stand tuner owns `stand_x`. They used to share a
  single `stand_x`, and the walk tuner pulled the standing feet 8 mm back.
* `apply_tuned.py` writes the values into the `params.py` defaults.
* `export_firmware.py` regenerates `params.h` and the golden vectors. Re-flash, then run
  `T`.

The search spaces are in `tools/tune.py` (`SPACES`), and the scores are `score_walk` /
`score_stand`:

* Walk score: velocity tracking, tilt spread, oscillation, falls.
* Stand score: calm sway, no stepping when calm, peak tilt and drift after pushes, falls.

## Hard constraint: the knee range

The knee servos stop at about 66–72° of flexion. That limit comes from where the zero
sits in the servo's 0–180° range, and the factory actions never go further. The ankle
raise ("crouch") and the foot lift therefore share a small budget:

| ankle raise | 8 mm | 10 mm | 12 mm | 14 mm | 16 mm | 20 mm |
| --- | --- | --- | --- | --- | --- | --- |
| knee | 45° | 50° | 55° | 60° | 64° | 72° |

Keep `stand_crouch + bal_absorb_max` and `gait_crouch + gait_lift` at or below about
15 mm. `tests/test_limits.py` checks the defaults with a 4° margin, and the simulator
counts every clamped tick. An earlier tuning run without this check settled on a 24 mm
crouch, which only works in a simulator that has no servo limits.

## On the robot

```
p                       list everything
=bal_kp_pitch 0.2       change one value (radians / metres / seconds)
W                       save to flash (survives reboot)     R  back to compiled defaults
```

| Symptom | Try |
| --- | --- |
| Shaking / buzzing while standing | Lower `bal_kp_*` and `bal_kd_*`; raise `bal_dz_ang` (≥ gear play) and `bal_dz_rate` |
| Slowly leans and stays leaned | Re-tare (`z`); raise `bal_ki` slightly |
| Falls forward from small pushes | Raise `stand_x` (feet forward) or lower `torso_pitch` |
| Walk tips forward / backward | Shift `walk_x` (the foot offset while walking; it fades in from `stand_x` as the gait starts) |
| Want recovery steps | `=rec_enable 1` (off by default: in the simulator, stepping at 20 Hz caused more falls than it prevented). If it steps too eagerly, raise `rec_cp_x` / `rec_cp_y` |
| Feet scuff while walking | Raise `gait_lift`; lower `max_vx` |
| Rocks side to side while walking | Tune `gait_sway` (too little: swing foot drags; too much: over-rolls) and `gait_sway_phase` |
| Walk drifts sideways / turns | Re-calibrate the leg zeros (`C`) first; then trim with a small `c vx vy wz` offset |

When a value on the real robot is clearly better than the simulator's, copy it into
`params.py`. Then ask why the simulator disagreed (see [simulation.md](simulation.md)).
