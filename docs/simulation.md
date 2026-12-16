# The hardware-faithful simulator (`sim/`)

The goal is that anything that works here has a fair chance on the real robot. A
controller that only works in a clean simulator is worthless. So every hardware
imperfection we know about is modelled, and the parameters are tuned and checked on
*randomized* robots.

| Real robot | Simulation (`sim/hardware.py`) |
| --- | --- |
| 3–4° gear play | Each servo joint gets a series `<joint>_play` hinge with limits ±play/2 and almost no stiffness. That is a true dead zone, not a soft spring. |
| Stiff position servo, about 10 kg·cm | Position actuator, kp 25 N·m/rad (legs) / 15 (arms), torque limit 1 N·m, 300°/s speed limit |
| Servo interpolates over the commanded time | Each servo ramps linearly to its target over 40 ms (`move_time`) |
| 1° command resolution, servo end stops | Exactly the firmware mapping (`controller/servo_map.py`): `clamp(lround(zero + sign·deg(q)), min, max)`. Clamped ticks are counted, and the tuner penalises them heavily. |
| Bus: 16 packets 1.53 ms apart, fixed order | Each joint's target arrives at its own slot time plus servo latency |
| Horn / calibration error | Per-joint `calib_err` offset |
| MPU-6050 | MuJoCo accelerometer + gyro at the real mounting site, including linear acceleration, plus noise, gyro bias, servo vibration and the 44 Hz DLPF |
| Firmware filter | The *same* `controller/imu_filter.py` at 100 Hz, tared after settling. The tare is corrected as if it was taken on level ground, so a slope shows up as tilt, and the mount misalignment remains as a tare error. |
| Mass / COM / friction / floor | Mass scale per body, torso COM offset, payload, friction 0.5–1.2, slopes up to ±2.5° |

`HwConfig()` is the best guess for this robot. `HwConfig.randomize(rng, level)` draws a
different robot; `level` 1.0 is pessimistic.

## Running it

```powershell
python tools\eval_suite.py --params config\tuned_walk.json config\tuned_stand.json --rand 8
python tools\eval_suite.py --gif          # renders docs\media\*.gif
python tests\test_kinematics.py           # IK vs MuJoCo forward kinematics
```

`sim/runner.py` drives one episode the way the firmware does:

1. Read the IMU.
2. Call `Controller.step`.
3. Send the targets.
4. Advance 50 ms.

Events schedule pushes and walk commands. `metrics()` returns falls, peak and RMS tilt,
an oscillation measure (RMS tilt change per tick) and the achieved velocities.

## Known gaps

* Foot–ground contact is rigid boxes. The real soles are slightly soft and rubbery.
* The servo has no real internal controller model (no PID overshoot, no current limit
  dynamics). The stiffness and play ranges are deliberately wide to cover this.
* Battery sag (slower, weaker servos near empty) is only covered through the
  torque/speed randomization.

When the real robot disagrees with the simulator, measure the difference: log `v`
telemetry, push tests, or a position read after a move. Then widen or shift the matching
`HwConfig` range and re-tune. Don't hand-tweak the controller to fit one robot state.
