# Architecture

```
            100 Hz (core 0)                       20 Hz (core 1)
MPU-6050 ──► gated complementary ──► snapshot ──► Controller.step() ──► servo map ──► UBT bus
            filter + gyro LPF                     (mode machine)        zero+sign·q    16 moves, ACK
                                                                        clamp, round   ~24.5 ms
```

| Piece | Python reference | Firmware port |
| --- | --- | --- |
| Leg IK (analytic, 5-DOF, no hip yaw) | `controller/kinematics.py` | `src/core/kinematics.h` |
| Parameters (single source of truth) | `controller/params.py` | `src/core/params.h` (generated) |
| Balance, gait, mode machine | `controller/core.py` | `src/core/controller.h` |
| IMU filter | `controller/imu_filter.py` | `src/core/imu_filter.h` |
| Joint map / zeros / limits | `config/robot_spec.json` | `src/core/robot_map.h` (generated) |
| Golden vectors | `tools/export_firmware.py` | `src/core/golden.h` (generated), serial `T` |

The firmware is a function-by-function, double-precision copy of the Python code. When
you change the controller:

1. Change the Python code.
2. Mirror the change in the `.h` file.
3. Run `python tools/export_firmware.py`.
4. Flash, then run `T`. It must print `PASS`.

## Joint space and frames

* Joint order: R leg 0-4 (hip roll, hip pitch, knee, ankle pitch, ankle roll), L leg 5-9,
  R arm 10-12 (shoulder pitch, shoulder roll, elbow), L arm 13-15.
* `q = 0` is the model's zero: straight legs, which matches UBTech's factory stand pose.
* IMU frame FLU: +x forward, +y left, +z up.
  * +pitch = chest forward; gy > 0 while pitching forward.
  * +roll = right side down.

## Modes

```
IDLE ──s──► RAMP (1.2 s, from the measured limp pose) ──► STAND ◄──► WALK
                                                            │   capture point / w
any active mode ── tilt > 40° for 3 ticks ──► LIMP (torque off) ◄── l
```

## Standing balance (`Balance`)

Each strategy reacts only beyond its own deadband, so small disturbances are absorbed by
the cheapest one:

| Strategy | Input | Action | Params (tuned value) |
| --- | --- | --- | --- |
| Ankle | tilt (deadband 1.5°), gyro (deadband 0.2 rad/s), leaky integral | foot pitch/roll vs torso | `bal_kp_pitch` 0.1, `bal_kd_pitch` 0.053 s, `bal_kp_roll` 0.6, `bal_kd_roll` 0.011 s |
| Hip roll damping | gyro x | hip roll | `bal_hip_roll_kd` 0.013 s |
| Hip (torso) | pitch beyond 4° | torso lean | `bal_hip_k` 0.17 rad/rad |
| Arms | tilt beyond 3° | shoulder pitch / roll | `bal_arm_k` 0.41, `bal_arm_roll_k` −2.0 rad/rad |
| Give | tilt rate | knee crouch | `bal_absorb_k` 13 mm per rad/s, max `bal_absorb_max` 1.7 mm |
| Step | capture point beyond `rec_cp_x` / `rec_cp_y` | 1-3 recovery steps | **off** (`rec_enable` 0). Both server tuning runs found stepping hurts more than it helps at 20 Hz; see [tuning.md](tuning.md). |

All deadbands are *smooth* (`sdz`, from Allgeuer & Behnke). Inside 2r the output is
quadratic, outside it is `x − r·sign(x)`. That avoids the chatter of a hard deadband.

## Walking (`Gait`)

The gait is a state-based omnidirectional pattern in the style of the ROBOTIS OP3:

* **Phase.** Phase 0…1 covers one full cycle (two steps). The left leg swings in
  [0, 0.5).
* **Strides.** Strides are latched at each step start from the slew-limited velocity
  command. Turning is a differential stride (there is no hip yaw).
* **Stance foot.** The stance foot, and both feet in double support, move backwards with
  the body velocity, so the feet never slip relative to the ground.
* **Swing foot.** The swing foot moves from where it lifted off to
  `neutral + ½·stride·(1 + dsp)`. The extra `dsp` share makes up for the stance foot
  sliding back during double support, so the step stays centred. It follows a smooth
  cosine profile and has a sine lift.
* **Sway.** The body sways laterally over the stance foot. The sway amplitude and lift
  ramp in and out over `gait_start_cycles`.
* **Stability pause.** If the tilt exceeds `walk_stop_tilt`, the gait holds double
  support for up to `walk_stop_time` seconds.
* **Feedback.** Gyro damping plus a deadbanded P term on the attitude, applied as foot
  pitch/roll and hip roll. The gains are small and clipped at 6°.

## Bus timing

16 moves at about 1.53 ms each (packet, echo, ACK) take about 24.5 ms. Every move asks
the servo to interpolate over 40 ms, so the servos move smoothly between 50 ms ticks.
Targets are sent alternating legs (R hip roll, L hip roll, R hip pitch, …), then the arms.
That way the two legs get new targets almost at the same time.

Reading a position (`0x02`) **turns the servo's torque off**. The firmware reads only when
the robot is limp: before `s` (to ramp from the real pose), and for `r` and `C`.
