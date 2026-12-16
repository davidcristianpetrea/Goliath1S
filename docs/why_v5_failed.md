# Why V5 (pure RL) shook and fell, and what v6 changes

V5 ran two 69→128→64→16 MLP policies at 20 Hz on the ESP32. They looked good in
simulation. On the real robot, standing oscillated and walking fell. The causes compound:

## 1. A high-gain loop through a long, sloppy delay

| Element | Value on the real robot |
| --- | --- |
| Control rate | 20 Hz (the UBT bus needs ~24.5 ms for 16 moves) |
| Command → servo moving | ~25 ms bus + 40 ms servo interpolation + up to one tick |
| IMU filter lag | complementary filter, tau ≈ 0.5 s for the accel part |
| Gear play | 3–4° per leg joint (measured in the old characterization runs) |
| Policy tilt → joint gain | ≈ 1 rad/rad (read from the policy's response to a 10° IMU tilt) |

The ankle strategy is almost kinematic with stiff position servos. Rotating the feet by
θ relative to the torso tilts the whole robot by about θ. A loop gain of 1 means every
error gets fully corrected one delay later. Add 100–200 ms of delay plus a 3–4° deadzone
(the backlash), and this is the textbook recipe for a limit cycle. That is the
"shaking" you saw.
No team that runs small servo humanoids closes a high-gain loop on the IMU angle. OP3,
rUNSWift, NimbRo and B-Human all use gyro damping plus small, deadbanded angle terms
(see [references.md](references.md)).

## 2. The simulator was too kind

* **No backlash in the servo**, just a soft actuator. The real gears have a dead zone
  where the joint is free.
* **IMU without linear acceleration.** The real MPU-6050 measures gravity *plus* the
  torso's acceleration. During a push or a step, the accel-based tilt is wrong by
  several degrees. The policy never saw that.
* **No bus timing.** Real servos receive their targets 1.5 ms apart, in a fixed order.
* **No integer-degree quantization.**

## 3. A calibration offset baked into the mapping

The firmware mapped `FACTORY_STAND_DEG` (UBTech's straight-leg pose, sim `q = 0`) to the
policy's crouched `NOMINAL_QPOS`. That shifted every leg joint by 8.6° / 17.2° / 8.6°
(hip / knee / ankle) relative to the model. The robot then stood in a different posture
from the one the policy was trained for.

## What v6 does instead

1. **Classical controller with small gains.**
   * Ankle P gain 0.3 rad/rad, gyro D gain 0.03 s.
   * Smooth deadbands wider than the gear play.
   * A slow leaky integrator for trim.
   * Hip, arm and stepping strategies engage only for large disturbances.

   Every number is a named parameter that you can change over serial.
2. **A hardware-faithful simulator.** It models real backlash joints, a stiff
   torque-limited servo, integer degrees, per-slot bus timing and 40 ms ramps. It also
   has an MPU model with linear acceleration and a 44 Hz DLPF, the same gated filter as
   the firmware, calibration errors, and randomization of all of these.
3. **Correct mapping.** `servo_deg = zero_deg + sign·q`, where the zeros come from a
   calibration that reads the servos' own position sensors.
4. **Provable parity.** The firmware is a line-by-line port of the Python controller. The
   `T` self test replays golden vectors and must match to about 1e-9.
