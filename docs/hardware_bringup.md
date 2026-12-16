# Hardware bring-up, calibration and first steps

Do these steps in order, once after flashing v6. Keep a hand near the robot (or a string
from above) for every step that powers the servos. `l` + Enter always limps the robot.

## 0. Flash and open the monitor

```powershell
C:\Users\dvdga\.platformio\penv\Scripts\pio.exe run -d firmware\goliath1s_esp32 -t upload
C:\Users\dvdga\.platformio\penv\Scripts\pio.exe device monitor -d firmware\goliath1s_esp32 -b 115200
```

On boot, all servos are limp. The IMU measures its gyro bias for about 1 s, so keep the
robot still.

## 1. Self test: `T`

It must print `PASS`. A `FAIL` means the firmware does not compute the same numbers as
the simulator-validated Python code. In that case, do not go further.

## 2. Check the IMU axes: `v`

With telemetry on, tilt the robot by hand:

| Motion | Expected |
| --- | --- |
| chest forward | `p` goes **+**, `gy` positive while moving |
| right side down | `r` goes **+**, `gx` positive while moving |
| robot still | `|a|` ≈ 1.000 |

If an axis is wrong, set `IMU_SWAP_XY` / `IMU_SIGN_X` / `IMU_SIGN_Y` / `IMU_SIGN_Z` as
`build_flags` in `platformio.ini` (for example `-DIMU_SIGN_X=-1.0`) and re-flash.

## 3. Check the bus: `r`

This prints all 16 servos with their position, zero and `q`. Every servo must answer.
If one does not, check its cable and ID before going on.

## 4. Calibrate the leg zeros: `C`, then `W`

The controller's `q = 0` is the straight-leg pose. Every servo horn is a few degrees off.
With 3–4° of gear play on top, an uncalibrated ankle offset is enough to make the robot
lean.

1. Limp the robot (`l`) and hold it upright in the air, or hang it.
2. Pose the legs straight: knees fully straight, both feet flat and parallel, hips
   square (no splay). Take up the gear play by pressing each joint gently toward its
   standing load direction.
3. Send `C`. It reads all leg servos, refuses if one is more than 15° from the factory
   value (wrong pose or wrong ID), and prints the old and new zeros.
4. Send `W` to save to flash.

Arm zeros keep their defaults. The arms do not matter for balance.

## 5. Stand: `s`

`s` only works from limp. It reads every servo first, and that read releases torque. If a
servo does not answer after retries, the robot refuses to stand rather than guess that
joint's position. The robot ramps from its current limp pose to the stance in 1.2 s. Put it on level
ground first. Watch `v`:

* `ack 16` on every line. If not, there is a bus problem. Limp and check the wiring.
* `tx` ≈ 24–25 ms, `dt` ≈ 50 ms.
* Roll and pitch should settle within about 1°.

## 6. Tare the IMU: `z`, then `W`

While the robot stands calmly on level ground, send `z`. The IMU averages for about 1 s
in the background (balance keeps running) and then prints the new offsets. If it reports
`MOVED during tare`, repeat. Save with `W`.

## 7. Push it

Give it a gentle nudge at the chest. You should see the ankles take it first, then the
hips and arms. Recovery stepping is off by default (`rec_enable` 0), so a hard push will
knock it over: keep a hand near it. If it oscillates while standing:

* `=bal_kp_pitch 0.05` (lower ankle gain; default 0.1)
* `=bal_dz_ang 0.035` (wider deadband, in radians)

Save the settings that work with `W`, and tell the simulator about it (see
[tuning.md](tuning.md)).

## 8. Walk

Each of these keys sets a command and starts walking: `f` forward, `b` back, `a` left,
`d` right, `q` / `e` turn. You can also give `c vx vy wz` (m/s, m/s, rad/s) after `w`.
`x` stops at the end of the current step.

Start on a hard, flat floor. On carpet or a slippery table, lower `gait_lift` and
`max_vx`.

## Serial reference

```
s stand | w walk | x stop | c vx vy wz | f b a d q e | l limp | v telemetry | z tare
C calibrate | r read servos | p params | =name value | W save | R reset | T self test | ? help
```

Telemetry line: `T MODE r(deg) p(deg) gx gy ph amp ack tx(ms) c(compute ms) dt(ms)`.
An `IK!` at the end means a foot target was out of reach and was clipped.
