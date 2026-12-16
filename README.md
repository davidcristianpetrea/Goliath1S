# Goliath1S: reliable standing and walking for the UBTech Alpha 1S

16× UBT-12HC serial servos · ESP32-WROOM-32 · MPU-6050 · 1.65 kg

v6 replaces the V5 pure-RL policies with a **small, explainable classical controller**.

* Ankle, hip and arm balance strategies with smooth deadbands. Capture-point recovery
  stepping is built in but off by default.
* OP3-style omnidirectional gait with gyro damping.
* Tuned and verified on a **hardware-faithful MuJoCo simulator**: real gear backlash,
  bus timing, integer degrees, servo ramps, a realistic IMU with linear acceleration,
  and randomized robots.
* The ESP32 runs a line-by-line C++ port of the Python controller and **proves on-target
  that it computes the same numbers** (serial `T`).

## Results (simulation, held-out robots)

These are the shipped defaults, run on 20 randomized robots the tuner never saw. A robot
is randomized in backlash, servo stiffness and latency, calibration error, IMU mount and
noise, mass and COM, friction and floor slope. Level 0.6 is a realistic spread and 1.0 is
pessimistic. Pushes are applied to the torso for 0.15 s. 3 N for 0.15 s gives the 1.65 kg robot about 0.27 m/s.

| Scenario | Falls, level 0.6 | Falls, level 1.0 | Mean peak tilt (0.6) | Notes |
| --- | --- | --- | --- | --- |
| Stand, calm | 0/20 | 0/20 | 2.0° | no oscillation |
| Push forward 3 N | 4/20 | 7/20 | 10.1° | weakest direction: feet are short in front |
| Push back 3 N | 0/20 | 2/20 | 8.3° | |
| Push left 6 N | 0/20 | 1/20 | 10.6° | |
| Push right 6 N | 0/20 | 4/20 | 10.4° | |
| Push forward 5 N / left 10 N | 20/20 | 20/20 | – | beyond what the servos can catch at 20 Hz |
| Walk forward | 0/20 | 3/20 | 6.4° | 3.3 cm/s |
| Walk back | 0/20 | 0/20 | 6.4° | 1.7 cm/s |
| Walk left / right | 0/20 | 0/20 | 5.3° | 1.8 cm/s |
| Walk in place / turn | 0/20 | 1/20 | 5.3° | turning barely rotates (no hip yaw) |
| Walk, then stop | 0/20 | 3/20 | 6.3° | |
| Walk + 4 N side push | 2/20 | 4/20 | 7.7° | |

Reproduce: `python tools\eval_suite.py --rand 20 --level 0.6 --seed 4242`.

| Standing | Push recovery | Walking | Side-stepping |
| --- | --- | --- | --- |
| ![stand](docs/media/stand_calm.gif) | ![push](docs/media/push_fwd_3N.gif) | ![walk](docs/media/walk_fwd.gif) | ![side](docs/media/walk_left.gif) |

## Quick start

```powershell
pip install -r requirements.txt
python tests\test_kinematics.py                     # IK vs MuJoCo FK
python tools\eval_suite.py --rand 8                 # sim scenarios on nominal + random robots
python tools\export_firmware.py                     # params.h, robot_map.h, golden.h
C:\Users\dvdga\.platformio\penv\Scripts\pio.exe run -d firmware\goliath1s_esp32 -t upload
```

Then follow **[docs/hardware_bringup.md](docs/hardware_bringup.md)**:

1. `T` self test.
2. Check the IMU axes.
3. `C` calibrate the leg zeros.
4. `s` stand.
5. `z` tare.
6. `W` save.
7. Push it, then walk with `f b a d q e`.

## Layout

```
controller/   Python reference controller: kinematics.py, params.py, core.py, imu_filter.py
sim/          hardware-faithful simulator (hardware.py), episode runner, renderer
tools/        tune.py (evolution strategy), eval_suite.py, apply_tuned.py, export_firmware.py
firmware/     ESP32 firmware: src/core/*.h = port of controller/, ubt_bus.h, imu.h, main.cpp
config/       robot_spec.json (joint ids, signs, limits), tuned_*.json
models/       alpha1s_v5.xml + meshes
docs/         architecture, bring-up & calibration, tuning, simulation, V5 post-mortem, references
legacy/       V5 RL stack and firmware (also git tag v5.2-pure-rl)
```

## Docs

* [Architecture](docs/architecture.md): control loop, balance strategies, gait, bus timing
* [Hardware bring-up and calibration](docs/hardware_bringup.md)
* [Tuning](docs/tuning.md): in simulation and live over serial
* [Simulation](docs/simulation.md): what is modelled and why
* [Why V5 failed](docs/why_v5_failed.md)
* [References](docs/references.md): OP3, rUNSWift, NimbRo, B-Human, Rhoban, Open Duck Mini

## Known limitations

* **Turning.** There is no hip yaw joint. The gait turns with a differential stride, so
  the feet have to slip, and on most surfaces it barely turns. A turn-by-steps routine
  (like the factory action) is the next item.
* **Pushes.** Standing push recovery is limited by a 20 Hz bus, slow servos, 3–4° of gear
  play and a knee range that allows only about 15 mm of crouch. Forward pushes are the
  weakest. Recovery stepping exists but is off: in the simulator it caused more falls
  than it prevented.
* All numbers are from simulation. Expect to re-tune a few parameters on the real robot
  ([docs/tuning.md](docs/tuning.md)).
