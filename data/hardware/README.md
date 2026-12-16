# Real-robot data (Goliath1S / UBTECH Alpha 1S)

This folder holds **the only real-hardware measurements the project has.** Treat it as read-only ground truth.
Add new logs here as soon as they exist, together with their test conditions.

It was assembled on 2026-12-16 during the pre-rework audit (see `docs/audit/`). Until then these files were
uncommitted, and one log (`terminaloutput3.txt`, the loaded servo test) had already been lost.

## Common facts for all logs

- **Robot:** Alpha 1S, 16× UBT-12HC servos, ESP32-WROOM-32 as bus master, MPU-6050 IMU where the head was.
  Plastic feet. About 1.65–1.73 kg.
- **Servo commands are integer degrees.** IDs 1–6 are arms and 7–16 are legs; see `config/robot_spec.json`.
- **CSV `cmd_*` columns are commanded targets, not measured joint angles.** Reading a UBT-12HC with command `0x02`
  releases its torque, so no firmware read joints during control.

## `copilot_2026-09-23_to_10-18/`

Copied verbatim from the Copilot worktree `davidcristianpetrea-vigilant-doodle`. Analysed in
`docs/audit/history/H4_copilot_sep23-oct19.md` §6 and `docs/audit/technical/T2_firmware_hardware_interface.md` §5.3.

| File | What | Notes |
|---|---|---|
| `terminaloutput.txt` | Characterization firmware serial log (Sep 23) | Includes a **fixed-pose (no policy) push segment** around t = 194–198 s. It shows a passive ring-down at about **2.2–3.3 Hz**. This is the most useful single measurement for controller design. |
| `terminaloutput2.txt` | Automatic ±3° step/query test on leg pitch servos 8, 9, 10, 13, 14, 15, robot supported | Settling error 0 or −1°, i.e. 1° quantization |
| `balance.csv` | Characterization firmware, passive hold, then manual pushes | Quiet stand pitch std 0.03° |
| `balance2.csv` … `balance9.csv` | RL balance firmware candidates with hand pushes (timings from the owner's memory) | **Loop really ran at 92 ms (about 10.9 Hz), not 20 Hz.** Push force uncontrolled. Roll offset drifts 1.5→5.5° across days. Per-file controller and surface are in H4 §6.3. |
| `balance5.csv` | The "validated baseline": Antigravity Sep policy with leg action scale ×1.25 | Push deviation peaks of about 3° (F/L/R) relative to quiet attitude |
| `balance_mousepad_calibrated.csv`, `balance_pitchassist*.csv`, `balance_pitchgain15_mousepad.csv` | Mousepad and pitch-gain variants | The mousepad stops the 1–3 cm foot slip. The 1.5× pitch gain made things worse (15.4°). |
| `balance_supported_pitch.csv` | Robot leaned and held by hand: forward +6.3°, back −9.3° | Shows the policy gain: 0.03–0.25° of joint per degree of tilt |
| `balance_instrumented.csv` | Raw, filtered and delta actions logged (125 ms loop) | Median command change 0.004° per tick, so about 98% of ticks change no integer servo command |
| `sample_standing.csv` | Format sample from session start | — |

## `v5_serial_logs_2026-11/`

These are the owner's serial-monitor pastes from Antigravity chat AG10, extracted verbatim. Analysed in
`docs/audit/history/H5_AG10_nov25-28.md` §5 and T2 §5.4.

| File | Firmware | Key content |
|---|---|---|
| `2026-11-27_V5.0_owner_serial_paste.txt` | V5.0 (20 Hz, 60 ms interpolation) | `m` bus test: ack 16/16 at rest, then **8/16 while moving**. Active stand ack 6–7/16. IMU tare offsets. Fall then limp. |
| `2026-11-28_V5.1_owner_serial_paste.txt` | V5.1 (20 Hz, 40 ms interpolation) | ack 16/16, dt 50.0 ms, inference 0.93 ms, tx 24.5 ms. **Active stand pitch oscillation of about 5–7° peak-to-peak (the "fish on land" sway); calmer while held.** I2C error bursts. Walk command causes 35–39° per-tick commands. |

## Owner hand measurements (from chats)

**Per-servo free travel, measured by hand with the characterization firmware** (Copilot chat, 2026-09-23).

- The software would not go below 10°. "−10" means the owner believes the true low limit is 0°.
- Direction codes:
  - ATF = degrees ascending toward front
  - AU = ascending up
  - DU = descending up
  - DTO = descending to outside
  - DTF = descending to front
  - ATO = ascending to the outside, as written in the original ("ascending to front")
- Other limbs were moved out of the way, so these are free-travel limits, **not** collision-safe limits.
- Servo 1 was first reported as 10–170, then listed as 10–180.

| ID | Range (deg) | Direction | Note |
|---|---|---|---|
| 1 | 10–180 | ATF | |
| 2 | 10–180 | AU | |
| 3 | 10–180 | AU | |
| 4 | 10–180 | ATF | |
| 5 | 10–180 | DU | |
| 6 | 10–180 | DU | |
| 7 | 10–140 | DTO | −10 |
| 8 | 20–180 | DTF | |
| 9 | 10–180 | ATF | −10 |
| 10 | 10–180 | ATF | −10 |
| 11 | 70–180 | DTO | |
| 12 | 40–180 | ATO | |
| 13 | 10–160 | ATF | −10 |
| 14 | 10–180 | DTF | −10 |
| 15 | 10–180 | DTF | −10 |
| 16 | 10–110 | ATO | −10 |

**Factory default pose, read by the ESP32 with the robot limp** (Antigravity AG08, 2026-09-16).

```
ID:  1  2  3  4  5  6 |  7  8  9  10  11 | 12  13  14  15  16
deg: 90 89 90 90 90 90 | 90 60 75 109 89 | 89 120 105 70  90
```

It matches Super169's hard-coded default pose (90,90,90,90,90,90, 90,60,76,110,90, 90,120,104,70,90) within 1°.

**Qualitative reports:**
- About 3–4° of whole-body play even with servos locked.
- Plastic feet slip 1–3 cm on front pushes on hard floor, and 0.5–1 cm on side pushes. No slip on a mousepad.
- With the ESP32 powered off, the servos still hold the pose, and pushes feel "not much different" from active balance.
- Holding the torso lightly stops the V5 sway.

## Never measured yet (needed before any new controller work)

- `0x03` read-without-torque-release on the UBT-12HC.
- Joint zeros and signs.
- Per-joint play and stiffness.
- Step response and dead time at 20, 40 and 100 ms move times.
- End-to-end latency.
- Sole size and friction.
- Mass and COM height.
- Battery voltage under load.
- A repeatable push (striker).

The bench protocols are in T1 §13 and T2 §8.
