# Hand-off: moonwalk robot, real-robot steps 1–5

Written 2026-12-15 on the training computer (Isaac Sim / Isaac Lab) for **Claude Code on the computer that is wired
to the servos**. That computer has no simulator. This file is your starting point; read it in full, then read the root
`CLAUDE.md` (shared spec: motor, joint conventions, general rules). `cad/CLAUDE.md` and `train/CLAUDE.md` only matter
when you need to know how something was designed or simulated.

## 0. Working with this user

- **Reply in Chinese (Traditional)**. Figures / chart text in English.
- **Commit only when the user asks** (or confirms a milestone). End commit messages with the trailer
  `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`. Never commit `example.mp4`, and never commit
  the user's local edit of `train/CLAUDE.md`.
- **Never modify frozen versions**: `cad/v1`–`cad/v7` and `train/v1`–`train/v17` are all frozen. Your work goes under
  `firmware/`. Mechanical problems go back to the training computer as a new cad version, not as code workarounds.
- **No `pip install` without telling the user first** (expected: `pyserial`, `numpy`; maybe `matplotlib`).
- Kill processes by PID only. Do not work around a permission denial.
- Root `CLAUDE.md` "General rules" apply to every number: measure units, **calibrate every sign against a known case**,
  look one layer down when nothing responds, and **report every number with its conditions** (supply voltage, harness
  or not, duration, which joint / servo, floor surface).
- Safety first, every session: robot hung or held with feet off the floor for anything new; a key that disables torque
  on all servos immediately; watch servo temperature and current; battery is a 2S LiPo (do not discharge below 3.5 V /
  cell under load).

## 1. What exists

| Item | State |
| --- | --- |
| Mechanics | `cad/v7` robot **r1**, frozen 2026-12-15, **assembled by the user**. CAD mass 415.4 g (weigh the real parts) |
| Final simulated controller | `train/v17` policy **Q1** (frozen 2026-12-15): rule-based moonwalk controller + PPO residual policy, 100 Hz |
| Sim results of Q1 | 60 s, 1 env, servo latency 5–10 ms fixed: ZMP margin min 10.0–11.4 mm, planned step 65 mm, 2.0 s cycle, ~41 mm/s backward (2778 mm in the 68 s export run); 64/64 robust under randomization (friction ±30 %, mass ±15 %, latency 0–15 ms, backlash 0–1°) |
| Exported for you | `firmware/handoff/data/` (section 3) and a verified numpy port `firmware/handoff/reference/moonwalk_ref.py` |
| Firmware / host code | **none yet** — you write it, under `firmware/` |

Hardware (from `cad/v7/config/robot.yaml` `electronics` / `servo`):

- 6 × **Feetech HD-1910-C001** serial-bus servos: 0.88 N·m stall / 0.216 N·m rated / 7.64 rad/s no-load / 0.088°
  (4096 steps per turn) / backlash ≤ 0.5°, **all at 4.8 V**. Half-duplex async serial, 38400 bps–1 Mbps, IDs 0–253.
  Feedback: position, speed, load, voltage, current, temperature. Range 360° (no stop inside the servo; the printed
  parts have hard stops).
- Controller board **MANGO X4-RP2350B** (RP2350B, RM2 Wi-Fi/BLE, serial-servo bus on UART1, 5 V 6 A output, XT30
  6–14 V input, power switch on the board).
- Battery TATTU ACE 2S 450 mAh 7.4 V (37 g) on the tray.

**Ask the user before step 1** (each changes what you write):

1. Which bus protocol the servos speak: Feetech **SCS** or **STS** (register map, endianness and PID registers differ).
   Take addresses from Feetech's documentation for that protocol and verify every register by reading it back.
2. Does the MANGO board have an **IMU** (step 5 needs pelvis gravity direction and angular velocity)? Which chip, and
   how is it mounted relative to the pelvis axes?
3. Which **voltage** the servos get: 5 V from the board, or the battery's 7.4–8.4 V. The simulation uses the 4.8 V
   ratings; at 7.4 V the servos are faster and stronger, so steps 3–4 must be measured at the voltage actually used.
4. How the computer talks to the servos: a USB–TTL bus adapter directly, or through the MANGO board (USB / Wi-Fi /
   BLE), and whether the user wants the 100 Hz loop on the computer (recommended first) or on the RP2350.

## 2. Joint conventions (must match exactly)

Order everywhere in the hand-off data: `L_hip_pitch, L_knee_pitch, L_ankle_pitch, R_hip_pitch, R_knee_pitch,
R_ankle_pitch` (suggest servo IDs 1–6 in this order; let the user decide). Angles in the data are **radians** unless a
column says `_deg`.

| Joint | Range (robot.yaml) | Positive direction (check on the robot) | Standing pose | Gait targets (steady, Q1) |
| --- | --- | --- | --- | --- |
| hip | −30° … +90° | leg swings **forward** | 15.42° | −3.7° … 27.9° |
| knee | 0° … 120° | **flexion** (heel moves back) | 25.08° | 23.2° … 50.3° |
| ankle | −35° … +30° | **dorsiflexion** (toe up); negative = toe down | 9.65° | 0.1° … **30.0°** (reaches the +30° limit) |

- **Zero pose** (all joints 0°) = legs straight, feet flat on the floor. The standing pose above is the start pose of the
  gait (knees pre-bent).
- The ankle is driven through a 1:1 parallelogram linkage (crank on the servo, rod, lever on the foot): ankle angle =
  ankle servo angle, plus ≈ 0.2° extra backlash.
- Servo raw ↔ joint: `joint_deg = sign × (raw − raw_zero) × 360/4096`. With `raw_zero` near 2048 (horn mounted at mid
  travel) no joint range comes within 60° of the 0/4095 wrap. The horn spline has 25 teeth (14.4° per tooth), so
  `raw_zero` is within about ±82 counts of 2048; measure it, do not assume it.
- Predicted signs from the CAD (left output horns face −X, right ones +X), **assuming raw increases counter-clockwise
  seen from the output horn** — unverified, calibrate on the robot: hip L −1 / R +1, knee L +1 / R −1, ankle L −1 / R +1.
  Left and right must come out opposite.
- Pelvis frame (for the IMU): **+X = robot's right, +Y = forward, +Z = up**. Pitch is about +X, nose up positive.

## 3. What is in `firmware/handoff/`

| File | Contents |
| --- | --- |
| `data/targets_100hz.csv` | `t_s` + six joint targets in degrees, 100 Hz, 70 s, from the simulated Q1 run (starts in the standing pose; 2 s start-up; cycle clock eases in until 8 s; steady 2.0 s cycle after). Open-loop playback (step 4) |
| `data/reference_log.npz` | per 100 Hz step of that run: `tick`, `obs` (35, exact policy input), `act_raw`, `act`, `base` (rule-based targets), `gate`, `targets`, `q`, `qd` (measured, rad, rad/s), `grav` (projected gravity, body frame, unit vector), `angvel` (body, rad/s), `pitch` (rad), `root_z`, `backward_mm` |
| `data/ref_table.npz` | the gait reference per tick: `hk_plan` (planned hip, knee L then R), `phi` (desired foot pitch), `theta` (desired plantarflexion), `phase`, `support`, `startup`. Exactly periodic from tick 800 with 200 ticks |
| `data/params.json` | all constants: preview 2 ticks, residual gate 4.2–5.0 s, action scale 4°, joint limits, sag −0.6°, `flat_ground`, standing pose, observation layout, normalizer |
| `data/actor.npz` | policy weights: `obs_mean`, `obs_std`, `W0..W3`, `b0..b3` (35 → 256 → 128 → 64 → 6, ELU) |
| `data/q1_model_14675.pt`, `q1_run_config.json` | the original rsl-rl checkpoint and run config (backup; not needed with `actor.npz`) |
| `reference/moonwalk_ref.py` | pure-numpy controller + policy. `python3 moonwalk_ref.py` replays the simulated run: max \|numpy − sim\| = 3.7e-6° on the targets, 3.6e-7 on the actor output. Any port (C on the RP2350, etc.) must pass the same replay test |

Simulation conditions of the export: Isaac Sim 6.1 PhysX dt 1 ms, control 100 Hz, 1 env, nominal parameters, servo
latency 7 ms fixed, no observation noise, no harness.

## 4. The five steps

Do them in order; each has a pass criterion. If one cannot pass, report the measured reason to the user instead of
forcing it (root CLAUDE.md). Suggested layout: `firmware/host/` (Python host code: bus driver, calibration, logging,
playback, controller loop), `firmware/calibration.yaml` (per-robot calibration, **not** robot.yaml: robot.yaml is
design data of a frozen cad version), `firmware/bench/` (raw measurements + `report.md`), `firmware/logs/`.

### Step 1 — Bring-up and calibration (robot hung, feet off the floor)

1. Bus driver for the confirmed protocol: ping, read/write registers, sync write positions, read position / speed /
   load / voltage / current / temperature. Set baud to 1 Mbps; assign IDs one servo at a time.
2. Record each servo's EEPROM settings before changing anything (PID gains, limits, offsets) into
   `firmware/bench/servo_eeprom_original.yaml`.
3. With the user holding the robot in the **zero pose** (legs straight, soles flat on a flat board), read `raw_zero` of
   every servo; repeat 3× and take the mean.
4. Signs: for each joint alone, command +3° from the standing pose and confirm the movement against the table in
   section 2 (hip forward, knee flexes / heel back, ankle toe up). Store `id, raw_zero, sign` per joint in
   `firmware/calibration.yaml`.
5. Software limits = robot.yaml ranges minus 2° margin (hip −28…88, knee 2…118, ankle −33…28); also write them as the
   servos' angle limits if the protocol allows, so a bug cannot drive a joint into its printed hard stop.
6. Move slowly (≤ 30°/s) from wherever the robot is to the standing pose, hold 30 s.

Pass: all 6 servos answer at 1 Mbps; signs confirmed by eye on every joint; standing pose reached and held 30 s
(hung) with |error| < 2° and no servo above 50 °C.

### Step 2 — Bus timing (is 100 Hz possible?)

Measure, 1000 repetitions each, at 1 Mbps: (a) one sync write of 6 positions; (b) reading position + speed of all 6
(sync read if the protocol has it, else 6 single reads); (c) a full loop = (a) + (b) + IMU read. Report mean, p99 and
max in ms, the host OS, and the link (USB adapter / board).

Pass: full loop p99 < 10 ms (100 Hz). The simulation's servo latency was 5–10 ms in acceptance and 0–15 ms in the
robustness test; the measured command-to-motion latency of step 3 plus this loop time must stay inside that, otherwise
report it — it needs a retrained policy on the training computer.

### Step 3 — Bench identification (servo model parameters)

The simulation's servo (`train/v17/lib/servo_model.py`), per physics step:

```
target_d = target delayed by the latency
e        = quantize(target_d) − quantize(theta)               (0.088°)
e_bl     = dead band of ± backlash/2 on e                       (gear + linkage play)
tau      = clip(Kp·e_bl − Kd·theta_dot, ± tau_stall·(1 − |theta_dot|/omega_noload) when driving)
```

Current values (estimates): `Kp 4.0 N·m/rad`, `Kd 0.04 N·m·s/rad`, latency 5–10 ms, backlash 0.5° (+ 0.2° ankle
linkage), `tau_stall 0.88`, `omega_noload 7.64 rad/s`. Measure at the **supply voltage the robot uses**, with the
servo's PID registers exactly as they will be on the robot (record them).

- **Kp and backlash (static loading)**: lever (e.g. 10 cm) on the horn, servo holding a fixed target with the lever
  horizontal; hang 0, 20, 50, 100, 150, 200 g (0.2 N·m max, inside the 0.216 N·m rating), read the position after
  0.1 s and after 2 s; repeat with the load on the other side. Plot torque vs deflection: slope = Kp, the flat zone
  around zero = backlash. If the deflection creeps back over the 2 s the servo has an integral term (the sim has none):
  report it. Then measure backlash **on the assembled robot** per joint (hung, push the limb gently both ways with the
  target fixed, 5 repetitions): that is the number the simulation needs (servo + horn + screws + printed parts;
  ankle includes the linkage).
- **Latency, speed, Kd (step response)**: target step of +200 counts (17.6°) and back, 30 times each way; after
  sending, poll that one servo's position as fast as possible for 0.5 s with timestamps. Latency = command to first
  change > 2 counts (minus half a read time); also the peak speed (compare 7.64 rad/s) and overshoot. Fit Kp, Kd and
  latency of the model above to the curves (a small least-squares script) and compare with the static Kp.
- **Masses**: weigh every printed part, servo, battery, board, wiring; total.
- **Wheels**: incline test per foot — it must roll backward and lock forward (calibrate the direction first); the
  angle where a loaded foot starts to roll gives the rolling resistance. Toe-pad friction: incline angle where the
  toe pad starts to slip (μ = tan angle). Floor type matters: note it.

Output: `firmware/bench/report.md` (method, conditions, numbers, plots) and `firmware/bench/results.yaml` with the
fields below. **Do not edit `cad/v7/config/robot.yaml`** (frozen). The training computer copies these into a new cad
version and builds train/v18 (re-import, re-validate ZMP margin and robustness with the measured values).

| results.yaml | robot.yaml field it replaces |
| --- | --- |
| `kp_servo`, `kd_servo` (per joint if they differ) | `servo.kp_servo`, `servo.kd_servo` |
| `latency_ms: [min, max]` (servo + bus loop) | `servo.latency_ms` |
| `backlash_deg` per joint (assembled) | `servo.backlash_deg`; ankle minus servo → `structure.linkage.backlash_deg` |
| `supply_voltage`, measured `no_load_speed`, `stall_torque` if measured | `servo.*` (sim uses 4.8 V ratings) |
| part masses, total | `masses` / electronics masses |
| wheel rolling resistance, toe-pad μ, floor | `friction`, wheel parameters |

Pass: every field measured with stated conditions, repeatability reported (spread over repetitions).

### Step 4 — Open-loop playback of the simulated gait

Play `data/targets_100hz.csv` row by row at 100 Hz (convert with `calibration.yaml`; clamp to the software limits;
before row 0, move slowly to row 0 = the standing pose). Log commanded targets, measured positions, load / current,
temperature, IMU at every step.

1. **Hung, feet in the air**, at 0.25× speed (each row held 4 ticks), then 0.5×, then 1×. Check tracking:
   |target − measured| should stay within a few degrees (sim, steady part, 1 tick later: p99 2.7–3.4° per joint);
   sim joint speeds reach p99 157–248°/s (hip, knee, ankle), so 1× needs real speed headroom — report if the servos lag.
2. **On the floor with a safety line** (slack line from above that catches a fall), 1× only (the gait is designed to be
   dynamically balanced at the 2.0 s cycle; a slowed-down version is not guaranteed to be statically stable). Check what the simulation predicts: the
   flat foot rolls backward on both axles, the support foot stands on its toe pad and does not slip, the swap
   (both feet flat, then the old slider rises on its toe) happens without stumbling.

Note: these targets were computed in closed loop inside the simulation (ankle from measured hip / knee, policy
residual). Replayed open loop on the real robot they ignore its actual state, so falling here is possible and is
information: report where in the cycle (time mod 2.0 s, which keyframe) and which way it falls.

Pass (hung): every joint follows with p99 error < 5° at 1×, no servo > 60 °C or current limit. On the floor: record
side-view video, backward distance, falls.

### Step 5 — Closed loop: rule-based controller + Q1 policy

Port `reference/moonwalk_ref.py` (`Moonwalk.step`) into the host loop. Each 100 Hz tick (tick = 0 at the start, from
the standing pose):

```
q, qd   = calibrated joint angles (rad) and speeds (rad/s) from the servos
g_body  = unit gravity vector in the pelvis frame (level = (0, 0, -1); nose up -> y < 0)
w_body  = pelvis angular velocity (rad/s); w_body[0] = pitch rate, nose up positive
targets = Moonwalk.step(tick, q, qd, g_body, w_body, pelvis_pitch)  -> servos (after calibration / limits)
```

- Before connecting anything, run `python3 moonwalk_ref.py` (replay test) on the new computer, and the same test for
  any port you write.
- **Calibrate the IMU against these conventions with known poses**: robot level → g ≈ (0, 0, −1); tilt nose up by hand
  → g_y negative and w_x positive while tilting. Remap / flip the IMU axes until all three agree. A sign error here
  raises no error and makes the policy fight itself.
- `qd`: the simulation used true joint velocity. Use the servos' speed feedback if it is reliable, else a filtered
  difference of positions; check units (rad/s) against a known motion.
- The residual policy only ramps in between 4.2 s and 5.0 s of the gait; before that the rule-based controller alone
  drives the robot. The reference table wraps after 73 s (handled in `idx()`), so the gait can run indefinitely.
- Order of trials: hung (compare the closed-loop targets with step 4's), then on the floor with the safety line, then
  free.

Pass (on the floor, no line): 60 s without falling; report backward distance per cycle (sim: planned step 65 mm, 2.0 s
cycle, ~41 mm/s), lateral drift per meter, pelvis pitch range (IMU), joint tracking, servo temperatures; side-view video. Compare
each number with the simulation (`reference_log.npz`, `train/v17/README.md`) and state the conditions.

## 5. What to send back

Commit (when the user agrees) and push `firmware/` so the training computer can pull it: `calibration.yaml`,
`bench/report.md`, `bench/results.yaml` + raw CSVs, step-4 / step-5 logs (small ones; large logs and videos stay out of
git — ask the user where to put them). The training computer then makes the next cad version (measured masses) and
train/v18 (measured servo / friction / latency), re-runs acceptance, and if needed retrains Q1 under the measured
conditions; the new export comes back the same way.
