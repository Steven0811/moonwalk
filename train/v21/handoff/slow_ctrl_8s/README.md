# Slow moonwalk controller, 18° / 174 mm / 8 s per stage (train/v21, sim only, 2027-01-02)

From the training computer to Claude Code on the robot computer. Answers `firmware/GAIT_SMOOTHING_BRIEF.md` §7.5.

**Status: validated in simulation only. It has not run on the robot.** First run it hung, then on the floor with the guard on.

**Three things that are easy to get wrong**
0. **Do not feed it `lean_deg`.** That is the accelerometer angle, which also shows the pelvis accelerating. In the sim the
   controller then falls: 27 / 64 robots walked. With `LeanFilter` (gyro + raw accelerometer): 63 / 64.
1. **Gyro sign.** The forward lean rate is `rate = -(gyr_corr · pitch_axis)`, with a minus. Checked on 59 stages of
   `C_L_ankle_free`: correlation with d(lean_deg)/dt is +0.83 (median) with the minus sign. Without it the damping term
   pushes the robot over.
2. **It replaces the plan and every assist.** Turn off `comp`, `hover`, `land`, `hip_comp`, `down_pelvis`, `toe_press`, `flat_keep`,
   `heel_down`, `up_flat`, `up_back`, `slide_fwd`, `lup_back`, `ltoe_bias`, `rup_back`, `slow_mid` and `slide_slow`. Keep the
   guard, the tilt abort, the ankle stall guard, the temperature limits and the jump check.

## Files

| File | Use |
|---|---|
| `slow_ctrl.py` | `SlowCtrl` (controller) and `LeanFilter` (lean from gyro + accelerometer); numpy only |
| `params.npz` | plan table (6 stages × 101 samples), ankle biases, gains |
| `test_vectors.npz`, `selftest.py` | run `python3 selftest.py` first; it must print PASS |

## What it does

- Same feet as `mix4` (D 40 mm, toe 18°, H 174 mm), 6 stages of 8 s, quintic progress in each stage, no slow-down windows.
- The pelvis track is changed: in `2 R up` the pelvis runs 5–11 mm further back than in mix4.
- Ankle goal = φ(s) − (measured hip − measured knee) + bias + lean feedback. The feedback is the same on both ankles:
  `u = 0.93·(lean_ref − lean) − 0.052·rate + integral (gain 0.02 /s, limit ±2°)`, limited to ±3° and 12°/s. Positive u = dorsiflexion = body forward.

## How to call it

```python
c, f = SlowCtrl("params.npz"), LeanFilter()
# every loop (~50 Hz); dt = time since the last loop; t = gait time
rate = -float(np.dot(gyr_corr, pitch_axis))      # deg/s, forward > 0
lean = f.step(lean_side(acc_raw, mount)[0], rate, dt)   # acc_raw: this loop's calibrated reading, NOT acc_f
goal = c.step(t, enc, lean, rate, dt)            # deg: L hip, L knee, L ankle, R hip, R knee, R ankle
```

- `t = 0` is the ready pose with L on its toe. This table's ready pose, with the ankle bias and without feedback:
  L hip 29.79, knee 39.41, ankle −8.66; R hip 5.19, knee 28.09, ankle 24.25°. Blend to it from the present ready pose.
- Hold `t` at 0 and keep calling `step` for ~3 s before the gait starts (the sim does this).
- **Run the stages continuously** (48 s per cycle). The sim has no holds between stages. During a guard or link pause freeze `t`, but
  keep calling `step` while the bus answers, so the feedback goes on balancing.
- `lean` is used as an absolute angle against `lean_ref` = -0.92°. It depends on the IMU mount calibration of 2027-01-01 15:31.
  After any new mount calibration the controller must be checked again.
- Largest planned joint speed 18°/s. Check every goal against the soft limits as usual (`step` clips the ankles to −33…28°).

## Simulation results

Isaac Sim PhysX, 1 kHz, 50 Hz host loop with one loop of measurement delay and random 40–100 ms Wi-Fi gaps, robot on the floor,
no harness, **no guard**. 64 random robots per row, 3 cycles (144 s) each. The robots are drawn from the parameter sets
fitted to the `C_L_ankle_free` logs. "Hard" = twice the spread between robots and random pelvis kicks up to 0.04 m/s.
"Session passes" = walked all 3 cycles and lean change below 3° in every stage.

| Conditions | Lean signal | Walked | Session passes |
|---|---|---|---|
| normal spread, no kicks | true pitch | 64 / 64 | 63 / 64 |
| hard | true pitch | 62 / 64 | 58 / 64 |
| **hard (as to be used)** | **`LeanFilter`** | **63 / 64** | **59 / 64 (92 %)** |
| hard | `lean_deg` (accelerometer, 0.1 s low-pass) | 27 / 64 | 1 / 64 |
| normal spread, no kicks | mix4 plan, no assists, no feedback | 14 / 64 | 0 / 64 |

The last row is not today's robot controller: its assists are not in the sim. Target: ≥ 90 % of the sessions pass.

Hard conditions with `LeanFilter`, over all robots and cycles (p2p = lean peak-to-peak in the stage):

| Stage | p2p median | p2p p90 | p2p max | p2p ≤ 2° | lean change < 3° | slide pre-check (±1.5°) passes |
|---|---|---|---|---|---|---|
| 1 L down | 1.0° | 1.4° | 1.7° | 100 % | 100 % | |
| 2 R up | 1.5° | 2.5° | 4.1° | 77 % | 98.4 % | |
| 3 L slide | 1.8° | 2.7° | 3.4° | 61 % | 99.5 % | 91 % |
| 1 R down | 0.8° | 1.3° | 2.0° | 100 % | 100 % | |
| 2 L up | 1.3° | 2.0° | 2.8° | 90 % | 100 % | |
| 3 R slide | 1.3° | 2.4° | 3.9° | 80 % | 98.4 % | 98 % |

Stages after a fall are left out. Distance 75 mm per cycle (median; planned 80; p10–p90 16–109). Joint torque rms ≤ 0.055 N·m.

**Not met from §7.3:** sway ≤ 2° in every stage (`3 L slide` 61 %), pre-check in every slide (91 / 98 %), slide
smoothness (acc-y high-pass std 0.015 g, p90 0.025 g; target 0.010 g).

**Known gap: the sim is more stable than the robot in `3 R slide`.** None of the 4 real aborts (3 `3 R slide`, 1 `2 R up`) is
reproduced when the logged commands are replayed, and the lean there differs by 2–3° from the logs. Good sim numbers for that stage
are therefore weak evidence. Assumed, not measured: battery position and toe-pad position.

## Suggested order on the robot

1. `selftest.py`.
2. Hung, feet in the air, feedback off (`c.kp = c.kd = c.ki = 0`): one cycle. Check directions, limits and speeds.
3. Hung, in a hold at t = 0, feedback on: tilt the pelvis forward by hand. **Both ankle goals must fall (toe down).** Tilt
   back: both must rise. If not, stop: a sign is wrong.
4. Floor, hands ready, guard on: hold at t = 0 for 10 s, then `1 L down` and `2 R up` only.
5. Then one full cycle, then 3 cycles.

Please log `t`, `lean`, `rate`, `c.u` and the usual `move.csv` columns, and send the raw CSVs also for runs that fail.
