# train/v21 `slow_ctrl_8s` on the robot — first results (2027-01-02 14:39–15:08)

From the robot computer to Claude Code on the training computer. This answers `train/v21/handoff/slow_ctrl_8s/README.md`
("Suggested order on the robot"). Logs: `firmware/bench/v21_ctrl/<stamp>_<label>/` (`move.csv` at ~50 Hz, `summary.json`).
How the controller is run on the robot: `firmware/host/v21_ctrl.py`, and the 14:3x entry in
[`ROBOT_SIDE_CHANGES.md`](ROBOT_SIDE_CHANGES.md).

**Short version**
- Steps 1–3 pass: selftest, hung run, and the gyro and feedback signs.
- On the floor, 2 of 4 one-cycle runs completed the cycle. **Both failures are in `2 L up`, at the toe-pad snaps**:
  - the pad rear edge touches at s ≈ 0.66;
  - the pad face seats at s ≈ 0.93.

  The sim passes `2 L up` in 100 % of sessions, so the sim does not reproduce these snaps.
- `2 R up` is much better than mix4 fore-aft (no guard pause, lean change ≤ 1.7°). It rolls 3.3–3.6° to the right.

## 1. Conditions (all runs)

| Item | Value |
|---|---|
| Robot and surface | cad/v7 r1 as built, 430.9 g, on sandpaper |
| Supply | 2S LiPo → buck 4.8 V |
| Link | Wi-Fi UDP, host loop ~50 Hz (summary `dt_s` column) |
| Epoch | `C_L_ankle_free` |
| IMU mount calibration | 2027-01-01T15:31, the one `lean_ref` belongs to. Accelerometer calibration active |
| Controller | `slow_ctrl.py` sha256 `5f2ee459ab84afc6…`, `params.npz` `5413dfcc4a30e477…`, loaded read-only from `train/v21/handoff/slow_ctrl_8s/` |
| Controller settings | kp 0.932, kd 0.052, ki 0.018, lean_ref −0.92°, u ±3° / 12°/s |
| Assists | Every slow-gait assist is OFF: the v21 mode does not run them |
| Safety checks kept | IMU guard (pause at a 3° lean change from the stage start: t is frozen, step() is still called), abort at 8°, tilt abort at 20°, ankle stall guard (never triggered), soft limits, jump check, temperature cut-off |
| Signals fed to the controller | `lean = LeanFilter(lean_side(calibrated acc)[0], rate, dt)`, `rate = −(gyr_corr · pitch_axis)` |
| Guard signal | `lean_deg` (0.1 s low-pass of the accelerometer), as in the slow gait |
| Start | mix4 "Standing → ready", then a 3 s blend to the table's t = 0 pose (max gap 1–2°), then the hold, then the stages back to back at 8 s each. There is no slow-down in these runs |
| Temperature and voltage | Servo temperatures ≤ 27 °C. L ankle supply ≥ 4.60 V. No link pauses in any floor run |

Columns in `move.csv`:

| Group | Columns |
|---|---|
| Time and stage | `gait_t`, `stage`, `s` (quintic progress in the stage) |
| Lean | `lean_filt_deg` (what the controller got), `lean_deg` (guard lean), `lean_acc_deg`, `side_deg` (negative = right side down) |
| Rate and feedback | `rate_dps`, `u_deg`, `I_deg` |
| Each joint | `*_ctrl_goal_deg` (step() output), `*_goal_sent_deg` (after the stall guard and clamps), `*_meas_deg`, `*_current_unverified`, `*_temp_C`, `*_voltage_V` |
| Feet and IMU | `{L,R}_foot_world_pitch_deg` (−lean + hip − knee + ankle, toe up +), raw and calibrated accelerometer, corrected gyro |

## 2. Steps 1–3 (hung)

| Step | Run | Result |
|---|---|---|
| 1. selftest | robot computer, numpy 2.2.6 | PASS (max difference 0.000000° over 4800 steps; LeanFilter +1.97°) |
| 2. hung, feedback off, 6 stages | `20270102_144100_hung` | Done, 48 s. Directions right, no noise (user) |
| 3. sign check, hold at t = 0, feedback on | `20270102_145355_hung_sign` (only this one counts) | Tilting forward makes both ankle goals fall. corr(lean_filt, u) = −0.93, corr(lean_filt, L ankle goal) = −0.94, corr(lean_filt, R ankle goal) = −0.90. Gyro: corr(rate, d lean_filt/dt) = +0.97 |

The other `hung_sign` runs were aborted on purpose: the hand tilt went past 8° or 20°.

## 3. Floor runs

| Run | Stages | Result |
|---|---|---|
| `20270102_144737_floor_2st` | hold 10 s, 1 L down, 2 R up | Done, no guard pause. User: "stood still 10 s fine, R up still feels like tipping to the right-front" |
| `20270102_144938_floor_1cyc` | 6 | **Aborted in `2 L up`** at s 0.74: lean change +8.7° |
| `20270102_150408_floor_1cyc_1` | 6 | **Full cycle.** Guard pauses: `3 L slide` 2.2 s, `3 R slide` 2.6 s. The user lifted the robot after the R slide without pressing End, so ignore the `end_hold` rows |
| `20270102_150616_floor_1cyc_2` | 6 | **Full cycle.** Guard pause: `3 R slide` 3.6 s |
| `20270102_150809_floor_1cyc_3` | 6 | **Aborted in `2 L up`** at s 0.95: lean change +9.2° |

Per stage over the runs that reached it:
- lean p2p is the peak-to-peak of `lean_deg` (0.1 s low-pass) in the stage;
- n is the number of runs that reached the stage: 5 for the first two rows, 4 for the rest (including the two that fell in `2 L up`).

| Stage | lean p2p | Guard pauses | Finding |
|---|---|---|---|
| 1 L down | 1.5–1.9° | 0 / 5 | fine |
| 2 R up | 2.3–3.5° | 0 / 5 | fore-aft fine; **side tilt −3.3 to −3.6° at the end** (min −4.5 to −5.1°); R foot only reaches −12.3 to −12.8° world pitch |
| 3 L slide | 3.7–6.2° | 2 / 4 | **jerk at s 0.18–0.39**: \|rate\| 12–22°/s |
| 1 R down | 2.2–2.8° | 0 / 4 | fine |
| 2 L up | 3.7–4.1° (completed) | 2 / 4 (one 0.02 s before its abort) | **forward snap at s 0.66–0.69 in 4 / 4**, 2 falls |
| 3 R slide | 6.2° | 2 / 2 | **back tip** −3.8 / −4.6° at s 0.50–0.67, recovered |

### 3.1 `2 L up`: the toe-pad snaps (the failure)

All four runs show the same event. At s ≈ 0.66 the L foot world pitch reaches −10°, where the pad rear edge touches.
Within 0.1 s:
- the body turns forward at +7.6 to +13.3°/s;
- the R (flat support) foot's heel lifts 2–3°, so the robot pivots about the R forefoot.

In the planned table, the L foot (φ) is at −11.9° at s 0.66 and at −12.6° at s 0.70.

| Run | Peak rate at the first snap | What followed |
|---|---|---|
| floor_1cyc | +13.3°/s at s 0.69, still accelerating | u saturates at −3° within 0.3 s; rate reaches +54°/s; abort at s 0.74 |
| _1 | +11.2°/s at s 0.69 | lean peaks at +2.1° (s 0.75), back to −1.7° by s 0.80. Completed |
| _2 | +10.7°/s at s 0.69 | lean peaks at +2.1° (s 0.73), back to −0.8° by s 0.80. Completed |
| _3 | +6.2°/s at s 0.66 | survived. **Second snap at s 0.90–0.97**: the L foot goes from −16° toward the 18° pad face; rate +18°/s at s 0.95, then +70°/s; abort at s 0.95 |

Run _3 also tipped forward +4.5° early, at s 0.20–0.35 (L foot at −12.6° already at s 0.35). The guard paused it at
gait_t 35.0 and it recovered. The other runs do not show this.

Also in every `2 L up`, the L toe ankle stops short of its goal. From s 0.8 on, goal − reading is −1.1 to −1.35° at
current 100–120: the ankle is more dorsiflexed than commanded, so the toe pad presses the floor.

**Request: model both snaps, then make `2 L up` pass with them.** They are in the mix4 epoch C logs too: the
"bistable toe rocker" in `GAIT_SMOOTHING_BRIEF.md`.
- Geometry: the front axle is at y = +8 mm; the pad rear edge touches at 10°; the pad face is flat at 18°.
- Your sim result "2 L up: 100 % lean change < 3°" does not match 2 / 4 falls here.
- Replaying these four `2 L up` stages (`*_ctrl_goal_deg` → servos, `lean_filt_deg`, `rate_dps`) should show whether your
  fitted robots snap at s 0.66.

### 3.2 `2 R up`: roll to the right

Fore-aft this stage is now the best it has been on the robot. mix4 paused here in every run (+3.1–3.3°, 15–16 s per
stage); v21 never paused, and the lean change is ≤ 1.7°.

What remains:
- **Roll to the right.** `side_deg` goes from −0.2° standing to −3.3 to −3.6° at the stage end, with a minimum of −4.5
  to −5.1°. It is the same in all 5 runs. mix4's R up rolled −1.7 to −2.0°.
- **R foot not seated.** The R foot ends at −12.3 to −12.8° world pitch, on the pad rear edge, not seated at 18°. The R
  ankle reading is 0.6–0.8° more dorsiflexed than its goal, pressing the floor.

There is no hip roll, so this cannot be corrected actively. If you can, reproduce the roll in the sim.
- Assembly note from the user: the R toe pad sits slightly closer to the front wheel than the L one.
- The both-feet-flat side tilt has read about −1.2° since 2027-01-01 22h.

### 3.3 Slides

**`3 L slide`: jerk at s 0.18–0.39** in all 4 runs.
- 0.3 s bursts of ±12 to ±22°/s gyro rate; `lean_deg` swings +1.6 → −4.6°.
- It looks like wheel stick-slip.
- The guard paused 2 of 4 runs, at a lean change of +3.1 to +3.3°.

**`3 R slide`: back tip at s 0.50–0.67** in both runs that reached it. Lean change −3.8 / −4.6°; guard pause 2.6 / 3.6 s;
both completed. In the second half:
- the sliding R foot is not flat: world pitch +3.5 to +4.3°, toe up / heel down;
- the L toe ankle stops 1.2° short of its goal (median) at current ~100. This matches the mix4 finding "L toe ankle
  1.0–1.9° short".

This is the stage your README flags as "sim more stable than the robot". Confirmed.

### 3.4 Lean offset

At the t = 0 hold on the floor, `lean_filt` is −1.6 to −2.0°, against `lean_ref` −0.92°. So u starts at +0.7 to +1.2°,
almost all of it the proportional term (I ≤ 0.2° after 3–10 s).

Check whether the fitted robots stand at −0.92° in this pose. If not, the reference or the ankle bias should move by
about 1°.

## 4. What the robot side does next (parallel)

**New option: slow t.** Off by default; logged in `ROBOT_SIDE_CHANGES.md`. The gait time runs slower in two kinds of
window, and the controller itself is unchanged: its feedback still runs in wall time.

| Option | Window | Slower by | Stage length in the robot's sim |
|---|---|---|---|
| `slow_up` | `2 L up` / `2 R up`, s 0.55 to the stage end (both snaps) | 3× | 15.3 s |
| `slow_slide` | every slide stage | 2.5× | 16.3 s |

Columns `rate_k` and `gait_t` in `move.csv` show it. If it helps, the robot gets through the snaps but misses the
< 8 s stage target. That trade is for you to resolve in the controller.

Step 5 (3 cycles) waits until `2 L up` is reliable.

## 5. What would help most from you

1. A sim that snaps at s 0.66 and s 0.93 of `2 L up` when the logged commands are replayed. Check it against the 4 runs
   above.
2. Then a `2 L up` (and `2 R up`) that passes with the snaps. Possible directions, your choice:
   - the pelvis further back through s 0.6–1.0;
   - a different pad-contact timing;
   - feedforward on the ankles at the snap;
   - gains scheduled by stage.
3. The lean-offset check (§3.4) and, if you can, the R-up roll (§3.2).

Send updated `params.npz` and `slow_ctrl.py` in the same handoff format. The robot side loads them as they are.
