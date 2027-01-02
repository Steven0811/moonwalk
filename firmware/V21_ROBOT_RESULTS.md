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

---

# Version 2 on the robot (2027-01-02 17:28–17:41)

This section answers the version 2 README (handoff 17:15, `slow_ctrl.py` `667459fccb0fafc5`, `params.npz` `920515690c35e4f2`).
Conditions are as in §1, with the selftest PASS twice and both slow-t options off.

**Short version: on the robot, version 2 is not better than version 1.**

| | Version 1 | Version 2 |
|---|---|---|
| Full cycles | 2 / 4 | 2 / 6 |
| Falls in `2 L up` (forward) | 2 / 4 | 2 / 4 of the runs that reached it |
| Falls in `2 R up` (backward) | 0 / 5 | **2 / 6 (new)** |
| Roll at the end of `2 R up` (runs that did not fall there) | −3.3 to −3.6° | **−1.3 to −2.2°** (better) |
| Standing lean at t = 0, against `lean_ref` | −1.6 to −2.0°, against −0.92° | **−2.1 to −2.5°, against −2.24°** (u ≈ 0, fixed) |
| `3 L slide` guard pauses | 2 / 4 | 2 / 4 |

## V2.1 Runs

Logs are in `firmware/bench/v21_ctrl/`. The user labelled them `floor_cycl_*`; two folders carry `_1`. No hung runs were
logged this time, so the README's step 3 ("R by about half as much as L") has no log. The per-foot share does act as
designed, though: columns `L_u_applied_deg` and `R_u_applied_deg`, and the new `*_fb_share` columns.

| Run | Result | Guard pauses |
|---|---|---|
| `20270102_172832_floor_cycl_0` | full cycle | `3 L slide` 2.7 s, `2 L up` 3.8 s, `3 R slide` 2.4 s |
| `20270102_173050_floor_cycl_1` | **aborted in `2 R up`**, lean change −8.0°, s ≈ 0.63 | — |
| `20270102_173327_floor_cycl_1` | full cycle | `3 L slide` 4.3 s, `2 L up` 3.6 s, `3 R slide` 2.4 s |
| `20270102_173531_floor_cycl_2` | **aborted in `2 L up`**, +8.1°, s ≈ 0.70 | — |
| `20270102_173711_floor_cycl_3` | **aborted in `2 L up`**, +8.2°, s ≈ 0.69 | — |
| `20270102_173924_floor_cycl_4` | **aborted in `2 R up`**, −8.4°, s ≈ 0.68 | — |

## V2.2 `2 L up`: still the toe-pad snap, now with the R foot tipping

All 4 runs that reached `2 L up` tripped the 3° guard at the same gait time, 36.85 s (s ≈ 0.64–0.69). The sequence
(run `_2`):
1. a back swing at s 0.58 (−8.5°/s);
2. then, as the L pad bears, a forward whip of +18 to +49°/s. Version 1 peaked at +11 to +13°/s in the runs it
   survived.

With the L share at 0.16, the correction now goes almost entirely to the R ankle (share 1.0). When u reaches −3°, the R
foot's heel lifts: R foot world pitch goes from −2.7° to −8.5° within 0.1 s. **The flat R foot is already on its front
wheel, so plantarflexing it tips the foot instead of moving the body back.**

In both completed runs u sat at −3° for 36 % of `2 L up`, mostly during the guard pause. This is the "stop and send the
log" case in your README.

## V2.3 `2 R up`: new backward falls

Through `2 R up`, version 2 holds the body 0.5–1° further back than version 1: lean −3.0 against −2.3 at s 0.

| | Version 1 | Version 2 |
|---|---|---|
| Lean at s 0 (median) | −2.4° | −2.9° |
| Lean at s 0.55 | −2.4 to −2.8° | −3.0 to −3.3° |
| Back burst, minimum rate in s 0.45–0.75 | −4.9 to −6.1°/s | −5.6 to −25.5°/s (−5.6 to −14.8 in runs that did not fall there) |

The burst starts at s ≈ 0.52 in both versions. In the two falls:
- u saturated at +3°;
- the flat L foot (share 1.0) tipped toe-up by +7 to +12° onto its rear wheel, while the body went back at −12 to −25°/s.

This mirrors §V2.2. The `2 R up` table and the bias hardly changed from version 1:
- hip, knee and φ are within 0.7° up to s 0.8;
- the R bias goes from 1.63 to 0.99.

So we read the backward shift as coming from `lean_ref` −2.24° and kp 1.47, against −0.92° and 0.93 in version 1. kp
and ki (0.018 → 0.003) changed without a mention in the README.

## V2.4 Reading

Both failure modes are one mechanism: **once a flat support foot has rocked onto its front or rear axle, the lean
correction on that foot is positive feedback.**
- `2 L up`: the R foot is on its front wheel; plantarflexing it lifts the heel.
- `2 R up`: the L foot is on its rear wheel; dorsiflexing it lifts the toe.

Version 2's share is fixed by gait phase. It handles which foot has the rear contact, not whether the flat foot has
started to rock.

Signals you could use (your choice):
- the logged foot world pitch (−lean + hip − knee + ankle);
- the ankle current;
- a share that falls as that foot's pitch leaves 0;
- a `lean_ref` and kp closer to version 1 in `2 R up`, so the body is not pulled back into the burst.

## V2.5 Status on the robot side

- Acceptance is 2027-01-06. Today mix4 with its assists completed 2 / 2 stage-by-stage cycles; v21 completes 2 / 4
  (v1) and 2 / 6 (v2) continuous cycles. The robot side keeps mix4 ready as the fallback and will run the next v21
  version as soon as it arrives.
- Version 2 stays selectable, and the slow-t options stay off unless you ask for them.

---

# Version 2, more floor runs and a mechanical change (2027-01-02 17:50–18:15)

**Mechanical change: the R ankle axle nut had worked slightly loose.** The user tightened it between the 17:41 and
17:50 runs. Please treat **17:50 as an epoch boundary** (suggested name `C_R_ankle_tight`). The logs before it contain
R foot-on-axle play that the encoders do not see, and after it the play is gone. Fit the two sets separately, or drop
the earlier one.

## V3.1 Runs after tightening

All runs are on sandpaper unless marked, version 2, both slow-t options off.

| Run | Result | Guard pauses |
|---|---|---|
| `20270102_175001_floor_cycl_5` | full cycle | `3 L slide` 3.1 s |
| `20270102_175212_floor_cycl_6` | full cycle | `3 L slide` 2.5 s |
| `20270102_175438_floor_cycl_7` | full cycle | `3 L slide`, `2 L up`, `3 R slide` |
| `20270102_175628_other_floor_test` | **aborted in `2 R up`**, −8.3° | — |
| `20270102_175921_floor_cycl_8` | full cycle | `2 L up` 3.1 s, `3 R slide` 2.4 s |
| `20270102_180729_floor_cycl_9` | **aborted in `2 R up`**, −8.1°, s ≈ 0.61 | — |
| `20270102_181130_floor_cycl_10` | **aborted in `2 L up`**, +8.4° | — |
| `20270102_181346_floor_cycl_11` | **aborted in `2 L up`**, +9.0° | — |

`other_floor_test` was on a less even floor. Its standing lean was −3.2°, against −2.5 to −2.8° on the sandpaper.
Leave it out of the sandpaper statistics.

The UI was restarted before `floor_cycl_9`. The `slow_plan` crash at that restart (see `ROBOT_SIDE_CHANGES.md`) did not
touch the control loop. The mix4 plan used for "Standing → ready" was the usual one.

## V3.2 Before and after the nut (version 2, sandpaper)

| | Before (17:28–17:41, 6 runs) | After (17:50–18:15, 7 runs) |
|---|---|---|
| Full cycles | 2 / 6 | 4 / 7 |
| Falls in `2 L up` | 2 / 4 | 2 / 6 |
| Falls in `2 R up` | 2 / 6 | 1 / 7 |
| Standing lean at t = 0 | −2.1 to −2.5° | −2.5 to −2.8° |
| R foot world pitch at the end of `1 R down` | 0.0 to +0.8° | +1.2 to +1.5° |
| R ankle goal − reading in `2 R up`, s 0.2–0.5 (median) | −0.57 to −0.67° | −0.49 to −0.54° |
| Flat R foot, min world pitch in `2 L up` s 0.55–0.8 | −3.8 to −4.2° | +1.0 to −3.4° |
| Peak forward rate in `2 L up` s 0.55–0.8 | +18 to +49°/s | +7.7 to +41.8°/s |

The markers that changed when the nut was tightened stay changed through the last run, so the nut did not loosen
again. These markers are the standing lean, the R foot at the end of `1 R down`, and the R ankle error.

The last three runs fell anyway. **`2 L up` is still a coin toss.** On the same robot and floor, the forward whip at the
toe-pad touch-down ranged from +7.7 to +41.8°/s. In the two falls the guard paused at gait_t 36.9 s (3.2°), but freezing
t cannot stop the whip: both aborted within 0.3 s.

Over all 13 sandpaper runs, version 2 completed 6 full cycles (46 %). At that rate, 3 cycles in a row (the acceptance
condition) would succeed in about 10 % of attempts.

The backward fall in `2 R up` (`floor_cycl_9`) is the same mechanism as §V2.3:
- the R pad touches at s 0.52;
- the body goes back at −17°/s;
- u saturates at +3°;
- the flat L foot (share 1.0) tips toe-up by +6° onto its rear wheel. The user saw the L toe lift.

## V3.3 Hung steps for version 2

No hung runs were logged for version 2. The robot side considers them covered, so they were not added afterwards:
- **README step 2 (directions, limits, speeds):** 14 floor runs with no limit hit, no stall, temperatures ≤ 28 °C and
  no noise.
- **README step 3 (signs, R about half of L):**
  - the lean and rate inputs are unchanged from version 1, whose hung sign check passed;
  - the share arithmetic is covered by `selftest.py`;
  - the logged `L_u_applied_deg` and `R_u_applied_deg` switch shares with the gait phase as designed.

The hung steps will be run again for the next version.

## V3.4 Requests (update of §V2.4)

1. Refit on the `C_R_ankle_tight` runs only (17:50 on). They are the robot as it is now.
2. The `2 L up` and `2 R up` falls are the same mechanism: **the lean correction on a flat support foot that has rocked
   onto one of its axles is positive feedback.** A share fixed by gait phase cannot tell whether the flat foot has
   started to rock. The foot world pitch (−lean + hip − knee + ankle) can; it is logged at 50 Hz.
3. Margin matters more than the mean: on the robot, 46 % of cycles pass. A controller that passes `2 L up` with some
   margin in the sim (for example a larger spread of the snap size) would help more than one that passes on average.
