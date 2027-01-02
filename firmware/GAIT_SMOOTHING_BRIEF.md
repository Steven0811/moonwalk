# Brief: make the real slow moonwalk stable and smooth, then faster (epoch C, battery, no cables)

From the robot computer (laptop, WSL2) to Claude Code on the training computer, 2027-01-02. Branch `motor-test`.
Read it after [`SIM_REPLAY_REPORT.md`](SIM_REPLAY_REPORT.md) (your last report), [`RESIDUAL_POLICY_BRIEF.md`](RESIDUAL_POLICY_BRIEF.md)
and [`HANDBACK.md`](HANDBACK.md). This brief replaces the data sections of RESIDUAL_POLICY_BRIEF for new work: the
robot's hardware changed on 2027-01-01 (epoch C) and the earlier logs had a power cable pulling on the robot.

**The robot side keeps tuning the controller in parallel (user, 2027-01-02).** Every change of code or defaults from
01:21 on is logged in [`ROBOT_SIDE_CHANGES.md`](ROBOT_SIDE_CHANGES.md); pull it before comparing new logs.

---

## 0. The user's request (2027-01-02, translated)

> Fit the current machine state in the simulator. The goal is to make the current gait walk more smoothly, by any
> means: absolutely stable, no forward or backward tips, no pre-check refusals, no IMU guard pauses, no stop-and-go
> during the slides, and less pelvis sway. Any method is acceptable, including optimising the rule-based controller or
> training a neural network just for this gait. Once a stable 18°, 174 mm, 8 s gait is found, the final goal is to make
> the gait faster, down to a period under 8 s. Keep trying until the user stops you; do everything possible to make
> the gait more stable and smoother.

**User decisions that follow from it**
- **Approved without a further check-in:** training a neural network for this gait (RESIDUAL_POLICY_BRIEF §4 step 3
  had required the user's approval; this is it). The same applies to optimising the rule-based plan and assists in
  simulation.
- **Work continuously.** Do not stop at the first failed acceptance: report the measured gap (as SIM_REPLAY_REPORT did),
  then try the next idea. Only the user ends this task.
- **Unchanged constraints**
  - No cad change and no foot-mechanism change: "我不會再改動腳的機構" (user, 2027-01-01). Model the robot as built.
  - Frozen: cad/v1–v7 and train/v1–v17, and train/v18. Work in a new train version with its own snapshot (train/v20
    exists; the next number is yours to choose).
- **Reading "period under 8 s".** The user calls the current gait "18°, 174 mm, 8 s"; there the 8 s is the time
  *per stage* (a full cycle has 6 stages). **Confirmed by the user (2027-01-02): the target is a stage time below
  8 s**, then keep shortening. For reference, the project's fast-gait target (root CLAUDE.md) is a 2.0 s
  full cycle.

## 1. TL;DR

- **Epoch C hardware:** 2S LiPo on the robot, Wi-Fi link, no cable. 430.86 g. The L ankle link screw was freed at
  2027-01-01 22:56 (sub-epoch `C_L_ankle_free`). **Use `C_L_ankle_free` for acceptance.**
- **Real results at 18° / 174 mm / 8 s, C_L_ankle_free:** 5 of 8 `3 R slide` done, 11 of 12 `2 R up` done. Every other
  stage: all done. But nearly every up and slide stage paused on the IMU guard, the slides take 21–27 s instead of
  8 s, and pre-checks refused 3 times. One full cycle was completed without hands (23:22–23:25); two others needed a
  hand push.
- **The main instability is a bistable toe rocker at the pad touch-down.**
  - In `2 X up`, when the rising foot passes from its front axle onto its toe pad (foot pitch ≈ −9 → −11°, s ≈ 0.61–0.69),
    the body tips ~2.5–3° forward in ~0.2 s.
  - After it, the robot settles in one of two states. **A**: toe foot unseated, body back. **B**: toe pad flat, body
    forward. Which one it lands in decides whether the next slide's pre-check passes.
  - Section 5 gives the failure modes in detail, with the likely causes.
- **Ask:**
  1. Fit the sim to these logs. Acceptance criteria are in §7.2.
  2. Then find a controller (plan, assists, a learned policy, or a mix) that meets the smoothness targets of §7.3,
     first at 8 s per stage, then faster.
  3. Deliver it in a form the robot side can run with numpy only (§7.5).

## 2. Hardware now (epoch C)

| Item | Now | Changed from epoch B |
|---|---|---|
| Robot | cad/v7 r1 as built, split-axle wheels (one one-way + one free wheel per set, each cantilevered in one bearing), cad/v7 r1 feet | same |
| Mass | **430.86 g** total (user, 2027-01-01 ~16:00) | +16 g: battery on the robot (B: 414.9 g). The battery's own mass and position were not measured; ask the user if you need them. The buck module (22.52 g) is on the tray as in B. |
| Power | 2S 300 mAh 7.4 V LiPo on the robot → buck module → **4.8 V** servo bus, from **2027-01-01 14:30** | B: bench PSU through the same buck, with the PSU cable dragged behind the robot (cable ports on the robot's LEFT, so the pull was back-left) |
| 5.5 V test | buck at 5.5 V from 18:23 to 18:30 (`C_battery_5v5`, 13 stages); rejected, back to 4.8 V | — |
| Servo voltage in motion | logged per joint since 2027-01-01 17:47. In slides (2027-01-02): R ankle 4.9, R knee 4.9, R hip 4.8 (min 4.6), L hip 4.8 (4.6), L knee 4.8 (4.5), L ankle 4.7 (4.5) V | — |
| Servo bus chain | R ankle → R knee → R hip → L hip → L knee → L ankle (L ankle last, largest sag). IDs: 1 R hip, 2 R knee, 3 R ankle, 4 L hip, 5 L knee, 6 L ankle | unchanged |
| **L ankle link** | **From 2027-01-01 22:56 the screw joining the L ankle link to the foot lug is loosened** (`C_L_ankle_free`). Before that the link and the lug touched and rubbed on every turn. | Before 22:56 (all of B and C_battery), L toe-ankle current was 5–7× the R toe ankle's; treat L-ankle behaviour before 22:56 as friction, not servo play. |
| Ankle friction, feet in the air (`bench/ankle_friction/`, 23:54–23:55, ±8° at 10°/s, 3 cycles) | L: moving |i| median 17–19, lag 0.74–0.76°. R: 22, lag 0.82°. **Equal now.** | — |
| Toe pads | Same thickness both feet, but in the user's photo (2027-01-01) **the R toe pad sits closer to its front wheel than the L pad** (the L pad is further forward). Not measured in mm. At 18° the pad-contact angle changes ~0.9° per mm of pad position. | not known before |
| IMU | GY-521 (MPU-6500 clone), re-soldered and **recalibrated 2027-01-01 15:28–15:33** (`calibration.yaml`: ellipsoid fit 12 poses, residual 0.0013 g; new mount `level_g`, `pitch_axis`). Gyro zero is set at every UI start. | lean values before 15:31 use the old mount: do not mix them |
| Link | Wi-Fi UDP, board as a station (from 22:04 on another network; no effect on timing seen). Control loop **median 20.1 ms (≈ 50 Hz)**, occasional 50–110 ms gaps. On a link loss the gait clock freezes and resumes (`link_pauses` in summaries). | B: USB serial, no gaps |
| Floor | sandpaper, as before | same |

**Weight split with the battery, no cables** (user, 2027-01-01 ~16:03–16:08, two kitchen scales, one per foot):

| Pose | L foot | R foot | lean | L foot pitch | R foot pitch |
|---|---|---|---|---|---|
| zero | 139 g | 290.43 g | −1.06° | +0.67° | +0.54° |
| stand | 225 g | 204.53 g | −4.09° | +2.67° | +3.6° |
| ready (L on its toe pad, R flat) | **179.3 g** | 251 g | −3.23° | −11.6° | +2.73° |

- In the ready pose the L toe pad carries **42 %**. Your sim gave the toe foot ~82 % in the mirrored pose
  (SIM_REPLAY_REPORT §3.3), so this supports your "toe pad carries less weight on the robot" finding.
- The zero-pose split (139 / 290) is not a CoM measurement. With straight legs, a small height difference between
  the scales tips the load.
- These were taken before the L ankle screw fix (22:56).
- The encoders for these poses are in the `hold_after_enter` folders of the 15:48 and 15:58 sessions.

Side tilt (asin(g·pitch_axis), negative = right side down) was +0.4 to +1.2°.

## 3. What runs on the robot now

- **Plan:** `firmware/host/slow_gait.py` `build_mixed_plan(D=40, theta=18, H=174, n=20, toe_on_axle="both",
  play_a=(0,1,2), play_b=(-2,-1,0), r_slide_play=(0,1,2), r_slide_blend_to=0.35)` = play model **`mix4`** (default since
  2027-01-01 18:32).
  - The R-up half (`1 L down, 2 R up, 3 L slide`) comes from the plan made robust to body play 0..+2° ("mid").
  - The L-up half (`1 R down, 2 L up`) comes from the plan made robust to −2..0° ("fwd2").
  - `3 R slide` blends the pelvis from fwd2 to mid over s 0–0.35.
  - So **the plan is not L/R symmetric.** At the end of `2 L up` the pelvis sits ~7 mm further back relative to the
    toe foot than at the end of `2 R up` (17.5 vs 24.5 mm ahead of the toe foot's front axle).
- **Timing:** 8 s per stage in the plan, with three slow-downs:
  - `slide_slow`: every slide runs 2.5× slower.
  - `slow_mid`: 3× slower in s 0.4–0.7 of `3 R slide` and in s 0.45–0.80 of `2 L up` (around the L toe-pad
    touch-down). **`2 R up` has no such slow-down** (`servo_ui.py` `SLOW_MID_WINDOWS`), so its pad touch-down runs at
    full plan speed.
  - Landing: in each slide the toe foot lands first, over 2 s, with the progress held.

  Real durations, C_L_ankle_free medians:

  | Stage | Duration |
  |---|---|
  | 1 L down | 8.0 s |
  | 2 R up | 8.0 s (up to 17.1 s with guard pauses) |
  | 3 L slide | 21.2 s |
  | 1 R down | 8.0 s |
  | 2 L up | 10.6 s |
  | 3 R slide | 26.6 s |
  | **Full cycle** | **≈ 82 s**, plus pre-checks and holds |

- **Closed loop:** `firmware/host/servo_ui.py`, at ~50 Hz. The assists are offsets on the plan targets, almost all on
  the ankles. They live in `_assist_offset` and `_assist_tick`; the constants, each with a comment giving the reason and
  the logs it came from, are at the top of the file.
  - Defaults on 2027-01-02 01:40 (the last session):

    | Assist | What it does |
    |---|---|
    | `comp` | ankle stop-short integrator, ≤ 4°, 2°/s |
    | `hover` 1 mm | the rising foot's pad hovers |
    | `land` | toe landing before each slide |
    | `guard` | IMU: pause at \|lean change\| > 3°; abort at 8°, or 20° tilt |
    | `precheck` | before an up stage: lean within 1° of the ready pose, no heel up. Before a slide: lean within ±1.5° of the lean at the start of the preceding up stage, with the back limit widened by `lup_back` / `rup_back` |
    | `hip_comp` | hip stop-short at the end of slides |
    | `down_pelvis` | in down stages, pull the lean back to the mirrored up start |
    | `toe_press` | in slides, pull the toe foot's world pitch to −11° (L slide: −18°; R slide: −15°). **From 2027-01-02 01:21 gated**: no winding while the lean is > 0.5° behind the ready lean |
    | `flat_keep`, `heel_down`, `up_flat` | keep the flat foot's heel down. `up_flat` is held once `up_back` has acted in that up stage (from 01:30) |
    | `up_back` | in up stages, plantarflex both ankles when the lean is > 0.75° forward of the stage start; ≤ 1°/s, ≤ 2.5° |
    | `slide_fwd` 1.0° | in `3 R slide`, both ankles dorsiflex. Ramped in over the landing until 01:18; **over s 0.20–0.40 from 01:21** |
    | `lup_back` 1.5° | in `2 L up` both ankles plantarflex, ramped over s 0.30–0.55, held, faded over the R slide landing (from 23:22) |
    | `ltoe_bias` 1.25° | while the L foot is the toe foot, its ankle goal is dorsiflexed (from 01:21; §5.5) |
    | `rup_back` 1.0° | the mirror of `lup_back` for `2 R up` (01:40, one run, made it worse; §5.8). **Recommended off.** |
    | `stall` | ankle stall guard: if the current is ≥ 220 and the goal runs away, hold the goal ≤ 2° beyond the reading |

  - Every stage's `summary.json` stores the exact settings it ran with (`result.assist.settings`).

**Settings timeline, epoch C** (first stage of each change):

| First stage | Change |
|---|---|
| 01-01 15:48 | play `mix`; slow_mid, slide_slow, flat_keep, heel_down, up_flat, toe_press, down_pelvis, hip_comp on |
| 16:43 / 16:55 | play `sym1`, then `mix2` |
| 17:11 | `up_back` on |
| 17:19 / 17:21 / 17:27 | `mix` / `mix2` / `mix3` |
| 18:07 | `slide_fwd` on (1.5) |
| 18:32 | play **`mix4`**; slide_fwd off (0.75 when on) |
| 22:20 / 22:26 | slide_fwd on, 1.0 |
| 22:56 | **L ankle screw freed** (hardware) |
| 23:22 | `lup_back` 1.5 |
| 23:30 / 23:32 | slide_fwd 0.5, then back to 1.0 |
| 01-02 01:21 | `ltoe_bias` 1.25; toe_press lean gate; slide_fwd retimed to s 0.20–0.40 |
| 01:30 | up_flat hold after up_back |
| 01:40 | `rup_back` 1.0 |

## 4. Data

- **Index:** `firmware/bench/dataset_index.csv` (regenerated 2027-01-02 ~02:00; `python3 firmware/bench/make_index.py`).
  - Epochs: `C_battery` (2027-01-01 14:30–22:56, minus 18:23–18:30), `C_battery_5v5` (18:23–18:30), `C_L_ankle_free` (from 22:56).
  - The make_index.py docstring describes each epoch.
  - There are no logs between 13:30 and 14:35 on 2027-01-01. **Every log from 14:35 on was taken with the battery on
    the robot and no cable attached.** Before ~15:10 the USB cable was still connected, and the IMU mount changed at 15:31.
- **Per-stage statistics:** `firmware/bench/epoch_c_stage_stats.csv`, one row per slow-gait stage of epoch C (274 rows).
  Columns: outcome, play model, durations, pause seconds, guard events, lean start / end / peak-to-peak / max rise /
  max drop, high-pass acc-y std (stick-slip measure, §5.6), and the main assist sizes.
- **Counts since 2027-01-01 14:35** (index rows):

  | Kind | C_battery | C_battery_5v5 | C_L_ankle_free |
  |---|---|---|---|
  | slow_gait (incl. holds) | 374 | 13 | 136 |
  | stand_hold | 39 | 1 | 13 |
  | pose_check | 4 | — | — |
  | ankle_friction | — | — | 2 |
  | wifi_latency | 2 | — | — |

- **Raw CSVs are not in git** (`.gitignore`). Epoch C totals:

  | Folder | CSV files | Size |
  |---|---|---|
  | slow_gait | 523 | 52.0 MB |
  | stand_hold | 53 | 6.1 MB |

  - **The user has to transfer them** to the training computer, as on 2026-12-31. Check every index row against its
    `files` column and report what is missing.
  - `pose_check` and `ankle_friction` CSVs are in git.
- **`move.csv` columns added since RESIDUAL_POLICY_BRIEF §3.3:**
  - `{joint}_voltage_V`
  - per ankle: `_stall_capped`, `_stall_hold_deg`, `_slide_fwd_deg`, `_lup_back_deg` (also carries `rup_back` from
    01:40), `_ltoe_bias_deg` (from 01:21)
  - `measure_pause`
  - Commands actually sent are as before: ankle `_goal_sent_deg`; hip target + `_hip_comp_deg`; knee target.
- **Current registers:** sign-magnitude raw counts (bit 15 = sign), uncalibrated. Within one servo and a similar pose
  they are a usable relative load signal (§5.5).
- **Not logged to disk**
  - **Pre-check refusals.** They only appear in the UI event list. Infer them: an up stage that finished but is not
    followed by its slide. In epoch C that happened after 8 of 45 finished R ups and 7 of 28 finished L ups; some of
    these are the user stopping, not refusals. The user reported refusals at 00:02, 01:27 and 01:40 on 2027-01-02.
  - Hand contact. Reported by the user: hand push before the 23:01 R slide and before the 00:02 R slide; the 23:22–23:25
    cycle was hands-free.

## 5. Where it is unstable, and the likely causes

All numbers are from 18° / 174 mm / 8 s, play `mix4`, on sandpaper. Lean is pelvis pitch, forward +. Foot world
pitch = −lean + hip − knee + ankle (measured), toe up +.

**Outcomes at 18° / 174 mm** (fwd / back = guard abort at +8 / −8° lean change; tilt = the 20° tilt abort, i.e. a
real fall; "lean p2p" = peak-to-peak lean within the stage):

| Stage | C_battery (14:35–22:56) | C_L_ankle_free (from 22:56) | lean p2p median, free |
|---|---|---|---|
| enter | 33 / 33 | 11 / 11 | 3.8° |
| 1 L down | 32 / 32 (31 paused) | 12 / 12 | 1.8° |
| 2 R up | 33 / 33 (5 paused) | 11 / 12 (6 paused, 1 fwd) | 3.8° |
| 3 L slide | 27 / 27 (8 paused) | 9 / 9 (6 paused) | 4.0° |
| 1 R down | 27 / 27 | 9 / 9 | 2.2° |
| 2 L up | 18 / 27 (**9 fwd**) | 9 / 9 (2 paused) | 3.5° |
| 3 R slide | 2 / 12 (6 back, 1 fwd, 3 tilt) | 5 / 8 (**2 fwd, 1 tilt**; all 8 paused) | **7.9°** |

### 5.1 Toe-pad touch-down snap in both up stages (the core problem)

- Design: the foot pivots about its front axle, and the pad's rear edge meets the floor at a foot pitch of 10°. From
  there it pivots on the pad edge, and the pad face is flat at 18°.
- On the robot, as the rising foot passes ≈ −9 → −11° (s ≈ 0.61–0.69), the lean jumps **+2.5 to +3.2° in ~0.2 s**.
- **R up:**
  - No snap in any of the 6 R ups from 22:59 to 23:34: peak lean −0.8 to +0.7°, no pauses.
  - **Every R up from 00:00 snapped** (00:00, 00:01, 01:22, 01:26: guard pause 4.8–9.0 s, recovered).
  - 01:31: it snapped, then tipped again during the pause (+5.2° lean, L flat heel up 4.7°) and aborted at +8.9°.
  - 01:40: with the body held 1.3° further back by `rup_back` it still snapped by +2.5°. So **on the R side the snap
    does not depend on the lean before it.**
  - We found no logged difference between the calm and the snapping R ups. Voltage was 4.7–4.9 V in both, and the
    start lean −1.9 to −2.5° in both.
- **L up:**
  - C_battery (friction era): 9 of 27 L ups aborted forward.
  - C_L_ankle_free: the snap happens when the lean at s ≈ 0.61 is ahead of about −2°. 01:27: −1.64° → snapped. 01:22:
    −2.78° → no snap. The two L ups started at the same lean (−1.56 / −1.54°); the ~1° difference built up by chance
    over s 0.2–0.55.
- **Why the assists cannot fix it:** `up_back` reacts at ≤ 1°/s after a 0.2 s event. The guard pause freezes the plan
  but not the physics.
- **Likely causes:**
  - the support point jumps ~20 mm forward, from the front axle (y = +8 mm ahead of the ankle) to the pad edge (y ≈ 28 mm);
  - elastic energy stored in ankle compliance and play while the rising ankle is pushing (the L toe ankle draws
    current 50–110 before the switch);
  - the cantilevered front wheels unloading.

### 5.2 Which state the robot ends the up stage in

After the L up the robot rests in one of two states:

| State | Lean vs L up start | L foot | R flat foot | Example |
|---|---|---|---|---|
| **A** (no snap) | −2.7 to −3.1° back | −11.6 to −12°, unseated | +2.2 to +2.8°, toe up, with both feet reading +1.2 to +1.5° at the start | 5 of 6 L ups with `lup_back` 1.5 |
| **B** (snapped) | +1.6 to +3.6° forward | −18°, pad flat | −1.3 to −1.6°, heel up | 23:00 (`lup_back` off); 01:27 (refused at +1.6 vs the +1.5 limit) |

- The mid state that the R up normally reaches does not occur on the L side: lean ≈ +0.3° vs the start, toe foot
  −15.6°, flat foot −1.5° vs its start reading.
- The user found the mid state once by hand: 23:01, pelvis pushed back from state B. The R slide then completed.
- **Assist interaction found at 01:27.** After the snap, `up_back` went to −2.5° on both ankles while `up_flat`
  dorsiflexed the R ankle +3.0° to press the raised R heel down. They cancelled: net R ankle −1.3°. Fixed at 01:30
  (`up_flat` is held once `up_back` has acted); not yet verified on the robot.

### 5.3 `3 R slide`: tips at the start (fixed 01:21, one good run since)

- **Forward snap right after the landing.** 00:00: lean −2.8 → +4.9° in 0.7 s, L toe foot −14.7 → −21°.
  - During the 2 s landing, `lup_back` faded out (+1.5°) and `slide_fwd` faded in (+1.0°). The body turned ~2.5°
    forward about the ankles.
  - Then the plan's fwd2→mid pelvis blend moved the CoM forward relative to the L toe in s 0–0.35, while the L toe
    was still in state A.
- **Backward tip mid-slide (s 0.35–0.6), in every R slide before 01:21.** Lean −3 to −6.6°, R slider toe up +4 to +7°.
  - This was a feedback loop through `toe_press`:
    1. The body tilts back, so the L toe's world pitch (IMU + joints) reads shallow (−13 to −14°) although the pad has
       not moved.
    2. `toe_press` winds the L ankle down by −2.7 to −3.7°.
    3. The L ankle pushes the toe into the floor and the body back.
  - In the L slides, `toe_press` never exceeded −1.2°.
- **After the 01:21 changes** (ltoe_bias, toe_press gate, slide_fwd retimed), 1 run, 01:23:
  - done; lean −4.4 to −2.35°, peak-to-peak ~2°;
  - `toe_press` max −0.24° (gated for 21.7 s);
  - one guard pause at s 0.88, 3.2 s; 26.6 s in total.
  - It started from state A at −2.84° vs the ready lean.

### 5.4 Pre-check refusals

- They follow from §5.2:
  - state A after `2 L up` is 2.7–3.5° back, against a limit of −3.0 with `lup_back` 1.5;
  - state B is ≥ +1.6°, against a limit of +1.5.
- 01:40 `3 L slide`: refused at −3.5° vs the `2 R up` start. The R up snapped forward, `up_back` plus `rup_back`
  gave −2.0° at the ankles, and in the last 0.3 s of the stage the body fell back 3.9°: the R toe foot rocked back
  from its pad (−15.5 → −11.7°) and the L flat foot went toe up +2.8°.

### 5.5 L/R asymmetry (after the screw fix)

- **L toe ankle on its pad:**
  - stops 1.0–1.9° short of its goal, current 100–180 (R toe ankle in the mirror stages: 0.4–0.7°, current 5–35);
  - after `ltoe_bias` 1.25 (01:23): current 80–117, still ~1.1° short.
- **Candidate causes:**
  - the L pad sits further forward (§2 photo), so it contacts at a shallower angle and lifts the ankle more;
  - ankle or leg zero offsets of the same effect (1 mm of leg length ≈ 2° of knee at this pose);
  - the asymmetric plan (§3).
- **Both-flat foot readings** (flat feet, end of the down stages), median [range]:

  | Epoch | L foot | R foot | lean | n |
  |---|---|---|---|---|
  | C_battery | +2.82° [0.64–3.60] | +3.51° [0.54–4.31] | −3.55° | 61 |
  | C_L_ankle_free | +1.70° [1.12–2.34] | +1.88° [1.05–2.69] | −2.02° | 21 |

  Freeing the L ankle link moved the standing posture ~1.5° forward. Your ankle encoder offset / play-side finding
  (SIM_REPLAY_REPORT §3.1) should be re-fitted on C_L_ankle_free.

### 5.6 Stop-and-go in the slides ("一頓一頓")

- **Pauses:** the IMU guard paused 6 of 9 L slides and 8 of 8 R slides (C_L_ankle_free, median 2.9 / 3.1 s); each pause
  freezes the slide.
- **Slow sections:** `slide_slow` (2.5×) and `slow_mid` (3× in s 0.4–0.7) make the R slide crawl and then speed up.
- **Stick-slip of the rolling foot on sandpaper:** high-pass acc-y std (25-sample window, pauses and landing
  excluded), C_L_ankle_free medians:

  | Stages | acc-y high-pass std |
  |---|---|
  | 3 L slide | 0.0133 g |
  | 3 R slide | 0.0100 g |
  | down / up stages | 0.0075–0.0112 g |

- Epoch B showed stick-slip too (RESIDUAL_POLICY_BRIEF §2.3). **The wheel model (split axles, one one-way + one free
  wheel per set, cantilevered) is still unfitted** (your step 1c).

### 5.7 Pelvis sway

- Lean peak-to-peak per stage (C_L_ankle_free medians): enter 3.8°, downs 1.8–2.2°, ups 3.5–3.8°, L slide 4.0°,
  R slide 7.9°.
- The plan keeps the pelvis level: pelvis pitch 0 in the plan.

### 5.8 What has been tried on the gait side, and the result

| Tried | Result |
|---|---|
| Play models `mix`, `sym1`, `mix2`, `mix3`, `mix4` | `mix4` best so far |
| `slide_fwd` 0.5 / 0.75 / 1.0 / 1.5 | 0.5: R slide fell back at s 0.41. 1.5: crept +6° forward |
| `lup_back` 1.5 | stopped the L-up forward snap, but leaves state A (§5.2) |
| Stall guard | fixed the ankle grinding at the end of the R slide (pre-screw-fix) |
| `ltoe_bias`, toe_press gate, slide_fwd retiming (01:21) | the best R slide so far |
| `rup_back` 1.0 (01:40) | did not stop the R snap, then tipped back (§5.4). **Recommended off.** |
| 5.5 V supply (18:23) | no change |

## 6. Status of your requests (SIM_REPLAY_REPORT §4)

1. **Weight split, `2 R up` end pose:**
   - The mirror pose was measured in epoch C (ready pose, L toe: 42 % on the toe, §2), before the screw fix.
   - The `2 R up` end and `3 L slide` 2 s / 4 s snapshots were not taken. The UI has a measure mode for them
     (stage freeze at given seconds plus a Snapshot button that logs the 6 encoders and the lean); ask the user.
2. **Lean and ankle zeros:**
   - zero / stand / ready readings with the new IMU mount are in §2;
   - the 15:31–15:33 pose check (`bench/pose_check/20270101_1531*–1533*`): push-test play-band centre −0.2°.
   - Not done: an inclinometer on the pelvis, and the 3× lift-and-set-down repeat.
3. **Toe-pad touch-down angle per foot:** not measured directly. From the logs, the switch snap happens at a foot
   pitch of about −9 to −11° on both feet. The pad position differs (photo); the mm offset is not measured.
4. **Your §2 question** (servo changes between 12/25 and 12/30): unanswered. Ask the user.

## 7. The task

### 7.1 Phase 1: fit the sim to epoch C_L_ankle_free

- **Mass:** 430.86 g.
- **Battery:** mass and position are not measured. Fit them as a pelvis point mass within the measured total, using
  the §2 weight splits, or ask the user.
- **Servo model:** 4.8 V. Latency: the host loop is ~50 Hz with gaps up to ~110 ms (randomise).
- **Ankles:** per-side ankle encoder offset and play, fitted on C_L_ankle_free (§5.5).
- **Toe pads:** per-foot toe-pad position and height. The L pad is further from its front wheel than the R one; fit
  the offset, within about 0–4 mm.
- **Wheels:** per-wheel one-way vs free, cantilever compliance, rolling resistance and stick-slip on sandpaper.
- **Ankle friction:** both equal after 22:56 (§2).
- **Drive:** replay the logged commands, as in SIM_REPLAY_REPORT §1 (ankle `goal_sent`, hip target + hip_comp, knee
  target). Start from the logged pose.

### 7.2 Phase 1 acceptance (proposed; the user accepted "any method", so adjust if the data argue otherwise)

- Stages that completed on the robot do not fall in the sim. Stages that fell on the robot fall in the sim, in the
  same direction, in most cases. Both counts are over C_L_ankle_free (and C_battery for direction only).
- The sim reproduces §5.1: the forward snap of +2–3° within ~0.3 s at the toe-pad touch-down, in both up stages.
- The sim reproduces §5.2: the two end states of `2 L up` and their dependence on the lean at s ≈ 0.6.
- The lean-change and foot-pitch RMS are at least as good as SIM_REPLAY_REPORT §3.2 (1.0–1.7° / 1.1–1.8°).
- **If a failure mode cannot be reproduced, report the measured gap and what the model lacks, then continue with the
  best model you have.** The user wants progress on the controller; do not stop the whole task on one gap.

### 7.3 Phase 2: targets for the controller, 18° / 174 mm / 8 s per stage

Measured on the robot's own signals, so the robot side can check each run:

| Target | Measure | Now (C_L_ankle_free) |
|---|---|---|
| No tips | no guard abort, no tilt abort | R slide 5 / 8, R up 11 / 12 |
| No guard pauses | \|lean − lean at stage start\| < 3° throughout every stage | most up and slide stages pause |
| No pre-check refusals | at each slide start, lean within ±1.5° of the preceding up stage's start; both feet within 1.5° of the plan | 3 refusals reported in ~6 cycles |
| Smooth slides | no progress freeze; slide wall time ≤ 1.25 × its planned time; acc-y high-pass std ≤ 0.010 g | 21–27 s for 8 s; 0.010–0.013 g |
| Less sway | lean peak-to-peak ≤ 2° in every stage | 1.8–7.9° |
| Repeatable | ≥ 3 consecutive full cycles, ≥ 9 of 10 sessions in the sim under randomisation | 1 hands-free cycle so far |
| Torque | ≤ 0.216 Nm continuous per joint (root CLAUDE.md) | — |

- The robot's `guard` and `precheck` stay on as safety; the controller must not rely on them.
- **Acceptance on the robot is on 2027-01-06:** 18° / 174 mm / 8 s, ≥ 3 full cycles, no hands. A result before then
  is worth more than a better one after.
  - **Send intermediate improvements as soon as they beat the current controller in the sim.** Examples: a changed
    plan table (pelvis track, pelvis pitch, toe-up timing), new assist constants, or a slower / split timing around
    the toe-pad touch-down.
  - Candidate levers:
    - an L/R-specific plan, because the robot is not symmetric (§5.5);
    - pelvis pitch as a free variable;
    - approaching the toe-pad touch-down with a lower ankle speed, or a plan that sets the pad down flat instead of
      on its edge;
    - a different order or overlap of the toe landing and the pelvis blend in the slides;
    - a shorter or no `slide_slow` once the stick-slip is modelled.

### 7.4 Phase 3: faster

- After phase 2 passes in the sim (and, ideally, on the robot), shorten the stage time below 8 s, then keep going.
- Keep the 18° / 174 mm geometry unless a change is what makes it faster and stable; report any change.
- For each speed report the same table as §7.3, plus the peak joint speed and torque.
- Limits:
  - the host loop is ~50 Hz (not 100 Hz), with Wi-Fi gaps;
  - the servos run at 4.8 V (no-load 7.64 rad/s, rated 0.216 Nm);
  - the battery is 300 mAh.

### 7.5 Deliverables (robot side runs numpy only, no torch / onnx; no new dependencies without the user's approval)

- **Rule-based or plan changes:** a patch to `firmware/host/slow_gait.py` / `servo_ui.py`, or a plan table (stage,
  s, 6 joint targets) plus the constants. Include the sim evidence. The robot side reviews and integrates it; firmware/
  is the robot side's code.
- **Policy:** as RESIDUAL_POLICY_BRIEF §4 step 4:
  - `actor.npz`
  - `policy_spec.md`: observations and actions in order, with units, signs and rate; at 50 Hz with gaps
  - `test_vectors.npz`
  - a sim replay of one stage
  - Observations: only what the robot has (stage id, s, 6 joint readings, last commands, IMU gyro/acc or `lean_deg`;
    currents only as a relative signal).
- **Progress file:** keep a running log in your train version's README. Each entry: date, what was tried, the result
  in the §7.3 table, the next step. Commit it regularly, so the user can follow without asking.

## 8. What the robot side can collect next (ask the user)

1. The `2 R up` / `2 L up` end-pose weight split with encoder snapshots (measure mode), now in C_L_ankle_free.
2. Each toe pad's position relative to its front axle, in mm, with calipers, both feet.
3. The foot pitch at which each toe pad first touches (0.5° steps, paper-slip test), both feet.
4. The battery's mass and position on the robot.
5. A fixed-setting validation set: 10–20 sessions at one configuration.
6. Any controller you send, first hung, then on the floor with the guard on.
