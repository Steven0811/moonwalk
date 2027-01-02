# train/v21 — epoch C robot (battery, L ankle freed): stage-wise sim fit, then a stable, smooth and faster slow moonwalk

- **Parent:** v20 (frozen 2027-01-02 at 4aeec1e; its step 2 did not pass). Copied without `runs/`.
- **Why:** `firmware/GAIT_SMOOTHING_BRIEF.md` (2027-01-02). Fit the sim to epoch `C_L_ankle_free`, then find a controller that
  walks 18° / 174 mm / 8 s per stage without tips, guard pauses, refusals or stop-and-go, then make stages shorter than 8 s.
- **User decisions (2027-01-02):** all new training and tuning happens here; a new cad version, if needed, is cad/v9;
  questions are collected under "Open questions" and do not stop the work; report every hour.
- **Snapshot changes from v20:**
  - total 430.86 g: +15.99 g battery point mass (by difference) at (0, 0, 50) mm in base_link. **Position assumed.**
  - `snapshot/fw/`: copy of the robot-side planner (72c6b1b), used for the `mix4` plan. Not edited.
- **No packages installed.**

## Open questions (待使用者確認; the user answers after 2027-01-02 10:30)

1. Battery: mass and position on the robot (now assumed at the tray centre; the fit moves it fore-aft).
2. Toe pads: distance pad rear edge to front axle, each foot, in mm.
3. Did anything besides the wheels change on the servos between 12/25 and 12/30 (horn, swap, voltage)?
4. 7 epoch-B raw files are still missing (slow_gait 20261231_152347 / 152427 / 152630, stand_hold 20261231_151304 /
   152419, 20270101_111035 / 121015). Not needed for epoch C.
5. Ubuntu's unattended-upgrade replaced the NVIDIA user libraries at 06:51 on 2027-01-02 (595.112.07 -> .13); the loaded kernel
   module is still .07. `nvidia-smi` fails, CUDA and Isaac Sim still start (tested 11:16). A reboot fixes it, but it ends the
   running jobs: when may the computer be rebooted?

## Progress log

### 2027-01-02

- **Tools (new in v21):** `lib/stage_data.py` (real stages at 50 Hz), `lib/batch_replay.py` (one env = one logged stage x one
  parameter set, each stage from its own logged start pose), `tools/fit_stages.py` (CEM fit, every 3rd stage held out),
  `tools/make_pad_usd.py` (toe pad moved per foot), `tools/touchdown_analysis.py`, `run.sh`.
  1008 envs run at about 6 ms per 1 ms physics step; v20 replayed 8 envs in 24 ms (12 processes shared the GPU).
- **Fixes of copied tools:** `check_mass.py` compared the scale test with the wrong standing pose (the 8 s gait pose, in use
  since v18 stage 2; the scale test used cad/v7's). v18's stage 0 result is not affected (it ran before the change). With the
  right pose: total 430.87 g, zero pose −0.73 mm, standing −0.09 mm, all PASS. `replay_floor.py` stops if a raw log is missing
  (v20 skipped it silently).
- **Real data, C_L_ankle_free:** every `2 R up` has the forward snap: 2.2–4.0° within 0.3 s, ending at s 0.61–0.67 (12 of 12),
  also the runs the brief calls calm (they start the snap further back, so the guard did not act). It is systematic.
- **Quasi-static analysis of mix4** (`runs/touchdown/report.md`; rigid robot, battery position assumed):
  - with ±1° free ankle play the body can lean freely in a band. Its width grows from about 1.1–1.3° to 2.6° in `2 R up`
    between s 0.55 and 0.65, i.e. where the real snap happens;
  - at the end of `2 L up` the barrier against tipping back is 0.35 mm of CoM height, against 0.72 mm after `2 R up`.
    This fits state A (body back) after the L up.
- **Fit 1, both up stages** (`tools/fit_stages.py`, CEM, 48 sets x 8 generations, 21 stages of C_L_ankle_free from their logged
  start, every 3rd held out; PhysX dt 1 ms, no harness). Best set, nominal toe pads:
  - no false fall in the 20 completed stages; the 1 aborted `2 R up` does not fall in the sim;
  - lean-change RMS 1.05° and foot-pitch RMS 1.53° (means over stages);
  - the `2 R up` snap is there: median s 0.64 against 0.63 real; about 2–3.5° in most runs, too small in some;
  - `2 L up`: the 7 runs ending in state A match; the 2 that snapped into state B (23:00, 01:27) end in state A in the sim;
  - ankle play L 1.4°, R 0.1° (L pad 3 mm forward: 2.3° / 0.0°, same quality: cost 2.84 vs 2.83, so the logs do not
    fix the pad position). Battery position and IMU zero are not separable either.
- **Fit 2, up stages + slides** (38 stages, 36 sets x 6 generations, from fit 1; finished 03:05): no false fall in 34 completed
  stages; 0 of 4 real aborts reproduced. Lean-change RMS 1.55° (mean); `3 L slide` 1.3–3.0°, `3 R slide` 2.1–2.8° for the
  completed runs. **Gap:** in `3 R slide` the sim body does not move as the real one does, and the sim is more stable than the
  robot. So a controller must hold on a family of robots with margin; the sim alone does not prove the R slide.
- **No work was done between 03:05 and 11:01**: the session was not resumed after fit 2 finished (the computer was on, cause not
  found) and the hourly reports were not sent. From here on the runs are chained in one script (`chain1.sh`).
- **Controller search started 11:07** (`lib/gait_ctrl.py`, `tools/opt_gait.py`): mix4 feet, pelvis track + ankle bias +
  lean feedback (34 parameters), 64 candidates x 16 robots drawn from both fits plus jitter, Wi-Fi gaps, no guard, no
  `slide_slow` / `slow_mid`. Generation 0, 8 s per stage, 1 cycle: the best random candidate walked 15 / 16 robots, 1 / 16
  without reaching the 3° guard limit.
- **Search at 8 s per stage, generation 6 of 12 (11:46; 1 cycle, 16 random robots, no guard, no slow-downs):** best candidate
  16 / 16 walked, 16 / 16 stayed below the 3° guard limit, −74 mm per cycle; lean peak-to-peak (median) 1.0 / 2.0 / 2.2 / 1.0 /
  1.3 / 1.7° for the six stages (target ≤ 2°). Not validated yet on fresh robots, several cycles or with pushes.
  Main changes against mix4: pelvis 5–9 mm further back during `2 R up`, lean feedback on both ankles (kp 0.9, kd 0.06 s).
- **Prepared:** `opt_gait.py --push / --jit` (harder validation), `handoff/slow_ctrl.py` (numpy controller),
  `tools/export_ctrl.py` (export + check against the torch controller).
- **8 s per stage, validated in the sim (`runs/opt/c1_T8`, 12 generations; 64 fresh robots, 3 cycles, seed 1000; PhysX 1 kHz,
  50 Hz loop with Wi-Fi gaps, no harness, no guard, no slow-downs; `tools/eval_report.py`):**
  - 64 / 64 walked, 63 / 64 never reached the 3° guard limit. The mix4 plan without offsets or feedback: 14 / 64
    (that is NOT the robot's present controller, whose assists are not in this comparison).
  - distance 66 mm per cycle (median; 80 planned; p10–p90 36–98); torque rms ≤ 0.050 N·m

  | stage | p2p median | p90 | max | p2p ≤ 2° | dev < 3° | slide pre-check passes |
  |---|---|---|---|---|---|---|
  | 1 L down | 1.2 | 1.4 | 1.8 | 100 % | 100 % | |
  | 2 R up | 1.3 | 2.1 | 4.6 | 89 % | 100 % | |
  | 3 L slide | 1.9 | 2.8 | 4.2 | 57 % | 99.5 % | 92 % |
  | 1 R down | 0.8 | 1.2 | 2.2 | 99 % | 100 % | |
  | 2 L up | 1.3 | 1.9 | 2.7 | 95 % | 100 % | |
  | 3 R slide | 1.4 | 2.0 | 2.7 | 88 % | 100 % | 100 % |

  Not met: sway ≤ 2° in every stage (`3 L slide` worst), pre-check 100 %, acc-y high-pass std 0.018 g against ≤ 0.010 g.
- **6 s per stage** (from the 8 s controller, generation 4 of 10, 12:46): best candidate 16 / 16 walked, 15 / 16 below the guard.
- **8 s controller, hard validation (jitter x2, kicks up to 0.04 m/s, 3 cycles, 64 robots, seed 2000) and handoff.** Criterion set
  before the IMU results were known: ≥ 90 % of the sessions walk 3 cycles with the lean change < 3°.

  | Lean signal | walked | session passes |
  |---|---|---|
  | true pitch | 62 / 64 | 58 / 64 (90.6 %) |
  | gyro + accelerometer, complementary 1 s | 63 / 64 | 59 / 64 (92 %) |
  | accelerometer, 0.1 s low-pass (the robot's `lean_deg`) | 27 / 64 | 1 / 64 |

  So the package requires `LeanFilter`. Later searches must use `--imu comp`.
- **Gyro sign measured on 59 logged stages:** forward lean rate = −(gyr_corr · pitch_axis) (`tools/check_on_logs.py`).
- **Package for the robot side: [`handoff/slow_ctrl_8s/`](handoff/slow_ctrl_8s/README.md)** (user 2027-01-02: package it once the
  hard validation passes, then push). Sim only, not run on the robot.
- **Queued (13:50):** `chain2.sh` = 6 s and 4 s controllers, hard validation with `--imu comp`; `chain3.sh` = the 8 s controller again
  with a cost aimed at the unmet targets (`--strict`: sway, pre-check, smoothness) and `LeanFilter` in the loop, then a fit
  with the L toe pad 3 mm forward for the `3 R slide` gap.
- **Package pushed (48a862b); real run coming (13:48):** the user will have the robot side run the 8 s controller once and send the
  logs back. When they arrive: replay the logged commands in the sim, compare lean and foot pitch per stage (first `3 R slide`), refit, re-tune.
- **6 s and 4 s, normal conditions (14:24; 64 robots × 3 cycles, seed 1000, true pitch, no kicks, no harness, no guard):** all walk, but
  both miss the 90 % session criterion (lean change < 3° in every stage).

  | T per stage | walked | session passes | distance / cycle | acc-y high-pass | worst stages (share with p2p ≤ 2°) |
  |---|---|---|---|---|---|
  | 6 s | 64/64 | 55/64 (86 %) | −74 mm | 0.019 g | `3 L slide` 53 % |
  | 4 s | 64/64 | 50/64 (78 %) | −75 mm | 0.025 g | `2 L up` 30 %, `2 R up` 45 %, `3 L slide` 51 % |

  Queued: `chain4.sh`, both again with `--strict --imu comp`, then the hard validation.
- **6 s and 4 s, hard conditions (14:46; 64 robots × 3 cycles, seed 2000, jitter ×2, kicks 0.04 m/s, `LeanFilter`, no harness, no guard):**

  | T per stage | walked | session passes | distance / cycle | acc-y high-pass | pre-check L / R |
  |---|---|---|---|---|---|
  | 6 s | 64/64 | 58/64 (90.6 %) | −78 mm | 0.018 g | 92 / 95 % |
  | 4 s | 63/64 | 56/64 (87.5 %) | −80 mm | 0.024 g | 99 / 90 % |

  6 s is just above 90 % here but got 86 % under normal conditions: it sits at the limit, not a clear pass. 4 s misses in both.
- **Sway is a property of the robot and repeats every cycle (14:50, same hard runs):** rank correlation of the sway between cycles is
  0.5–0.6 in `2 R up`, 0.7–0.9 in `3 L slide`, `2 L up` and `3 R slide`. So it can be learned from cycle to cycle. Added an optional
  learned ankle feed-forward (`--learn`, off by default); paired test at 6 s, 6 cycles, same robots with and without, is running.
- **First real runs of the 8 s controller (robot side 56f0d9a, `firmware/V21_ROBOT_RESULTS.md`; no hands, guard on, 14:47–15:08):** 2 of 4 full cycles,
  both falls in `2 L up` (s 0.74 / 0.95). Replaying the logged commands on the old fits: 0/16 sim robots fall in any `2 L up`, lean RMS 1.4–4.3° there and
  5.4–6.0° in `3 R slide`: **the old fits were wrong there**. In the sim the L toe pad took no load at s 0.7.
- **Cause found (15:20; `tools/tip_margin.py`, `tools/kin_lean.py`, `tools/fb_sign.py`; geometry from encoders + gyro-filter lean):** when the robot tips
  forward its CoM is still 10–20 mm BEHIND the R front wheel, so it is not tipping over the front. It stands on two lines only 22 mm apart (L pad behind, R front
  wheel ahead), where the ankles set the lean: d lean/d ankle = −1.05 for L and +0.59 for R at s > 0.67. The feedback gives the same u to both ankles,
  sum −0.46: **positive feedback**, also in the first third of `3 R slide` (−0.43). It saturates at −3° and pushes the robot over.
- **Fix under test:** parameter `w_back`, the share of the feedback given to the foot with the rear contact (1 = as delivered). `chain5.sh`: refit on the real v21 runs,
  then w_back 1 … −1 on the refitted robots.
- **Cycle-to-cycle learning (6 s, gain 0.4, 64 robots × 6 cycles, old fits):** sway falls in `2 L up` (median 1.78 → 1.31°) and `3 R slide` (1.45 → 1.13°), but the spread
  grows in `2 R up` and one robot fell. Session passes 57/64 with and without. Not adopted.
- `chain3.sh` / `chain4.sh` stopped (own jobs): they were tuning on the wrong fits.
- **Gate for the next 8 s package, set before its results (15:25):** (a) the sim must first show the failure: the delivered controller on the refitted robots must
  fall in `2 L up` in a clear share of the runs (real: 2 of 4); (b) then the new controller, hard conditions (jitter ×2, kicks 0.04 m/s, `LeanFilter`,
  64 robots × 3 cycles, no guard): ≥ 90 % of the sessions walk 3 cycles with lean change < 3° in every stage. The user asked (15:23) for the package
  and the push as soon as it passes; if it does not pass, nothing is delivered.
- **R-up roll and L-slide jerk (user 15:25: fix both with the 8 s package).** From the encoders, the R toe foot ends `2 R up` about 1.0 mm above the floor level of the L
  foot (5/5 runs), so the body rolls right to put it down: side −1.3° (flat) → −3.5…−3.7°. `3 L slide` stands on the same R toe, with the same ~1 mm, and the side tilt swings between about 0
  and −5.6° there; that the short leg also causes the jerk is a hypothesis until the sim shows it.
  Added: knee zero errors and roll zero in the fit, roll and lean-rate rms in its cost (`runs/fit/v21_roll`; v21_nom stopped after gen 3); controller parameters
  `zR_up, zR_sl, zL_up, zL_sl` = toe foot lowered by so many mm at the end of that stage; roll in the optimiser cost.
- **Gate additions, set before the results (15:30):** (c) roll change in `2 R up`, median ≤ 1.5° in the sim, where the delivered controller must show ≥ 1.5° on the same robots;
  (d) lean-rate / acc roughness in `3 L slide` lower than the delivered controller's on the same robots.
- **Refit `v21_roll` (15:42; 15 real stages, 64 sets × 10 generations):** J 2.33 (held out 4.14), lean change RMS 1.16°, foot pitch 1.34°, side 0.72°, lean-rate rms 3.2 / real 2.9 °/s,
  `2 L up` / `2 R up` snap 2.1° @ s 0.67 / real 2.0° @ 0.69, false falls 0/13, real falls caught 1/2. R knee error −1.8° (≈ 0.7 mm short), off_R at its limit (−2.0°), battery y 37 mm
  near its limit (40): these two are not to be read as real values.
- **Gate (a) passed and the cause confirmed (15:51; delivered gains, refitted robots, 64 robots × 3 cycles, kicks 0.02 m/s, `LeanFilter`, no guard):**

  | share of the feedback for the rear foot | walked | no guard | falls | p2p `2 L up` / `3 L slide` | roll change `2 R up` |
  |---|---|---|---|---|---|
  | 1 (as delivered) | 42/64 | 42/64 | **21 in `2 L up`**, 1 in `3 R slide` | 1.9 / 1.5° | 2.1° |
  | 0.5 | 59/64 | 58/64 | 5 in `2 L up` | 1.6 / 1.7° | 2.2° |
  | 0 | 61/64 | 58/64 | 1 in `2 L up`, 2 in `3 R slide` | 1.5 / 2.1° | 2.1° |
  | −0.5 | 62/64 | 27/64 | 2 in the slides | 1.4 / 3.4° | 1.6° |
  | −1 | 52/64 | 5/64 | 12, none in `2 L up` | 1.4 / 4.5° | 1.1° |

  Negative helps `2 L up` and harms `3 L slide`, so the share is now separate for L rear (`w_back`) and R rear (`w_backR`).
- **8 s controller version 2, gate PASSED (17:13; `runs/opt/d1_T8`, `tools/gate_8s.py`; 64 robots × 3 cycles, seed 4000, jitter ×2, kicks 0.04 m/s, `LeanFilter`, no harness, no guard; both on the
  same robots):** (a) version 1 falls 23× in `2 L up`; (b) version 2 passes 58/64 sessions (90.6 %), version 1 39/64; (c) roll change `2 R up` 1.4° against 2.7°; (d) `3 L slide` lean rate
  1.9 against 2.3 °/s, acceleration 18 against 23 mg. Share of the feedback for the rear foot: L 0.16, R 0.51; R toe lowered 0.64 / 0.84 mm; kp 1.47, lean_ref −2.24°.
  Just above the limit in (b) and not run on the robot. Package `handoff/slow_ctrl_8s/` replaced by version 2 and pushed (user 15:23).
- **Next:** reboot by the user (driver mismatch); then real logs of version 2; then 6 s and 4 s again with the new fits. off_R and battery y sat at their limits in the fit: widen them.

---

# History copied from train/v20/README.md at creation (unchanged)

# train/v20 — the robot as built: sim calibration on the real slow-moonwalk logs, then a residual policy

- **Parent:** v18 (frozen 2026-12-30 at fb7493d). Copied without `runs/`. v19 (cad/v8 toe-gait foot) was frozen
  early on 2026-12-31 and is on hold.
- **Snapshot:** identical to v18 (cad/v7 r1 with the measured mass, 414.88 g, no battery; `firmware/measurements.yaml`
  unchanged since motor-test 1ab98e9).
- **Why (user, 2026-12-31):** train for the robot **as it is now**: split-axle wheels, cad/v7 r1 feet, sandpaper.
  The wheel redesign (`firmware/WHEEL_REDESIGN.md`) and any foot change are on hold; no cad version for this work.
  Target: the slow moonwalk the real robot runs (`firmware/RESIDUAL_POLICY_BRIEF.md`): toe 18°, hip height 174 mm,
  8 s per stage, firmware plan `build_mixed_plan(D=40, theta=18, H=174, n=20, toe_on_axle="both")`, host loop ~50 Hz.
  How this relates to the 8 s-cycle target of HANDBACK §0 is still open for the user.
- **Order (brief §4, user 2026-12-31 "start the replay calibration"):** (1) calibrate the sim by replaying the
  logged commands; (2) acceptance before any training; stop and report the measured gap if the sim cannot reproduce
  the logged failures; (3) only then a residual policy.
- **Data:** `firmware/bench/` at motor-test 31fc83f plus the raw CSVs the user transferred outside git on
  2026-12-31. `dataset_index.csv`: 754 runs, 766 listed files, none missing. Epoch A (joined axles, before
  2026-12-30 13:00): servo model only. Epoch B (split axles): servo, wheel and contact model.
- **No packages installed.**

## Status

| Step | Content | Status |
|---|---|---|
| 1a | Hung playback (`playback_hung/`) with the v18 servo model: sim vs real joint reading RMS ≤ 1°, p99 ≤ 2° per joint, effective lag 39–50 ms | **Partial.** 12/25 0.25× and 0.5× pass (RMS ≤ 0.89 / 0.67°, p99 ≤ 1.67 / 1.85°). 12/25 1× fails p99 on the ankles (2.99 / 2.11°). 12/30 0.25× (epoch B) fails: L knee RMS 1.34°, p99 3.25°. Real hips are slower in epoch B (lag 72 / 75 ms vs 58 / 51 ms), real knee offsets shifted by about 0.4°. Grid B1 (latency × dead band × Kp, 18 combinations) matches the lag but not the L knee offset |
| 1b | Floor replay of epoch B 18° stages: logged commands from the logged start pose; compare joints, foot world pitch, lean, gyro | Done (`tools/replay_floor.py`, `replay_score.py`, `replay_summary.py`; runs G1–G4). Results below |
| 1c | Split-axle wheel approximation (one wheel link per set: friction, one-way, compliance parameters) fitted on epoch B | Not started: step 1b already shows a gap upstream of the wheels |
| 2 | Acceptance: completed stages do not fall in the sim; failures 1 and 2 of the brief reproduced in most logged runs | **FAIL (G4, 2026-12-31)**: every setting falls in `3 L slide`, which the real robot completed in all 11 sessions that reached it. Stopped and reported, as the brief requires |
| 3 | Residual policy (ask before training) | — |

## Step 1b / 2 results (2026-12-31)

Conditions: Isaac Sim PhysX, dt 1 ms, 100 Hz; robot on the floor, no harness; v18 servo model (`grid_final.json` "v18")
with the per-env changes listed; wheel crr 0.02 with v18's ideal one-way clutches (the step 1c wheel model is not
fitted); logged commands (brief §3.3) from the logged start pose (`--init logged`); 3 s settle; no auto-reset.
Fell = |lean change since the stage start| > 8° (the host guard's abort level).

**Ankle play side (G1–G3, sessions 004320 and 014353, first 50 s).** The real flat foot reads about +2° foot pitch
from the encoders. With v18's free 2° ankle play the sim settles the play on the other side (−2°), leans 2° further
forward and falls in `2 R up` in every setting (G1, G2). Two changes get the sim through `2 R up` (G3): an ankle
encoder offset of 1–3° (true ankle = encoder − offset) or zero play. play 2 / offset 0 still falls; play 2 / offset 3
falls while settling in 014353.

**Full sessions (G4: 12 sessions × 8 settings; `runs/replay/G4_summary.md`).**

| Setting | real done, sim ok | real done, sim fell | real fail, sim fell | real fail, sim ok | lean Δ RMS median (°) | foot pitch RMS median (°) |
|---|---|---|---|---|---|---|
| play 2, offset 1 | 36 | 11 | 0 | 0 | 1.40 | 1.58 |
| play 2, offset 2 | 36 | 11 | 0 | 0 | 1.65 | 1.27 |
| play 0, offset 0 | 40 | 9 | 0 | 1 | 1.08 | 1.76 |
| play 0, offset 1 | 39 | 9 | 0 | 1 | 0.96 | 1.32 |
| play 0, offset 2 | 36 | 11 | 0 | 0 | 1.14 | 1.10 |
| play 0, offset 3 | 36 | 11 | 0 | 0 | 1.62 | 1.47 |
| play 2, offset 2, Kp × 0.6 | 36 | 11 | 0 | 0 | 1.57 | 1.30 |
| play 2, offset 2.5 | 36 | 11 | 0 | 0 | 1.74 | 1.42 |

- All "real done, sim fell" mismatches are in `3 L slide`, the first slide; stages after a sim fall are not compared.
  Failures 1 and 2 of the brief are not reproduced (fail-1: 0 of 1 logged; fail-2: none logged in these sessions).
- **Two fall modes, decided by the lean at the start of the slide.** Where the sim still leans 1.5–4.4° further
  forward than the real robot (offset ≤ 1), it tips forward over the R toe pad 1.4–3 s into the slide. Where the
  lean matches (play 0, offset 2–3: sim − real within ±1°), it falls backward 4–6 s into the slide.
- **Mechanism of the backward fall (session 004320, play 0 / offset 3).** In the first 4 s of the slide the plan
  plantarflexes the R (toe-raised) ankle by 3.4° while hip and knee stay put. Real robot: the R foot's encoder pitch
  goes −13 → −18° and the lean stays at −1.2°: the R foot rotates almost freely, so its toe pad carries little
  weight. Sim: the R toe pad carries 3.2–3.7 N of the 4.07 N weight and the L wheels 0–0.9 N, so the same command
  pushes the pelvis back 13 mm, the lean goes −0.1 → −4.5° and the robot falls backward.
- **At the support (flat L) ankle the load has the opposite sign.** End of `2 R up` (004320): real ankle 18.3° against
  a command of 19.9° (held back toward plantarflexion); sim (offset 1) 21.6° (pushed past the command toward
  dorsiflexion).
- So the sim splits the weight between the flat L foot and the R toe pad differently from the robot. Candidate
  causes, not separated yet:
  - an R-ankle encoder offset (only the L one is estimated, from the flat-foot reading);
  - ankle play larger than the fixed 2° of the sim and not repeatable. `snapshot/measurements.yaml` `play_deg`
    gives 3.5–4° per ankle before the insert fix, a 2.0–2.4° band after it, and centres that move ±1.5°, all
    after the encoders;
  - the toe-pad contact geometry and height;
  - the wheel model of step 1c.

  The CoM is not a candidate: the 2026-12-25 scale tests put the model CoM within 1.2 mm of the robot's, in the
  as-built configuration (no battery, buck module on the flat tray).
  The logged servo currents (`_current_unverified`, sign-magnitude raw counts) are uncalibrated and too noisy to
  measure the split.

---

# History copied from train/v18/README.md at creation (unchanged)

# train/v18 — cad/v7 r1 as built (measured mass, no battery): the moonwalk at 0.25× (8.0 s cycle)

- **Parent:** v17 (frozen 2026-12-15 at a9a5b6b). Copied without `runs/`. Snapshot rebuilt from cad/v7 (final,
  415.4 g; v17's snapshot was the 2026-11-15 import at 415.8 g) with the **measured mass** of the robot as built.
- **Why (user, 2026-12-25):** the real robot (cad/v7 r1, 6 × HD-1910, MANGO X4-RP2350B, GY-521 IMU) was brought up
  on the robot laptop (`firmware/HANDBACK.md`, branch `motor-test` 1ab98e9). Hung open-loop playback of the v17 table
  fails at 1× (p99 3.8–5.9°, 39–50 ms effective lag against 22–32 ms in the sim) and tracks at 0.25× (p99 1.5–2.7°).
- **No packages installed.**

## User decisions recorded here

1. **Target (user, 2026-12-25): the moonwalk at 0.25× speed — an 8.0 s cycle, same step geometry (≈ 65 mm of body
   travel per cycle, ≈ 8 mm/s backward).** The 2.0 s fast gait (`fast` in cad/v7 `gait.yaml`, train/v11–v17) is
   **postponed, not dropped**: it stays the long-term target of the root CLAUDE.md.
   - The 8 s gait is **planned again in v18** (train-side gait change); the v17 table is not simply slowed down.
   - At 8 s the accelerations are ~16× smaller, so the stability criterion (ZMP ≥ 1 cm inside the support polygon)
     is in practice **static**: CoM projection ≥ 1 cm inside the support polygon, fore-aft and lateral, over the
     whole cycle, **including the measured standing lean of ~3.4° backward** (HANDBACK §3.3). If 1 cm cannot be
     reached, the measured reason is reported instead of forcing it.
2. **Power (user, 2026-12-25, provisional): bench PSU → buck module at 4.8 V, no battery.** Mass = measured
   (414.9 g, no 37 g battery). **If a battery comes back, the step-3 servo measurements and the policy must be
   redone** (mass, CoM, servo speed / torque / Kp all change with it).
3. **Mass (user, 2026-12-26): snapshot override, not a new cad version.** An exception to the root CLAUDE.md rule
   that part masses belong to `cad/`: the robot as built is cad/v7 r1 geometry, and cad/v8 is to carry the mechanical
   fixes of HANDBACK §4.1, which are not designed yet. The next cad version must write these masses back.
4. **Wheels:** the real wheels do not roll yet (rolling resistance > 0.12, HANDBACK §3.7, a mechanical fault to fix).
   v18 keeps the **design value 0.02** (robustness ±50 %). **Open item** until the wheels are repaired and re-measured.
5. The earlier local cad/v8 (BMI270 tray, never committed) was deleted by the user on 2026-12-26.

## Snapshot (stage 0, 2026-12-26)

- USD: cad/v7 final imported fresh, `train/assets/build/20261226-000900_r1_415.4g` (`import_urdf.py --cad v7
  --variant r1`, `postprocess_usd.py`, `check_model.py`: ALL PASS), copied to
  `snapshot/usd/20261226-000900_r1_measured_414.9g` and changed there by `tools/make_snapshot.py`:
  - base_link: the cad/v7 electronics placeholders (battery 37 g, controller 30 g, mount 6 g, modelled as cad/v7
    `parts/base.py` does) are removed and the weighed parts added (controller 35.17 g, mount 11.08 g, buck module
    22.52 g at tray (+18, 0), IMU GY-521 2.38 g at (−12.8, 0); heights estimated): base_link 172.68 → 171.22 g,
    CoM (0.00, 0.03, 32.29) → (+2.19, 0.03, 32.63) mm, inertia tensor recomputed (principal axes)
  - every other mass ×1.00391 (weighed "rest of the robot" 343.72 g vs the model's 342.39 g), CoM unchanged
  - `base_link_battery` collision box disabled (no battery fitted)
  - total **414.88 g** (measured 414.87 g = 420.53 g weighed − 8.04 g old BMI270 + 2.38 g GY-521)
  - provenance: `MASS_OVERRIDE.yaml` in the USD folder, `snapshot/measurements.yaml` (copy of
    `firmware/measurements.yaml`), `mass_override:` in `snapshot/robot_r1.yaml`
- `check_model.py` on the overridden USD: 5 / 6 PASS; **check 1 (mass = cad/v7 `model_report.md`) FAILS by design**
  (414.88 vs 415.4 g). It is replaced by `tools/check_mass.py` (new):

  | Check (Isaac Sim PhysX dt 1 ms, 1 env, in the air) | Sim | Measured | Result |
  |---|---|---|---|
  | Total mass | 414.88 g | 414.87 g | PASS |
  | Zero pose, lean +0.65° (scale front share) | 0.584 | 0.609 | CoM y −0.73 mm, PASS (≤ 1.2 mm) |
  | Stand pose, lean −3.4° (scale front share) | 0.286 (0.491 without the lean) | 0.271 | CoM y +0.43 mm, PASS |

  The lean is applied as a rotation of everything above the feet about the ankle axes (the play is at the ankle,
  HANDBACK §3.6). Without it the stand-pose share would be 0.491 (CoM 14.2 mm ahead of the rear axle instead of 8.3).
- `lib/env_cfg.py` electronics randomization re-centred: 71.15 g → ±35.6 g, ±4.16 mm.
- `gait_r1.yaml` is still the cad/v7 fast gait (2.0 s); the 8 s gait is planned in stage 2.

## Plan (user 2026-12-26: stage 0 approved; each stage has a pass criterion, stop and report if it cannot pass)

| Stage | Content | Status |
|---|---|---|
| 0 | v18 folder, snapshot, mass override, README / VERSION | done 2026-12-26 |
| 1 | servo model v18 (latency 9–15 ms, Kp hip 3.2 / knee 2.3 / ankle 2.3 randomised 2.0–4.0, encoder-visible stop-short dead band, ~2° ankle play after the encoder, host-loop timing, qd from filtered position differences); validation: effective-lag metric calibrated on the real 1× log (39–50 ms) and the v17 log (22–32 ms), then hung sim playback of the v17 table must reproduce the real lag within ±5 ms per joint | done 2026-12-26: 15 / 18 within ±5 ms, max 7 ms; Kp fit 6–10 (conflict, see below) |
| 2 | 8 s static gait plan (65 mm per cycle, lean −3.4° ± 1.5°, worse of toe-pad / front-axle support, ankle ≤ 28°): static margin ≥ 10 mm, or report the measured reason | done: 11.1 mm nominal, 8.5 mm worst; 10 mm not reachable robustly (reason below) |
| 3 | rule-based 8 s controller in sim, 60 s acceptance | done: 60 s, no fall, all criteria but static margin (min 4.5 mm, p5 7.0) and pelvis pitch (+4.2°); reason below |
| 4 | PPO residual only if stage 3 fails (ask before training) | not started (margin limit is geometric, see below) |
| 5 | acceptance + robustness, plots, MP4 | done: 64 / 64 randomised envs stand 60 s; plots, MP4 |
| 6 | hand-off export (`firmware/handoff/data/`, same format as v17) + HANDOFF.md | done: replay 2.1e-5°, HANDOFF.md rewritten |

## Stage 1 — servo model v18 (2026-12-26)

**Model** (`lib/servo_model.py`, parameters `snapshot/servo_measured.yaml`, merged into `robot()` by
`lib/snapshot.py`; `--servo-model v17` / `MOONWALK_SERVO_MODEL=v17` gives the old model): command latency →
encoder = θ_m quantised to 0.088° → **stop-short dead band** on the encoder error (half-width per joint) → Kp / Kd
→ linear torque-speed clip (0.88 N·m, 7.64 rad/s) → **play after the encoder** (ankles 2.0° full width: θ_m is a
massless state clamped to q ± play/2 that transmits torque only on the pushing side and moves at the free speed
inside the play). `encoder_pos` is what the real servo reports; every v18 controller feeds back the encoder
(`run_gait.py --meas encoder`, default).

| Joint | Kp (N·m/rad) | stop-short half band | play after encoder |
|---|---|---|---|
| L hip / R hip | 7 / 8 | 0.5° / 0.5° | — |
| L knee / R knee | 7 / 6 | 1.2° / 0.7° | — |
| L ankle / R ankle | 9 / 10 | 1.5° / 0.7° | 2.0° / 2.0° |

Kd 0.12 N·m·s/rad, armature 0.001 kg·m², latency 10 ms (randomised 9–15 ms per reset), no extra friction.

**How it was fitted** (`tools/servo_fit.py`, `servo_score.py`, `servo_pick.py`, `lib/lag_metric.py`; Isaac Sim
PhysX dt 1 ms, fixed base, robot hung, one env per grid entry):
- Effective-lag metric (target shift minimising rms, whole 10 ms ticks + parabola): reproduces the real 1× log
  exactly (41/42/50/39/39/40 ms, order L hip, L knee, L ankle, R hip, R knee, R ankle) and the v17 sim log
  (32/25/28/32/22/28 ms). The real lag **grows as the gait slows** (0.5×: 48/47/69/44/42/45; 0.25×:
  58/62/103/51/48/56 ms): the signature of a dead band, which a plain PD with latency cannot produce.
- Bench step responses (+200 counts) are speed-limited and ambiguous (any Kp ≥ 4 fits within 0.3–1.3° rms); the
  model was picked on the hung playback of the real `gait.csv` targets at 1×, 0.5× and 0.25× (grids pbA–pbE),
  per joint, cost = max |Δlag| + 5 · max |Δp99| over the three speeds.

**Validation** (full-length hung playback of the real gait.csv targets, steady part t ≥ 8 s, latency 10 ms):

| Speed | real lag (ms) | v18 lag (ms) | Δ v18 − real | v17 model Δ |
|---|---|---|---|---|
| 1× | 41/42/50/39/39/40 | 41/45/48/38/42/38 | −1/+4/−1/−1/+3/−3 | −13/−16/−22/−12/−13/−13 |
| 0.5× | 48/47/69/44/42/45 | 46/53/62/44/46/42 | −2/**+6**/**−7**/0/+4/−3 | −20/−22/−38/−16/−18/−15 |
| 0.25× | 58/62/103/51/48/56 | 56/56/99/52/45/59 | −2/**−6**/−4/+1/−3/+3 | −31/−35/−71/−24/−21/−24 |

Error p99 v18 vs real: 1× within 0.8° (ankles 6.1–6.6 vs 5.8–5.9°), 0.25× within 0.4°. **15 of 18 within ±5 ms;**
the L knee (0.5×, 0.25×) and L ankle (0.5×) miss by 1–2 ms. The v17 model is 12–71 ms too fast, worst at slow speed.

**Standing lean** (`tools/lean_test.py`, 6 envs on the floor, zero pose → cad/v7 stand pose, 5 s hold): with the
2° ankle play the sim leans **−3.61°** (real −3.1 … −3.7°); without play −2.0°; Kp × 0.4 with play −4.65°.

**Open conflicts (report, not resolved):**
- The playback fit needs Kp 6–10 N·m/rad; the static sag on the real robot implies 2.3–3.2. A low-Kp model
  (Kp 2.3–4, Kd 0.03–0.06, grid pbE) fits the hips at every speed but not the knees at 0.25× nor the ankles (p99
  +1.6°). Robustness (stage 5) therefore randomises Kp down to 0.4× the fitted values.
- A Coulomb-friction model at the servo output (Dahl, `fric_nm`) fits playback as well as the dead band but locks
  after overshoot in the step test; kept in the code, off.
- PhysX joint friction acts as an absolute torque (~0.75–1 × μ N·m, `tools/test_joint_friction.py`), not a
  coefficient: not used.

## Stage 2 — 8 s static gait plan (2026-12-26)

`tools/plan_slow.py` (static model `lib/static_model.py` from the snapshot USD link masses / CoMs, matches the
PhysX scale front shares 0.583 / 0.286 / 0.492; planner `lib/slow_plan.py`; reference `lib/slow_gait.py`):
half cycle = rise 0.6 s (rear foot rocks onto its toe, 11°) → slide 2.5 s (front foot rolls back 65 mm, pelvis
moves back) → lower 0.5 s → flat 0.4 s (both feet flat); H 174 mm; samples every 0.02 s; the pelvis path is a
periodic minimum-acceleration QP inside the margin-feasible band; support = the worse of the toe pad and the front
axle (HANDBACK §3.10); ankle ≤ 28° (soft limit, 2° headroom). Peak joint speed 36°/s, ankle max 23.6°.

| Plan | lean assumed | min margin nominal | worst of lean ±1.5° | where |
|---|---|---|---|---|
| `slow8` | −3.4° | 10.9 mm | 8.4 mm | rise / early slide |
| `slow8z` (used from stage 3) | 0° | 11.1 mm | 8.5 mm | rise / early slide |

**Result: the 10 mm criterion cannot be met robustly.** The best achievable bottleneck over lean ±1.5° is 8.9 mm.
Reason (geometry): while the rear foot rises onto its toe and early in the slide the support is one foot's wheel
line plus the other foot's toe pad / front axle, 30–35 mm apart; the CoM must sit inside that band and the band
moves by ±2.2 mm per degree of lean. New stand pose (`gait_r1.yaml` `standing`, H 174, pelvis y −5 mm, both feet
flat): 11.9 mm at −3.4°, 9.3 mm at −4.9°, 10.1 mm at +0.65°.

The lean assumption was later dropped (stage 3): the measured lean depends on which way each joint's dead band
and play fall, which the controller now compensates, so `slow8z` plans for lean 0 ± 1.5°.

## Stage 3 — rule-based 8 s controller (2026-12-26)

All runs: `tools/run_gait.py --gait <plan>`, 1 env, no harness, no viewer, Isaac Sim PhysX dt 1 ms, control 100 Hz,
v18 servo model, **encoder feedback**, latency random 9–15 ms per reset unless stated, 60 s after the 2 s start-up.

**Why the v17 rules fall with the measured servos:**
- `flatloop` (s3a): the −w·ψ term follows the tilt through the ground (positive feedback, train/CLAUDE.md hard
  rule 13): pelvis pitch 0.7° → 34° in 1 s, fell backward in the start-up.
- `hipknee` (s3b, the v17 export rule): fell forward in the first slide (gait time 2.0 s). The dead band leaves
  each joint 1.5–2° off its target (L knee +1.5°, L ankle +2.0°), the whole robot pitched **3° forward** (the lean
  test, approached from the zero pose, leaned 3.6° back: the sign follows the last approach / load direction),
  the CoM sat 13–15 mm ahead of the plan and the margin went from the planned 11 mm to 0.

**New mode `shankloop`** (`lib/controller.py`, see its docstring): hip / knee target = plan + Ie with
Ie' = k_enc (plan − encoder) (dead-band compensation); flat-foot ankle target = φ − hk_plan + S with
S' = k_shank w (s_meas − s_plan), s = ψ + hip − knee = the shank's world pitch from the IMU and the hip / knee
encoders (a ground-held flat foot has ankle = −s, so this sees the ankle play the encoder cannot; sign: body tips
forward → ankle plantarflexes); toe foot: `hipknee` rule + sag_ff, optionally the same encoder integrator
(`--ankle-enc`). `validate.py` was adapted to the slow gait's stages and reports the margin per stage.

| Run | Plan | Variant | 60 s | slide mm (L/R) | margin min: rise / slide / lower / flat (mm) | p5 | pelvis pitch | support slip fwd |
|---|---|---|---|---|---|---|---|---|
| s3c | slow8z | k_enc 3, k_shank 3, limit 4° | ✔ | 66 / 57 | 8.6 / 2.5 / **0.3** / 16.8 | 4.0 | −3.1…+4.2° | 11.1 ✘ |
| s3d | slow8z | shank loop off (k_shank 0) | ✔ | 62 / 63 | 9.9 / 2.1 / 18.5 / 16.3 | 5.7 | −2.2…+3.1° | 3.2 |
| s3e | slow8z | limit 1.5° | ✔ | 67 / 55 | 8.7 / 2.2 / 4.3 / 16.2 | 6.4 | −3.3…+3.9° | 9.4 ✘ |
| s3f | slow8z | k_shank 1, limit 2° | ✔ | 66 / 65 | 10.1 / 5.4 / 20.4 / 17.8 | 6.4 | −2.4…+4.0° | 4.8 |
| s3g | slow8z | limit 2°, sag_ff −1.5° | ✔ | 68 / 56 | 8.6 / 2.6 / 3.6 / 17.0 | 5.3 | −3.2…+4.3° | 11.4 ✘ |
| **s3h** | slow8z | **s3f + toe-ankle encoder integrator** | ✔ | 68 / 69 | **10.8 / 5.5 / 19.4 / 17.8** | 6.9 | −2.3…+4.2° | 3.0 |
| s3i | slow8z | s3f + load window 6–10°, sag_ff −1° | ✔ | 69 / 66 | 10.3 / 5.8 / 20.0 / 17.9 | 6.7 | −2.3…+4.1° | 4.0 |
| s3j | slow8z | s3h + s3i | ✔ | 68 / 69 | −2.8 / −5.8 / 18.8 / 17.3 (brief, at the rise → slide switch) | 7.1 | −2.8…+4.6° | 2.5 |
| s3k | slow8z_t13 (toe 13°) | s3h | ✔ | 71 / 71 | 1.2 / −0.7 / 0.6 / 18.4 | 7.8 | −3.2…+4.5° | 1.2 |
| s3l | slow8z_t13 | s3j | ✔ | 69 / 68 | 5.5 / 4.7 / 17.7 / 18.0 | 7.8 | −2.7…+4.6° | 3.7 |
| s3m | slow8z_t14 (toe 14°) | s3h | fell 13.5 s | | | | | |
| s3n | slow8z | s3h + shank loop on the toe ankle (±1.5°) | ✔ | 63 / 66 | 10.2 / 1.9 / 18.7 / 16.8 | 6.0 | −2.1…+5.0° | 4.9 |

Margins: validate.py rule (collision-primitive bottoms within 0.5 mm of the floor and loaded, CoM projection, along
the Y / X lines through it), steady halves only. Plans: `slow8z_t13` / `_t14` nominal 9.3 mm, worst of lean ±1.5°
7.0 mm.

**Chosen: s3h settings** (`--gait slow8z --ankle-mode shankloop --k-enc 3 --k-shank 1 --shank-limit 2 --ankle-enc`,
sag_ff −0.6°, load window 10–14°). The hip / knee encoder integrator is what stops the falls (s3d without the shank
loop also stands); the slow shank loop adds margin; a fast or wide one (s3c, s3e, s3g) winds up late in the slide
and tips the loaded slider about its front axle instead of tilting the shank.

**Final acceptance run** (`runs/gait/wheel_20261226-035732_final`, s3h settings, latency **10 ms fixed**, the
hand-off export run; `acceptance.md`, `cycle_*.png`, `trajectory.png` in that folder):

| Metric | Measured | Criterion | |
|---|---|---|---|
| Standing time | 60 s, no fall | 60 s | ✔ |
| Distance per slide | 68.3 mm (67.6–69.2) over 12 slides; 583 mm in 60 s | > 90 % of 65 mm | ✔ |
| Left-right symmetry | slide L 68.1 / R 68.6 mm (0.7 %) | < 10 % | ✔ |
| Support foot slip | forward 3.6, backward 3.4 mm | < 6.5 mm | ✔ |
| **Static margin** | **min 4.5 mm fore-aft (back edge), 8.6 lateral; p5 7.0 / 10.4; by stage: rise 10.5, slide 5.5 (at 1.08 s), lower 19.4, flat 17.5; any margin < 10 mm for 27.6 % of the cycle** | ≥ 10 mm | ✘ |
| Sole plate | never within 0.5 mm (lowest 1.71 mm) | 0 % | ✔ |
| Sliding sole parallel | p99 0.00°, both axles down 100 % | p99 < 1.5°, > 95 % | ✔ |
| **Body posture** | mean lean −0.8°; **pelvis pitch −2.2 … +4.2°** | ≤ 4°, ±3° | ✘ |
| Zone switching | 0.0 % wrong | < 5 % | ✔ |
| Joint tracking (vs the command) | max 3.96°, p99 2.43° | < 5° | ✔ |
| Torque | rms ≤ 0.038, p99 ≤ 0.130 N·m, 0 % saturated | 0.216 / 0.62 / 2 % | ✔ |
| Joint speed | p99 max 57°/s | < 307°/s | ✔ |
| Trajectory | lateral end −18.7 mm after 583 mm (−32 mm/m), heading −1.9° | reported | |

**The two failures and their measured reason.** Early in each slide (cycle 0.8–1.5 s and 4.8–5.5 s) the toe-raised
support foot (planned 11°, switch-over angle 10°) drops from its toe pad onto its front wheels (the ankle play of
~1° after the encoder plus residual hip / knee error), the wheels roll back freely, the pelvis pitches up to
+4.2° and the CoM moves ~10 mm back toward the support foot's axle line: back margin 5.5 mm. The plan itself only
reaches 11.1 mm nominal / 8.5 mm worst over lean ±1.5° there (stage 2). A steeper toe (13–14°) keeps the pad on
the floor but lowers the planned margin to 9.3 / 7.0 mm and did not raise the measured minimum (s3k, s3l; 14° fell);
a toe-ankle shank loop made it worse (s3n). Not forced further: the 1 cm static criterion is a geometric limit of
cad/v7 r1's feet at this step length (wheel line and toe pad 30–35 mm apart), plus the ~1° of invisible ankle play.
Options for the user: accept ~5 mm (p5 7 mm) for the first real-robot trials; shorten the step (less pelvis travel
per slide); or a cad change (longer toe pad / wheel base, less ankle play: HANDBACK §4.1).

`q_plan` in run_gait traces is the command sent (integrators included); v18 traces from 2026-12-26 04:00 on also
log `q_ik`, the pure kinematic plan, and validate.py measures tracking against it when present.

## Stage 4 — PPO: not started

Stage 3 survives every condition tried, and the remaining shortfall (static margin 4.5–5.5 mm vs 10) is mostly a
plan-level limit (8.5 mm worst case before any servo error). A residual policy can only move the joints, not widen
the support band, so it was not started (the plan asks before any long training).

## Stage 5 — robustness (2026-12-26)

`tools/robustness.py` updated for v18 (SlowGait plan, encoder feedback, shankloop, v18 servo randomisation; the
v17 "backlash 0–1°" draw no longer replaces the measured dead band).

| Run | Conditions | Standing 60 s | Backward (alive) |
|---|---|---|---|
| `wheel_nominal_4env_*` | 4 identical nominal envs (hard rule 3) | 4 / 4 | 582.3 mm mean (single env s3h: 586.1 mm, −0.7 %) |
| `wheel_random_64env_20261226-034344` | 64 envs: friction ×0.7–1.3, mass ×0.85–1.15, electronics ±50 % / ±1 cm, latency 9–20 ms, Kp ×0.4–1.2 per joint, dead band ×0.5–1.5, ankle play 1.5–2.5°, torque / speed derating ×0.8–1.0, rolling resistance ×0.5–1.5 | **64 / 64 (100 %)** ✔ | 535 mm mean, 236–731 mm |

All with s3h settings, no harness, no viewer, Isaac Sim PhysX dt 1 ms, 100 Hz. The spread of the backward
distance (236–731 mm against 488 mm planned for 7.5 cycles) is large: the slide distance depends on how the wheels
and the toe pad share the load; not a pass criterion, reported.

## Stage 6 — hand-off export (2026-12-26)

`tools/run_gait.py --gait slow8z --ankle-mode shankloop --k-shank 1 --shank-limit 2 --ankle-enc --latency-ms 10
--seconds 60 --export ../../firmware/handoff/data` (run `wheel_20261226-*_final2`, identical to `_final`: 582.69 mm,
no fall) writes the v17 file set: `targets_100hz.csv` (62 s), `reference_log.npz` (encoder q, the pitch / gravity /
rates the controller saw before each step), `ref_table.npz` (7000 ticks, periodic from tick 1000 with 800),
`params.json` (`mode: shankloop` + gains), `actor.npz` (zeros of the v17 shapes; the gate never opens).
`handoff/moonwalk_ref.py` (copied to `firmware/handoff/reference/`) keeps the v17 `Moonwalk.step()` call and adds the
shankloop rule; replay max |numpy − sim| = 3.65e-7 rad (2.1e-5°). `firmware/handoff/HANDOFF.md` rewritten for v18
(the stale local BMI270 edit is gone; the IMU is now the GY-521). The v17 files `q1_model_14675.pt` /
`q1_run_config.json` were left in `data/` and marked unused.

Bug found and fixed while exporting: the first export logged `pitch` after `env.step` (Isaac Lab's root quaternion
is a live view), one tick late: replay 0.08° off on the ankles. Fixed (`pre` capture before the step); `qd`, `grav`,
`angvel` likewise.

MP4 (train/CLAUDE.md rule 6): `runs/gait/wheel_20261226-035732_final_mp4/walk_wheel.mp4` (`run_gait.py --mp4
--seconds 20`, s3h settings, latency 10 ms, side camera 1920×1080, 50 fps, H.264, real time, 22 s). `run_gait.py`
gained `--mp4 / --res / --fps` (same encoder path as play_rl.py).

---

# Inherited from v17 (unchanged below unless stated above)

# train/v17 — cad/v7 r1: less pelvis sway, a gait closer to example.mp4

- **Parent:** v16 (frozen 2026-11-17 at ad81ece). Copied without `runs/`; same snapshot (cad/v7, r1 415.8 g, USD
  `20261115-141007_r1_415.8g`, check_model ALL PASS). Start policy: v13's final r1 policy (`model_12178.pt` +
  `config.json`, v16's accepted result) in `runs/init/r1/`.
- **Why (user, 2026-11-17):** keep optimizing the training on the current cad/v7: smaller pelvis sway, and a walk
  that looks as close as possible to `example.mp4` (repository root; the same clip as v13's `example-video.mp4`: 96
  frames, 23.98 fps, so v13's keypoints `runs/analysis/human/` of train/v13 are reused as data).
- **No packages installed.**

## What v17 changes

| File | Change |
|---|---|
| `tools/pelvis_sway.py` (new) | pelvis sway metrics of a run: roll / pitch / yaw std, per-cycle peak-to-peak and rate RMS, height bob, lateral sway, backward-speed CoV, acceleration RMS (steady part, t ≥ 8 s). Checks its quaternion pitch against the trace's `pitch` column (which is in **rad**, measured) |
| `lib/rl_env.py` `RewardCfg` | three sway terms, each a deviation from a slow EMA of the same signal: `w_bob` (pelvis height − EMA 2 s, scale 1.5 mm), `w_posc` (pelvis pitch − EMA 2 s, scale 0.6°), `w_vjit` (backward speed 50 ms − 150 ms EMA, scale 5 mm/s); 0 = off (v16). Steady-state RMS of each logged as `metric/steady_*_rms` |
| `tools/train_rl.py` | `--w-bob`, `--w-posc`, `--w-vjit` |
| `lib/snapshot.py`, `tools/make_snapshot.py` | version strings |

## Baseline: pelvis sway of the v13 policy on cad/v7 (v16 run `baseL7`, 60 s, 1 env, nominal, latency 7 ms, t ≥ 8 s)

| | Robot (v13 policy) | Human (`example.mp4`, scaled to r1's 152 mm leg) |
|---|---|---|
| Pelvis pitch: std / per-cycle p2p / rate RMS | 0.53° / 2.0° / 4.0°/s; spectrum 0.5 Hz (left and right halves pitch differently) + 1 Hz | trunk lean range 5–7° per slide |
| Pelvis roll p2p | 0.1° | — |
| Height bob per cycle | 4.2 mm: the pelvis drops ~2.5 mm at every role swap | 6–11 mm per slide (0.04–0.07 leg) |
| Backward speed CoV | 0.24; 35 % of the variance above 2.5 Hz (jitter), surge to 60–70 mm/s at each swap | 0.49 (one smooth surge per slide) |

The planned S2Th4 path is smooth (planned pelvis speed CoV 0.08, acceleration ≤ 0.24 m/s²; cad/v7 tempo plan), so
the sway comes from the swap dynamics and tracking, not from the plan. By amplitude the robot already sways less than
the human; what looks like "sway" is the rocking at the swaps, the 0.5 Hz left/right pitch difference and the jitter.

Style gap to the video (`tools/style_features.py`, v16 baseL7, 54 slides): slide duty 0.85 (human ≈ 1.0); slide
travel 0.50 leg (1.22); slider speed uneven (0.9× the mean early in the slide, 1.6× late; human ≈ even after the
first 10 %); support knee 47° throughout (human 28 → 47°); slider knee 40 → 26° (human 10–30°); heel lift 17° (35°,
cad: the 18° toe pad). Without cad changes the slider speed profile is the feature training can move (`w_vslide`, v14);
a higher hip (tempo plan S2Th2, straighter knees) plans a less smooth pelvis (speed CoV 0.27) and conflicts with the
sway goal, so it is not used.

## Training (r1; from v13 `model_12178.pt`; 2048 randomized envs, 1500 iterations, S2Th4 65 mm 2.0 s, pelvis shift 6, zmp_c w_margin 50, w_sym 10, w_lean 2, lean_free 9, w_pitch 1, w_lateral 3; = v16 A13 + the v17 terms)

| Run | Change | Result (60 s, 1 env, nominal, fixed latency 5–10 ms) |
|---|---|---|
| (v13 policy, baseline) | — | ZMP min 10.6–11.3 mm ✔; SWAY 2.62–2.64, pitch p2p 2.0°, z bob 4.1 mm, speed CoV 0.24–0.25 (5 / 10 ms) |
| `S1` | w_bob 1, w_posc 1, w_vjit 1 | ZMP min 8.4 / 9.8 / 10.0 / 9.8 / 9.5 / 8.9 mm ✘ (5…10 ms); SWAY 1.93–2.12, pitch p2p 0.85–0.98°, z bob 3.2 mm, CoV 0.13–0.15 |
| `S2` | w_bob 2, w_posc 2, w_vjit 2 | ZMP min 9.5 / 9.3 / 10.0 / 8.8 / 8.4 / 9.8 mm ✘; SWAY 1.75–1.94, pitch p2p 0.88–0.97°, z bob 2.9 mm, CoV 0.11–0.14 |
| `SV` | S1 + w_vslide 1 (slider speed on the plan's trapezoid, toward the video) | ZMP min 9.9 / 9.6 / 9.8 / 10.2 / 7.7 / 7.5 mm ✘; SWAY 1.92–2.07, pitch p2p 0.96–1.08°, z bob 3.3 mm, duty 0.86, speed 40 mm/s |
| `M2a` | from S2, 800 it, w_margin 50, margin_min 14 mm (new `--margin-min`) | ZMP min 9.6 / 9.2 / 9.1 / 9.5 / 8.0 / 8.7 ✘; SWAY 1.78–2.02, pitch p2p 0.67–0.75° |
| `M2b` | from S2, 800 it, w_margin 100, margin_min 13 mm | ZMP min 9.8 / 9.6 / 10.1 / 10.2 / 9.2 / 8.6 ✘; SWAY 1.85–2.23 (lateral drift up to 51 mm/m) |
| `M1a` | from S1, 800 it, w_margin 50, margin_min 14 mm | ZMP min 10.3 / 10.0 / 10.5 / 8.5 / 8.4 / 8.8 ✘; SWAY 2.11–2.45 |
| `N1` | from v13, 1500 it, w_bob 2, w_posc 2, **w_vjit 0** | ZMP min 9.7 / 9.6 / 10.6 / 10.6 / 10.7 / 10.5 ✘; SWAY 1.69–1.98, pitch p2p 0.63–0.74°, z bob 2.45 mm, CoV 0.22–0.24 |
| `N2` | from S2, 800 it, w_bob 2, w_posc 2, w_vjit 0 | ZMP min 9.8 / 9.8 / 10.2 / 10.1 / 10.7 / 10.4 ✘; SWAY 1.88–2.05, pitch p2p 0.54–0.63°, z bob 2.75 mm |
| `N3` | from v13, 1500 it, w_bob 1, w_posc 3, w_vjit 0 | ZMP min 10.0 / **9.6** / 11.0 / 11.0 / 10.9 / 10.3 (✘ at 6 ms only: 7 dips, all at the 1.96 s swap); SWAY 1.86–2.13, pitch p2p 0.61–0.66°, z bob 3.06 mm |
| `P1` | from N3, 600 it, w_margin 100 | ZMP min 9.9 / 9.9 / 11.0 / 11.0 / 11.1 / 11.1 ✘; SWAY 2.26–2.59 (lateral sway 2.2–3.8 mm, drift up to 96) |
| `P2` | from N3, 600 it, margin_min 13, seed 7 | ZMP min **9.97** / 10.1 / 11.1 / 10.9 / 11.0 / 11.1 (✘ at 5 ms by one 10 ms sample); SWAY 2.16–2.33, pitch p2p 0.69–0.87°, z bob 3.3 mm |
| `P3` | from v13, 1500 it, w_bob 1, w_posc 2, w_vjit 0 | ZMP min 9.6 / 9.6 / 10.7 / 10.7 / 10.5 / 10.5 ✘; SWAY 2.09–2.41 |

| `Q1` | from P2, 400 it, w_margin 100, margin_min 13, w_posc 3, w_bob 1, w_vjit 0, seed 11 | **ZMP min 10.02 / 11.17 / 11.10 / 10.87 / 11.35 / 11.17 mm ✔** (no sample < 10); SWAY 2.27–2.65, pitch p2p 0.70–0.89°, z bob 3.33 mm, CoV 0.28–0.29; lateral drift 38–83 mm/m (v13: 2–30) |
| `Q2` | from N3, 600 it, margin_min 13, seed 11 | ZMP min 9.63 / 9.68 / 10.81 / 10.79 / 10.90 / 10.74 ✘; pitch p2p 0.58–0.72° |
| `Q3` | from P2, 400 it, margin_min 14, w_posc 2, seed 13 | ZMP min 9.94 / 10.07 / 10.95 / 11.09 / 11.11 / 11.11 ✘ (one sample at 5 ms) |

After four rounds (12 runs, before Q1) no policy holds ZMP >= 10 mm at every latency 5–10 ms; the closest are P2 (9.97 mm at 5 ms,
one sample) and N3 (9.6 mm at 6 ms, 7 dips at the 1.96 s swap). Every run that reduces the pitch rocking loses
0.5–1.5 mm of ZMP margin just before a swap.

Baseline (v13 policy) with the v17 tools, 5–10 ms: ZMP min 10.6 / 11.4 / 11.4 / 11.3 / 11.2 / 11.3 mm; SWAY 2.62–2.81,
pitch p2p 1.98–2.06°, z bob 4.12–4.17 mm, speed CoV 0.24–0.25.

Why the margin fails (zmp_margin.csv of fS2L8 / fM1aL9 vs baseL5): every dip below 10 mm is just before a swap
(half-cycle phase 0.88–0.96). There the static (CoM) back margin is the same for all policies (8.2–9.4 mm), but the
v13 policy's ZMP sits 2–3 mm further inside (11.7 / 10.6 mm): its backward speed surge at the swap is a backward
acceleration, which moves the ZMP toward +Y, away from the back edge. The speed-jitter term flattens that surge, so
the third round drops it and keeps only the height and pitch terms.

All three first-round runs cut the sway by 25–33 % and halve the pitch rocking, but each loses ZMP margin (min < 10 mm
at some latency), so the second round trades a little reward toward the margin.

Reward check (hard rule 10, 64 envs, steps 8–14 s, zero / random residual): bob −0.09 / −0.19, posc −1.73 / −0.53,
vjit −2.25 / −0.48, vslide −0.58 / −0.24: every term differs between the two.

## Hand-off export (2026-12-15)

The robot is assembled; the computer that drives the servos has no Isaac Sim. `tools/export_handoff.py` (new) runs Q1 once
(70 s = 2 s start-up + 68 s gait, 1 env, nominal, latency 7 ms fixed, no observation noise, Isaac Sim PhysX dt 1 ms: no
fall, 2778 mm backward) and writes to `firmware/handoff/data/`:

- `ref_table.npz`: the rule-based reference per 100 Hz tick (`lib/ref_table.py`); exactly periodic from tick 800 (8 s) with
  200 ticks (2.0 s), so a port can wrap the tick and walk indefinitely
- `params.json`: preview 2 ticks, residual gate 4.2–5.0 s, action scale 4°, joint limits, sag feedforward −0.6°,
  `flat_ground` (ki = 0, no pelvis term), standing pose, observation layout, normalizer `(x − mean) / (std + 0.01)`
- `actor.npz`: actor weights (35 → 256 → 128 → 64 → 6, ELU) and the observation normalizer; `q1_model_14675.pt` + run config
- `reference_log.npz`: per control step the exact policy input (35), raw / clipped action, base targets, gate, servo
  targets, measured q / qd, projected gravity, body angular velocity, pelvis pitch (test vectors for a port)
- `targets_100hz.csv`: the servo targets in degrees (open-loop playback)

`firmware/handoff/reference/moonwalk_ref.py` is a pure-numpy port; replaying the run through it gives
max |numpy − sim| = 3.7e-6° on the servo targets and 3.6e-7 on the actor output (float32 precision).
Signs measured on the log: projected gravity (0, 0, −1) level, nose-up pitch → negative y component (corr −1.000);
body angular velocity x = pitch rate, nose-up positive (corr 0.88 with d pitch / dt).

## Frozen (2026-12-15)

Frozen by the user with **Q1** (`runs/rl/20261117-152552_Q1/model_14675.pt`) as the final policy: ZMP min 10.02–11.35 mm
at fixed latency 5–10 ms (60 s, 1 env, nominal), 64/64 robust (backward mean 2446 mm), pelvis pitch p2p 0.70–0.89° (v13
policy 2.0°), z bob 3.33 mm (4.15), lateral drift 38–83 mm/m (v13 policy 2–30). The real-robot work continues from
`firmware/handoff/HANDOFF.md` on the servo computer; measured servo / mass / friction values come back through a new cad
version and train/v18.

# Inherited from v16 (unchanged below unless stated above)

# train/v16 — cad/v7 r1 (cad/v4 r1 without the tray's strap bars): the train/v13 policy

- **Parent:** v15 (frozen 2026-11-13 at 2937f02). Copied without `runs/` and `snapshot/`. Start policy: **v13's** final
  r1 policy (`s65lat3_r1/model_12178.pt` + `config.json`, cad/v4 r1) in `runs/init/r1/`.
- **Why (user, 2026-11-13):** train/v15 on cad/v6 (tray for 20–100 g packs) never reached ZMP ≥ 10 mm. The user keeps
  the cad/v4 r1 mechanism that train/v13 passed on and only removes the two strap bars of the tray (cad/v7); the battery
  is stuck to the bare floor with hook-and-loop or foam tape.
- **Snapshot:** cad/v7 (working tree 2026-11-15, rebuilt 2026-11-16 after the cad/v7 hardware fixes: one-piece PETG
  wheels μ 0.4, clutch from the block end, cable channels, integrated toe wedge + 1 mm anti-slip layer, hole
  compensation, pocket clearances), r1 415.8 g, USD `20261115-141007_r1_415.8g` (check_model ALL PASS). The first
  snapshot (2026-11-14, 419.0 g, USD `20261113-210745_r1_419.0g`) is kept in `runs/snapshot_20261114_cadv7_419.0g`.
  Against train/v13's snapshot of cad/v4: gait.yaml, gait_r1.yaml, phase1.json and the S2Th4 tempo plan identical;
  robot_r1.yaml differs only by the removed `strap_bridges` and the printed base mass (100.83 vs 101.28 g).
- **No packages installed.**

## What v16 changes

| File | Change |
|---|---|
| `tools/make_snapshot.py`, `lib/snapshot.py` | snapshot of cad/v7 (only cad/v7 USD builds are taken) |
| `lib/env_cfg.py` `ElectronicsRandomizationCfg` | back to v12–v14: base_link mass ±36.5 g (electronics 73 g ±50 %, the 37 g TATTU pack), CoM ±4.2 mm (v15 ±40 g, ±4.9 mm) |
| `tools/play_rl.py`, `tools/robustness.py` | report strings "electronics ±50 %/±1 cm" (as v14) |

Everything else is v15's = v14's tools (Huber lateral term, rolling-free slip metric, …).

## Results (2026-11-16): the v13 policy on the rebuilt cad/v7 snapshot — passes

Policy: `runs/init/r1/model_12178.pt` (v13 final, not retrained). 60 s, 1 env, no harness, no viewer, Isaac Sim PhysX
dt 1 ms, nominal parameters, **fixed** servo latency (`runs/gait/*_baseL<ms>_r1`; validate / zmp_margin / cycle_profile).
Drift = lateral drift per metre backward (cycle_profile sign).

| Latency | ZMP min (p1) | time < 10 mm | Drift | Slide | Symmetry | Torque p99 max | Tracking max |
|---|---|---|---|---|---|---|---|
| 5 ms | 10.6 mm (9.5) | 0.00 % | +2.2 mm/m | 71.5 mm | 5.4 % | 0.117 N·m | 4.70° |
| 6 ms | 11.4 (9.5) | 0.00 % | +29.7 | 71.6 | 4.9 % | 0.118 | 4.45° |
| 7 ms | 11.4 (9.5) | 0.00 % | +27.0 | 71.6 | 4.8 % | 0.118 | 4.31° |
| 8 ms | 11.3 (9.5) | 0.00 % | +12.0 | 71.4 | 4.8 % | 0.118 | 4.37° |
| 9 ms | 11.2 (9.3) | 0.00 % | +16.0 | 71.4 | 4.5 % | 0.119 | 4.43° |
| 10 ms | 11.3 (9.2) | 0.00 % | +13.0 | 71.4 | 4.5 % | 0.121 | 4.50° |

- Every acceptance row ✔ at every latency (the only ✘ row is the CoM static margin, reported only since v9). Lean
  +2.7°, pelvis pitch −0.09 … +2.26° (10 ms), sole plate lowest 1.67 mm, sliding-foot pitch p99 0.47°, support-foot
  slip forward max 0.12 mm.
- Against the first cad/v7 snapshot (table below) the margin rose by ~1 mm at 6–10 ms (10 ms: 9.6 → 11.3 mm) and the
  drift changed sign and shrank (−53.5 → +13.0 mm/m at 10 ms). Not yet attributed (mass −3.2 g, wheel μ 0.4,
  foot mass distribution changed together).
- **Robustness** 64 envs, 60 s, full randomization (friction ±30 %, mass ±15 %, electronics ±50 %/±1 cm, latency
  0–15 ms, backlash 0–1°, rolling resistance ±50 %), seed 7 (`runs/robustness/rl_random_64env_20261116-042831_rob64_r1`):
  **64/64 standing**, no falls; backward distance alive min 723 / mean 2335 / max 2615 mm; pelvis stall mean 1.1 %,
  max 31.9 % of the time.
- **MP4** (rule 6, 20 s): `runs/gait/wheel_20261116-042831_mp4_r1/walk_wheel.mp4`.
- **Fine-tunes did not help** (1500 iterations from v13, 2048 randomized envs, S2Th4 65 mm 2.0 s, pelvis-shift 6,
  zmp_c w_margin 50, w_sym 10, w_lean 2, w_lateral 3; same 60 s fixed-latency sweep):

  | Latency | A13 ZMP min / drift | B13hub (`--lateral-huber`) ZMP min / drift |
  |---|---|---|
  | 5 ms | 11.1 / −8.3 | 10.1 / +20.2 |
  | 6 ms | 11.0 / +0.1 | 11.0 / +29.3 |
  | 7 ms | 11.2 / +10.3 | 10.9 / +45.1 |
  | 8 ms | 11.0 / +28.5 | 10.9 / +45.0 |
  | 9 ms | 10.3 / +39.4 | 10.8 / +59.1 |
  | 10 ms | 10.1 / +56.5 | **9.9 ✘** / +79.9 |

  Both lose margin and gain drift at high latency against the untrained v13 policy; the v13 policy is v16's result.

## Results (2026-11-14): the v13 policy as is

**Default evaluation** (60 s, 1 env, nominal, servo latency 5–10 ms random per reset, `runs/gait/wheel_20261114-103958_e0v13_r1`):
ZMP min 9.6 mm (0.05 % of the time < 10 mm) ✘; every other acceptance row ✔ (slide 71.6 mm, symmetry 2.2 %, lean
+2.7°, pelvis pitch −0.08 … +2.22°, tracking 4.54°, sole never < 0.5 mm, torque p99 ≤ 0.141 N·m, speed p99 282°/s);
lateral drift −53.5 mm/m. Robustness 64 envs randomized, seed 7, 60 s: **64/64 standing**. MP4:
`runs/gait/wheel_20261114-105026_mp4_v13_r1`.

**Same policy, cad/v4 vs cad/v7, fixed servo latency** (60 s, 1 env, nominal). cad/v4 = a copy of frozen train/v13 (its
own code and snapshot) run in a scratch folder; cad/v7 = this version:

| Latency | v13 code, cad/v4: ZMP min / drift | v16, cad/v7: ZMP min / drift |
|---|---|---|
| 5 ms | 10.4 mm / −10.2 mm/m | 10.4 mm / −18.2 mm/m |
| 6 ms | 10.4 / −29.8 | 10.7 / −29.6 |
| 7 ms | 10.5 / −34.9 | 10.5 / −27.4 |
| 8 ms | 10.5 / −22.1 | 10.4 / −32.1 |
| 9 ms | 10.1 / −39.0 | 10.0 / −40.0 |
| 10 ms | **8.8 ✘** / −56.6 | **9.6 ✘** / −53.5 |

- Removing the strap bars changes nothing measurable: same margins within ±0.3 mm at 5–9 ms, and cad/v7 is better at 10 ms.
- train/v13's recorded result (10.4 mm, 10.2 mm/m) was a draw near 5 ms latency; at 10 ms the v13 policy fails on
  its own cad/v4 too (8.8 mm). The margin and the lateral drift degrade with latency; every dip is at the role swap.
- Consequence: a single 1-env run with random latency is not enough for acceptance; v16 checks ZMP over the latency sweep
  5–10 ms.

## Frozen (2026-11-17)

Frozen by the user with the v13 policy accepted on the rebuilt cad/v7 snapshot (results 2026-11-16 above). train/v17
continues on the same cad/v7 snapshot: less pelvis sway, and a gait closer to `example.mp4`.

# Inherited from v15 (unchanged below unless stated above)

# train/v15 — cad/v6 r1: the train/v13 gait with an unchosen battery (20–100 g)

- **Parent:** v14 (frozen 2026-11-13 at 607e292). Copied without `runs/` and `snapshot/`. Start policy: **v13's** final
  r1 policy (`s65lat3_r1/model_12178.pt` + `config.json`, cad/v4 r1) in `runs/init/r1/`, since cad/v6 r1 is cad/v4 r1
  (18° toe pad, ankle +30°) with a new tray; v14's policy belongs to the 35° toe pad of cad/v5.
- **Why (user, 2026-11-13):** the battery is not chosen (2S LiPo of various sizes or a 2S1P 18650 pack). cad/v6 takes
  packs up to 74 × 40 × 23 mm, 20–100 g; the policy must work over that range.
- **Snapshot:** cad/v6 (working tree 2026-11-13), r1 443.0 g with the 60 g battery placeholder, USD
  `20261113-153110_r1_443.0g` (check_model ALL PASS). Gait: cad/v6 `tempo.py --v13` S2T 65 mm 2.0 s with h2 / h4 / h6
  (S2Th4: H 171 mm, ZMP 10.5 mm, pelvis keyframes within 0.6 mm of cad/v4's).
- **No packages installed.**

## What v15 changes

| File | Change |
|---|---|
| `tools/make_snapshot.py`, `lib/snapshot.py` | snapshot of cad/v6 (only cad/v6 USD builds are taken) |
| `lib/env_cfg.py` `ElectronicsRandomizationCfg` | base_link mass ±40 g (v12–v14 ±36.5 g) = battery 20–100 g around the 60 g placeholder; CoM ±4.9 mm (= ±1 cm of the 96.5 g electronics in the 197.9 g base_link; v14 ±4.2 mm) |
| `tools/play_rl.py`, `tools/robustness.py` | report strings for the new randomization |

Everything else is v14's (Huber lateral term, slider-speed term, rolling-free slip metric); the S2Th4 timing does not
use v14's `lift` foot state.

**v13 policy as is in v15** (60 s, 1 env, no randomization, 60 g placeholder): stands 60 s, slide 72.0 mm, lean +2.8°,
tracking 4.44°, ZMP min 9.9 mm (0.05 % of the time < 10 mm) ✘ — v13 on cad/v4 (37 g): 10.4 mm.

---

## Training (r1; from v13's `model_12178.pt` unless stated; 2048 randomized envs, battery ±40 g, S2Th4 65 mm 2.0 s, zmp_c, w_sym 10, w_lean 2, w_lateral 3 Huber, 1000 iterations each)

| Run | From | Changes | ZMP min / time < 10 mm | Lean | Pelvis pitch | Slide | Tracking max | Lateral drift |
|---|---|---|---|---|---|---|---|---|
| (v13 policy as is) | — | — | 9.9 mm / 0.05 % ✘ | +2.8° | −0.11 … +2.38° | 72.0 mm | 4.44° | — |
| `b65m50` | v13 | pelvis shift 6, w_margin 50 | 9.8 / 0.13 % ✘ | +2.8° | −0.39 … +2.32° | 73.1 | 4.86° | −22.7 mm/m |
| `b65m100` | v13 | w_margin 100 | 9.6 / 0.13 % ✘ | +2.8° | −0.28 … +2.27° | 72.3 | 4.56° | −29.8 mm/m |
| `b65m100`, played at pelvis shift 7 | — | (evaluation only) | **10.9 / 0 %** | +3.1° | … +3.14° ✘ | 73.2 | 4.54° | — |
| `s7p1` | b65m100 | pelvis shift 7, w_pitch 1.0 | 9.7 / 0.32 % ✘ | +2.9° | −0.49 … +2.19° | 74.2 | 4.73° | −27.3 mm/m |
| `s7p2` | b65m100 | pelvis shift 7, w_pitch 2.5 | 7.2 / 0.34 % ✘ | +2.9° | −0.65 … +2.13° | 72.7 | 4.85° | −52.1 mm/m |
| `lf11p10` | s7p1 | lean_free 11 mm, w_pitch 1.0 | 8.9 / 0.52 % ✘ | +2.8° | −1.05 … +2.08° | 76.2 | 4.90° | +3.1 mm/m |
| `lf11p15` | s7p1 | lean_free 11 mm, w_pitch 1.5 | 9.2 / 0.22 % ✘ | +2.9° | −0.93 … +2.16° | 75.5 | 4.84° | −37.0 mm/m |

All evaluations: 60 s, 1 env, nominal 60 g battery, no randomization (`play_rl.py` + `validate.py` + `zmp_margin.py`;
drift from `cycle_profile.py`). Slide, symmetry (≤ 3.9 %), lean and tracking pass everywhere.

## Results (2026-11-13): not accepted

- **No policy reaches the ZMP margin ≥ 10 mm.** Every sample below 10 mm is at t_cyc 0.96 s (the role swap), one
  10 ms sample 0.1–0.4 mm (b65m*) to 2.8 mm short.
- Moving the pelvis line forward 1 mm at evaluation clears it (10.9 mm), but pelvis pitch then peaks at 3.14°; trained
  at that shift, the policy settles back at +2.8–2.9° lean and the margin returns to 9–10 mm, whatever the margin,
  pitch or lean-band weights.
- Measured reason: on cad/v6 the planned minimum of the gait is 10.5 mm (m* 12.1), as on cad/v4, but the heavier and
  higher electronics stack (60 g pack, board on M3 × 30) leaves the policy less than the 0.5 mm it needs at the swap.
- Not run: 64-env robustness, MP4, cycle plots of an accepted policy (none accepted).

## Frozen (2026-11-13)

Frozen by the user without an accepted policy. The user keeps the cad/v4 r1 mechanism instead and removes the tray's
strap bars (cad/v7); train/v16 continues from there with the v13 policy.

# Inherited from v14 (unchanged below unless stated above)

# train/v14 — cad/v5 r1: 35° heel lift, split swap, slider speed tracking (toward the human video)

- **Parent:** v13 (frozen 2026-11-12 at 5a1e2bd). Copied without `runs/` and `snapshot/`; v13's final r1 policy
  (`s65lat3_r1/model_12178.pt` + `config.json`) in `runs/init/r1/` as the start point.
- **Why (user, 2026-11-12):** freeze v13 and cad/v4, then apply every feasible change so the robot moves like
  `example-video.mp4`. The cad-side changes are cad/v5 (README there): toe pad 18 → 35° (support heel lift), ankle
  +30 → +35°, split heel lift (foot state `lift`, timings S*TL), plans with a 12 mm ZMP margin, steps up to 100 mm.
- **Snapshot:** cad/v5 (working tree 2026-11-12), r1 only (419.8 g), USD `20261112-171314_r1_419.8g` (check_model ALL PASS).
- **No packages installed.**

## What v14 changes

| File | Change |
|---|---|
| `tools/make_snapshot.py`, `lib/snapshot.py` | snapshot of cad/v5 (only cad/v5 USD builds are taken) |
| `lib/kinematics.py` | foot state `lift` = switch-over + 4° (cad/v5 `analysis/gait.py`) |
| `lib/gait_fsm.py` | `info["vy_plan"]`: planned world fore-aft speed of each foot (central difference of the PCHIP foot path) |
| `lib/ref_table.py` | `vy` (K, 2): that speed per control tick |
| `lib/rl_env.py` reward | `w_vslide`: − relu(\|v_foot − v_plan\| − 10 mm/s) / 20 mm/s on the sliding foot (train/v13: the slider was 0.9× its mean at φ 0.1–0.3 and 1.6× at 0.4–0.75, not the planned trapezoid); 0 = off |
| `tools/train_rl.py` | `--w-vslide`, `--lateral-huber` |
| `lib/rl_env.py` reward | `lateral_huber`: the lateral / yaw term as a per-component Huber (quadratic to \|u\| = 1.5, i.e. 15 mm / 3°, then linear, no cap). The v10–v13 form clamps (x/10 mm)² + (yaw/2°)² at `sq_cap` 5, so past ~22 mm or ~4.5° it had no slope (hard rule 10): at w_margin 150–200 the v14 policies turned up to −16° in 60 s (lateral drift up to −185 mm/m) |
| `tools/validate.py` | support-foot slip measured on the rolling-free point (ankle y − `Foot.pose(0, θ_measured)` y). Bug found in v13's `validate.py` (and earlier): it used the ankle y, which counts the foot's own rolling on the toe pad as slip. Harmless up to v13 (the support foot held the toe angle during the slide); with v14's split heel lift (lift 14° → toe 35° in the slide) the ankle moves 13.1 mm forward by geometry alone, and the old metric read 13–14 mm "slip" where the corrected one reads 0.6 mm (S3TL 70 mm, 60 s, 1 env). The RL `slip` reward already used the toe-pad velocity and is unaffected |

Sign check (general rule 2): planned slider speed −70 … −115 mm/s at 70 mm / 2.0 s / S3TL (backward = −Y), the support
foot 0; the measured foot velocity is in the same world frame.

## Training (r1; cad/v5 S3TL, 2.0 s cycle; 2048 randomized envs, 26 s episodes, zmp_c, w_lean 2, lean_free 9 mm, w_vslide 1)

Results: 60 s, 1 env, no harness, no viewer, Isaac Sim PhysX dt 1 ms, latency 5–10 ms, no randomization. Drift from
the end position.

| Stage | Start | Change | Iterations | ZMP min | L/R slide diff | Tracking max | Drift |
|---|---|---|---|---|---|---|---|
| `S3TL70sh0` / `sh3` | v13 model_12178 | 70 mm, pelvis shift 0 / +3, w_margin 50, w_sym 10 | 800 | 4.6 / 6.9 mm | 24 / 18 % | 5.1 / 5.5° | +33 / +32 mm/m |
| `S3TL70c` / `cs` | sh3 | w_margin 50 / 100, w_sym 10 / 30 | 1500 | 7.1 / 8.1 mm | 15 / 9.7 % | 5.2 / 6.1° | −16 / +15 mm/m |
| `S3TL70m150` / `S3TL80` | cs | 70 mm w_margin 150 / 80 mm w_margin 100 | 2000 | 8.8 / 9.5 mm | 9.3 / 4.9 % | 6.3 / 6.3° | +63 / +12 mm/m |
| `S3TL80m150` / `S3TL90` | S3TL80 | 80 mm w_margin 150 / 90 mm | 2000 | 9.6 / 9.2 mm | 2.8 / 6.3 % | 6.4 / 5.6° | −61 / −184 mm/m |
| `S3TL80b` / `90b` | 80m150 / 90 | pelvis shift +3 → −1 mm | 2000 | 10.0 / 8.5 mm | 8.1 / 3.7 % | 4.6 / 5.3° | −63 / −132 mm/m |
| `S3TL80p` / `pm` | 80b | w_pitch 2; w_margin 150 / 200 | 1500 | 9.5 / 10.3 mm | 6.6 / 5.5 % | 5.1 / 5.0° | −81 / −185 mm/m |
| `S3TL80h3` / **`h10`** | 80pm | `--lateral-huber`, w_lateral 3 / 10 | 2000 | 10.6 / **10.6 mm** | 6.8 / 8.1 % | 5.1 / 5.2° | −47 / **+8 mm/m** |

Findings (general rule 3, look one layer down):
- **Support-foot "slip" of 13–14 mm was the metric** (`validate.py`, above): 0.6 mm on the rolling-free point.
- **ZMP stuck at 9.5 mm and tracking 6.3° = the pelvis reference ~4 mm too far forward.** The support knee residual sat
  at its −4° limit on both sides (mean −0.7 … −0.98) with the hip +3°: the policy was pulling the pelvis back over the
  support foot. Pelvis shift +3 → −1 mm freed the residual: ZMP 10.0 mm, tracking 4.6° at 80 mm.
- **Lateral drift grew with w_margin** because the capped lateral term had no slope (above); the Huber form fixed it.
- 90 mm: slide 98 mm, but the steady pelvis pitch exceeds 3° for 3.6 % of the time and ZMP 8.5 mm: not used.

## Results (2026-11-13)

Final policy `runs/rl/20261113-102451_S3TL80h10_r1/model_23971.pt` (80 mm, 2.0 s, S3TL, pelvis shift −1 mm,
w_margin 200, w_lateral 10 Huber, w_pitch 2, w_sym 30). 1 env, 60 s, no harness, no viewer, Isaac Sim PhysX dt 1 ms,
latency 5–10 ms, no randomization (`runs/gait/wheel_20261113-124656_e80h10_r1`; validate / zmp_margin / cycle_profile);
robustness 64 envs, 60 s, full randomization, seed 7 (`runs/robustness/rl_random_64env_20261113-125732_rob_h10_r1`).
MP4 (rule 6): `runs/gait/wheel_20261113-125732_mp4_h10_r1/walk_wheel.mp4`. Rule 7 plots: `cycle_margin.png`,
`cycle_torque.png`, `cycle_angle.png`, `trajectory.png` in the 1-env run (27.7 steady cycles).

| | v14 r1 (S3TL, 80 mm, 2.0 s) | v13 r1 (S2Th4, 65 mm, 2.0 s) | Criterion |
|---|---|---|---|
| Standing 60 s / robustness standing rate | ✔ / 100 % (0 falls) | ✔ / 100 % | ≥ 90 % |
| Slide mean / L-R difference | 81.3 mm (target 80) / 8.1 % | 71.6 / 3.6 % | > 90 % / < 10 % |
| Backward distance 60 s (robustness min–max) | 2606 (2230–2847) mm | 2423 (1796–2603) mm | — |
| Support slip fwd / back max (rolling-free point) | 0.65 / 0.16 mm | 2.86 / 0.63 mm (ankle point) | < 8 mm |
| Sliding sole \|pitch\| p99 / both axles down | 0.44° / 100 % | 0.56° / 100 % | < 1.5° / > 95 % |
| Sole plate within 0.5 mm of the floor | 0 % (lowest 1.65 mm) | 0 % | 0 % |
| Body lean mean / pelvis pitch range | +0.2° / −2.78 … **+3.59°** ✘ (t 7.1 s, ramp-in; after 8 s −2.74 … +1.06°) | +2.7° / −0.07 … +2.23° | ≤ 4° / < 3° |
| **Measured ZMP margin min / p1 / time < 10 mm** | **10.6 / 11.4 / 0 %** | 10.4 / 11.7 / 0 % | ≥ 10 mm |
| Static (CoM) margin min fore-aft / lateral | 4.8 / 21.3 mm (reported only) | 8.3 / 17.6 mm | reported |
| Tracking max / joint speed p99 | **5.16°** ✘ (t 5.3 s, ramp-in; after 8 s 4.19°) / 260°/s | 4.70° / 277°/s | < 5° / < 307°/s |
| Torque p99 worst | 0.141 N·m (L_hip) | 0.124 (R_knee) | ≤ 0.62 |
| Lateral drift / heading drift (60 s) | 8.2 mm/m / +0.55° | 10.2 mm/m / −0.50° | reported |
| CoM acceleration RMS / max | 0.292 / 1.11 m/s² | 0.163 / 0.66 m/s² | reported |

Robustness static-margin median / worst env 2.9 / −48.6 mm (reported only; v13 7.8 / −44.1).

Against the human video (`tools/style_features.py`, 54 slides): support heel lift 33° (v13 17°, human ≈ 35°); slide
duty 0.78 (v13 0.84, human ≈ 1.0); slide travel 0.54 leg (v13 0.50, human 1.22); pelvis speed coefficient of variation
0.52 (v13 0.24, human 0.49). Still not like the human: the slide travel (leg length / reach, cad), the support knee (bent
44–55° in the slide, straightening to 33° at its end; human 28 → 50°), the short swap (servo speed). The pelvis speed
peaks differ between the halves (95 vs 74 mm/s); the cause is not found (it is not the heading, fixed in h10).

Stability vs v13: the ZMP minimum is the same, but v14 sits near the limit longer (< 12 mm 6.6 % vs 2.2 %), the CoM
acceleration is ~2x and the static margin smaller: v14 looks more like the human, v13 is the steadier gait.

## Frozen (2026-11-13)

Frozen by the user together with cad/v5 (user: freeze, then cad/v6 from cad/v4 r1 with a new battery tray). Final r1
policy `runs/rl/20261113-102451_S3TL80h10_r1/model_23971.pt`. Open items: the two ramp-in ✘ (pelvis pitch at 7.1 s,
tracking at 5.3 s; a longer `ramp_s` was not tried), the pelvis-speed asymmetry between the halves.

---

# Inherited from v13 (unchanged below unless stated above)

# train/v13 — r1 only: gait shaped after a human moonwalk (reference video)

- **Parent:** v12 (frozen 2026-11-11 at 4d4247e). Copied from v12 without `runs/`; v12's final r1 policy
  (`s70lean_r1/model_9782.pt` + `config.json`) copied to `runs/init/r1/` as the start point.
- **Why (user, 2026-11-11):** use r1 only and make the robot's gait look like the human moonwalk in
  `example-video.mp4` (repo root; 4.0 s, 1920x1080, 23.976 fps, side view, the dancer faces screen-left and slides toward screen-right).
- **Snapshot:** cad/v4 at 4d4247e (= 0d615a5 + the tempo replan for steps 50-80 mm), r1 only (419.5 g).
- **No packages installed.**

## What v13 changes

| File | Change |
|---|---|
| `tools/_boot.py`, `lib/snapshot.py`, `tools/make_snapshot.py` | r1 only |
| `snapshot/tempo.json` (cad/v4 `analysis/tempo.py --v13`) | r1 plans with longer slides / shorter flat-first swaps at steps 60–70, cycles 1.8–2.0 s: S1, S2, S3, H1, H2 and the trapezoidal-slide S2T / S2T1 (two extra slide keyframes `slide_acc`, `slide_dec`), plus lower-hip variants h2 / h4 / h6 |
| `lib/gait_fsm.py` | `slide_acc` / `slide_dec` keyframes count as sliding (and as slide knots for the slide lead) |
| `tools/style_features.py` | moonwalk style features of the human video and of a robot run on a common half-cycle phase |
| `tools/train_rl.py` | `--w-lateral` reward override (lateral offset / yaw term, RewardCfg.w_lateral) |
| `tools/style_compare.py` | human vs robot style profiles as one PNG of small multiples |
| `runs/analysis/human/` (not in git) | YOLO11x-pose keypoints of the video (`pose.json`), sagittal angles (`angles.json`), style features |

## Human reference (example-video.mp4)

Keypoints: ultralytics YOLO11x-pose (weights from github.com/ultralytics/assets v8.3.0, run with the user's approval
in the existing `train_yolo` conda env; nothing installed), every frame, COCO-17; checked by drawing the skeletons back
on the frames (left / right legs labelled consistently). Angles in the image plane (side view, the camera is somewhat
oblique). Sign check: forward = −x image (the dancer faces screen-left); the pelvis forward speed is negative in every
steady frame, i.e. the dancer moves backward. Steady part 0–3.6 s, 3 slides.

| Feature (per half cycle = one slide) | Human (video) | Robot v12 r1 final (60 s, 1 env) | Robot v13 r1 final (60 s, 1 env) |
|---|---|---|---|
| Half-cycle time | 0.96 s (0.67–1.04) | 0.9 s | 1.0 s (cycle 2.0 s) |
| Slide duty (slider faster than 30 % of its peak) | ≈ 1.0 (0.91–1.0): one foot always slides; the swap is a 0.1–0.15 s hand-over | 0.64 | **0.84** |
| Slider speed profile | fast within ~10 % of the slide, even, short stop | rises to 2.4× the mean at φ 0.53, stops at 0.68 | plateau ≈ 1.6× from φ 0.4 to 0.75, stops at ≈ 0.85 (trapezoid S2T) |
| Slider travel relative to the support foot / leg (thigh + shank) | +0.61 → −0.61 (1.22) | +0.18 → −0.32 (0.52) | +0.17 → −0.30 (0.50) |
| Slider knee | 9–29° | 39 → 21° | 41 → 24° |
| Support knee | 28 → 47° | 46–49° | 47–48°, 40° in the swap |
| Support heel lift | ≈ 35° ± 8° (read by hand from gridded close-ups of frames 18, 42, 66) | 17° (toe-pad face angle 18°, cad) | 17° (same toe pad) |
| Trunk / body lean | +1.5 … +7.8° | +1.8 … +5.9° | +1.5 … +4.8° |

What the robot cannot copy without cad: the heel lift (the toe pad's face angle, 18°), the slide travel (reach:
r1's leg is 152 mm; the ankle already meets its +30° stop at 70 mm, v12), and a 0.1–0.15 s swap (the servos: a swap
compressed to 0.09 of the half cycle plans 450–600°/s at the knee, the no-load speed is 438°/s).

Profiles per phase bin (human, v12 r1, v13 r1): `runs/analysis/human/style_compare.png`
(`python3 tools/style_compare.py <png> human_style.json:Human v12r1_style.json:… v13r1_style.json:…`).

## Training (r1; from v12's final `model_9782.pt`; randomized envs, 26 s episodes, cycle 2.0 s, zmp_c, w_sym 10, w_lean 2, lean_free 9 mm, w_pitch 1)

| Stage | Start | Change | Envs / iterations | Result (60 s, 1 env) |
|---|---|---|---|---|
| `S2Th4` | v12 model_9782 | timing L1h4 1.8 s → S2Th4 2.0 s (longer slide, shorter flat-first swap, trapezoidal slide speed), step 70, shift +4, w_margin 30 | 4096 / 800 | model_10581: duty 0.81, ZMP min 9.7 mm ✘ |
| `S2h4` (rejected) | v12 model_9782 | same with S2h4 (no trapezoid) | 4096 / 800 | model_10581: duty 0.81, ZMP 9.9 ✘, slider knee 25–41° (further from the human) |
| `S2Th4m50` / `m80` | S2Th4 | w_margin 30 → 50 / 80 | 2048 / 400 | ZMP 9.7 / 9.6 ✘: **no response** (general rule 3) |
| (eval only) | S2Th4m50 | pelvis shift 3 / 5 / 6 mm | — | ZMP 9.2 / 9.9 / **out of reach** (R target 151.2 mm) |
| `S2Th4sh5` / `sh5.5` | S2Th4m50 | shift 5 / 5.5 | 2048 / 400 | ZMP 9.1 / 9.7 ✘ (sh5.5 joint speed p99 309°/s ✘) |
| `S2Th4s65sh6` | S2Th4m50 | step 70 → 65, shift +6 | 2048 / 800 | model_11779: ZMP 10.4 ✔ but lateral drift 66 mm/m, heading −3.6° |
| `s65lat3` | S2Th4s65sh6 | w_lateral 0.3 → 3 (`s65lat1`: 1 → 38 mm/m) | 2048 / 400 | **final `runs/rl/20261111-070442_s65lat3_r1/model_12178.pt`** |

Why 70 mm fails: the cad/v4 plan leaves 10.5 mm of ZMP margin at slide_start (the binding point, at the swap), and
every measured 70 mm run loses 0.6–1.4 mm right there, independent of the reward weight. Moving the pelvis forward
helps (+3 → +5 mm: 9.2 → 9.9) but at +6 mm the 152 mm leg cannot reach. At 65 mm the reach leaves room for +6 mm.
A 70 mm human-style gait needs a longer leg (cad).

## Results (2026-11-11)

1 env, 60 s, no harness, no viewer, Isaac Sim PhysX dt 1 ms, latency 5–10 ms, no randomization
(`runs/gait/wheel_20261111-073809_flat3_r1`; validate / zmp_margin / cycle_profile / smoothness / measure_torque);
robustness 64 envs, 60 s, full randomization, seed 7 (`runs/robustness/rl_random_64env_*_rob_final_r1`). MP4 (rule 6):
`runs/gait/wheel_20261111-074836_mp4_final_r1/walk_wheel.mp4`. Rule 7 plots: `cycle_margin.png`, `cycle_torque.png`,
`cycle_angle.png`, `trajectory.png` in the 1-env run (27.7 steady cycles).

| | v13 r1 (S2Th4, 65 mm, 2.0 s) | v12 r1 (L1h4, 70 mm, 1.8 s) | Criterion |
|---|---|---|---|
| Standing 60 s / robustness standing rate | ✔ / 100 % (0 falls) | ✔ / 100 % | ≥ 90 % |
| Slide mean / L-R difference | 71.6 mm (target 65) / 3.6 % | 74.7 / 0.8 % | > 90 % of target / < 10 % |
| Backward distance 60 s (robustness mean, min–max) | 2423 (2395, 1796–2603) mm | 2709 (2694) mm | — |
| Support slip fwd / back max | 2.86 / 0.63 mm | 1.72 / 0.51 mm | < 6 mm |
| Sliding sole \|pitch\| p99 / both axles down | 0.56° / 100 % | 0.79° / 99.9 % | < 1.5° / > 95 % |
| Sole plate within 0.5 mm of the floor | 0 % (lowest 1.66 mm) | 0 % | 0 % |
| Body lean mean / pelvis pitch range | +2.7° / −0.07 … +2.23° | +3.7° / −0.6 … +2.6° | ≤ 4° / < 3° |
| **Measured ZMP margin min / p1 / time < 10 mm** | **10.4 / 11.7 / 0 %** | 10.9 / 11.7 / 0 % | ≥ 10 mm |
| Static (CoM) margin min fore-aft / lateral | 8.3 / 17.6 mm (reported only) | — | reported |
| Tracking max / joint speed p99 | 4.70° / 277°/s | 4.08° / 228°/s | < 5° / < 307°/s |
| Torque p99 worst (R_knee) | 0.124 N·m | 0.108 | ≤ 0.62 |
| Lateral drift / heading drift (60 s) | 10.2 mm/m / −0.50° | 16.1 mm/m / 0.88° | reported |
| Slide duty (style) | 0.84 | 0.64 | human ≈ 1.0 |

Robustness static-margin median / worst env 7.8 / −44.1 mm (reported only; v12 r1 8.8 / −10.8 mm): no env fell, but the worst randomized env briefly has its CoM line outside the polygon by more than v12 did.

What changed toward the human: the slide occupies 84 % of the half cycle instead of 64 %; the slider moves at a
steady plateau instead of a late burst (peak / mean 1.6 vs 2.4); the body lean is smaller and peaks at the swap.
What did not: the slide travel per leg (0.50 vs human 1.22), the support heel lift (17° vs ≈ 35°), the support knee
stays bent ≈ 47° the whole slide (human straightens to 28° at the start), and a ≈ 0.15 s swap with the foot
going forward (v_slide < 0 at φ > 0.9). The first three are cad limits (leg length / reach, ankle +30° stop, toe-pad
face angle); the last is the servo speed (no-load 438°/s).

## Frozen (2026-11-12)

Frozen by the user together with cad/v4. Final r1 policy `runs/rl/20261111-070442_s65lat3_r1/model_12178.pt`
(S2Th4, 65 mm, 2.0 s, shift +6). Open items handed to the next version: the slider speed does not follow the planned
plateau (slow at φ 0.1–0.3, 1.6× at 0.4–0.75); the slider moves forward during the raise (φ > 0.9, possibly the
ankle point moving as the foot rocks about the front axle); slide travel 0.50 leg vs human 1.22; support heel lift
17° vs ≈ 35°; support knee constant ≈ 47° vs human 28 → 47 → 28°.

---

# Inherited from v12 (unchanged below unless stated above)

# train/v12 — r1 and r3: longer step at the v11 cadence, on the updated cad/v4 model

- **Parent:** v11 (frozen 2026-11-08 at 9f60eea). Copied from v11 without `runs/` and `snapshot/`; v11's final policies of
  r1 and r3 (`s50c18zc/model_7685.pt` + `config.json`) copied to `runs/init/<s>/` as start points.
- **Why (user, 2026-11-08):** "next version, target a larger step". v11 reached 45.4 / 47.3 mm per slide (target 50 mm)
  at a 1.8 s cycle with the measured ZMP margin ≥ 10 mm.
- **Snapshot:** cad/v4 at 0d615a5: electronics chosen (TATTU ACE 2S 450 mAh 37 g + MANGO X4-RP2350B ~30 g on M3 standoffs,
  73 g instead of the 51 g placeholders), fastener fixes (taller hip modules, shims, O-ring wheels): r1 392.5 → 419.5 g,
  r3 399.6 → 426.5 g. USD re-imported (`train/assets/build/20261108-1340*`, check_model ALL PASS). `tempo.json` replanned
  by cad/v4 `analysis/tempo.py` on the new masses for steps 50–80 mm at 1.8 s (flat-first timings, normal and 4 mm lower hip).
- **No packages installed.**

## What v12 changes

| File | Change |
|---|---|
| `tools/make_snapshot.py`, `lib/snapshot.py` | snapshot of cad/v4 0d615a5 |
| `lib/env_cfg.py` `ElectronicsRandomizationCfg` | centred on the chosen 73 g electronics (train/CLAUDE.md task 12): mass ±36.5 g, CoM ±4.2 mm (v11: ±25.5 g, ±3.4 mm for the 51 g placeholders) |
| `tools/train_rl.py` | `--w-lean`, `--lean-free`, `--w-pitch` reward overrides (stage 3 fine-tune) |

## Training (from v11's final policies; 4096 randomized envs, 26 s episodes, cycle 1.8 s, timing L1h4, zmp_c, w_margin 30, w_sym 10)

| Stage | Start | Change | Iterations | Final |
|---|---|---|---|---|
| `s60` | v11 model_7685 | step 50 → 60 mm (shift r1 +4 / r3 +7) | 800 | model_8484 |
| `s70` | s60 | step 60 → 70 mm | 800 | model_9283 (slide 75 mm, ZMP 11.0; r3 lean 4.5°, r1 pelvis pitch max 3.79° ✘) |
| `s70lean` | s70 | w_lean 0.5 → 2, lean_free 12 → 9 mm, w_pitch 0.3 → 1 | 500 | **r1 final `model_9782.pt`**; r3 lean still 4.5° |
| `s70sh3` (r3) | s70lean | pelvis shift +7 → +3 mm | 500 | **r3 final `model_10281.pt`** |

## Results (2026-11-08)

1 env, 60 s, no harness, no viewer, Isaac Sim PhysX dt 1 ms, latency 5–10 ms, no randomization (`runs/gait/*_s70lean_r1`,
`*_s70sh3_r3`); robustness 64 envs, 60 s, full randomization, seed 7 (`runs/robustness/*_rob_<s>`). MP4:
`runs/gait/*_mp4_<s>/walk_wheel.mp4`. Report data: `runs/analysis/report_v12/<s>/`. Technical doc:
https://claude.ai/artifact/18x3nBjjZHPstNBX5yr5DR

| | r1 | r3 | Criterion |
|---|---|---|---|
| Standing 60 s / robustness standing rate | ✔ / 100 % | ✔ / 100 % | ≥ 90 % |
| Slide mean / L-R difference (target 70) | 74.7 / 0.8 % | 71.9 / 3.2 % | > 63 mm / < 10 % |
| Backward distance 60 s (robustness mean) | 2709 (2694) mm | 2647 (2632) mm | — |
| Support slip fwd / back max | 1.72 / 0.51 mm | 1.24 / 0.20 mm | < 7 mm |
| Sliding sole \|pitch\| p99 / both axles down | 0.79° / 99.9 % | 0.45° / 100 % | < 1.5° / > 95 % |
| Body lean mean / pelvis pitch range | +3.7° / −0.6 … +2.6° | +3.5° / −1.0 … +1.2° | ≤ 4° / < 3° |
| **Measured ZMP margin min / p1 / time < 10 mm** | **10.9 / 11.7 / 0 %** | **10.1 / 11.9 / 0 %** | ≥ 10 mm |
| Tracking max / joint speed p99 | 4.08° / 228°/s | 4.16° / 233°/s | < 5° / < 307°/s |
| Torque p99 worst / static torque max | 0.108 / 0.090 N·m | 0.114 / 0.089 N·m | ≤ 0.62 / ≤ 0.216 |
| Lateral drift / heading drift (60 s) | 16.1 mm/m / 0.88° | 51.1 mm/m / 2.78° | reported (v11 7.7 / 15.9 mm/m) |

**Ankle at its range at 70 mm:** the rule-based plan asks for 31.45° (r1) / 30.93° (r3) dorsiflexion of the sliding
foot at slide end; the target is clipped at the +30° range of `robot.yaml`, measured max 29.87° / 30.0° (r3 ≥ 29.8° for
0.74 % of the time). A longer step needs a wider ankle range from cad (a new cad version), not a sim-side change.
**Rule-based alone at 70 mm** falls in 2.1 s. **r3 lean** did not respond to a 4× lean weight (14.2 → 14.0 mm); the
pelvis shift (+7 mm) set it, +3 mm gave 3.5°.

## Frozen (2026-11-11)

The user started train/v13 to make the gait look like a human moonwalk (reference video), with r1 only.
v12's final r1 policy (`runs/rl/20261108-183019_s70lean_r1/model_9782.pt`) is v13's start point. Open items carried over:
the ankle at its +30° range at a 70 mm step (cad), r3's heading drift (51 mm/m).

---

# Inherited from v11 (unchanged below unless stated above)

# train/v11 — r1 and r3: longer step, faster cadence, larger dynamic margin

- **Parent:** v10 (frozen 2026-11-02 at 716e0c2). Copied from v10 without `runs/` and `snapshot/`; v10's final policies
  of r1 and r3 (`model_5888.pt` + `config.json`) copied to `runs/init/<s>/` as start points.
- **Why (user, 2026-11-02):** continue with r1 and r3 only; optimise for a longer step, a faster cadence and a larger
  dynamic (ZMP) margin. v10 lost the ZMP margin only at the role swap: at `raise` the new support's toe pad lay between
  the front foot's two axles (support polygon 30 mm fore-aft) while the CoM was still decelerating from the
  `transfer` roll-back surge (v10 README, "Frozen").
- **Snapshot:** cad/v4 unchanged (r1, r3 geometry as built) plus `tempo.json`: cad/v4 `analysis/tempo.py` (new, v11)
  plans r1 / r3 for step 40–65 mm, cycle 2.0–1.4 s and six swap timings (flat-first as v10, and a toe-first swap
  where both feet stand on their toe pads at `raise`, so no wheel is on the floor to roll back).
- **No packages installed.**

## What v11 changes

| File | Change |
|---|---|
| `lib/stepping.py` | plan per (step, cycle, timing) from `snapshot/tempo.json`: hip height, pelvis start, keyframes; `resolve()` for the FSM |
| `lib/gait_fsm.py` | `plan_timing`: a planned timing brings its own keyframes (times and foot states) |
| `lib/rl_env.py`, `tools/run_gait.py`, `tools/robustness.py` | FSM built through `stepping.resolve` |
| `lib/rl_env.py` reward | `margin` term on the **measured ZMP margin** (LIPM, CoM acceleration through two causal 25 ms EMA filters; `margin_kind`, v10 = static); ZMP margins logged (`metric/zmp_*`) |
| `tools/play_rl.py` | trace `mz_vec` (ZMP margins of the env, to check against `tools/zmp_margin.py`) |
| `lib/snapshot.py`, `tools/_boot.py`, `tools/make_snapshot.py` | robots r1, r3; `tempo.json` copied |
| `lib/rl_env.py` reward | `w_sym` slide-symmetry term; `margin_kind = "zmp_c"`: the ZMP margin with `tools/zmp_margin.py`'s centred filter, 80 ms late |
| `tools/play_rl.py` | `--mp4` (1080p Isaac Lab render), `--log-dyn` (every body's CoM, accelerations, angular velocity; ground contacts) |
| `tools/cycle_topview.py`, `tools/zmp_dynamics.py` | top-view cycle animation; LIPM vs full multibody ZMP vs contact CoP |
| `lib/env_cfg.py` contact sensors | **bug fix**: `filter_prim_paths_expr` was `/World/ground`, which is not a collider, so the per-partner force matrix and `contact_pos_w` were all zero / NaN (since train/v10 at least). Now `/World/ground/GroundPlane/CollisionPlane`. Nothing up to v11 used the filtered data (only `net_normal_forces_w`), so no earlier result is affected. Measured: the wheels' `contact_pos_w` lies under the wheel centre (±0.06 mm), the feet's is a fixed body point (0, 19, −22.55 mm in the foot frame) and is not usable |

**LIPM vs full dynamics** (r1 final policy, 60 s, 1 env, `runs/gait/wheel_20261103-003147_dyn_r1`, `tools/zmp_dynamics.py`): LIPM ZMP is 0.76 mm (mean) / 3.4 mm (p99) from the full multibody ZMP, 1.35 mm mean in the role swap; the links' own spin angular momentum moves the ZMP ≤ 0.3 mm. Minimum ZMP margin LIPM 10.8 mm, full 9.9 mm (below 10 mm 0.02 % of the time). Contact CoP with the toe pad at its touching corners agrees fore-aft within 0.9 mm mean (2–3 mm RMS); laterally it is not usable (one point per body).

## Training (three stages per robot, same for r1 and r3)

All: timing L1h4 (from `tempo.json`), step 50 mm, cycle 1.8 s, pelvis shift r1 +4 / r3 +7 mm, 4096 randomized envs,
26 s episodes, rsl-rl-lib 5.5.1, Isaac Sim PhysX.

| Stage | Start | Change | Iterations | Final |
|---|---|---|---|---|
| `s50c18` | v10 `model_5888.pt` | step 40 → 50, cycle 2.0 → 1.8, `margin` on the measured ZMP (w 20) | 800 | `model_6687.pt` |
| `s50c18ft` | stage 1 | w_margin 30, `w_sym` 10 | 500 | `model_7186.pt` |
| `s50c18zc` | stage 2 | `margin_kind = zmp_c` (centred filter) | 500 | **`model_7685.pt`** |

## Results (final `s50c18zc`, 2026-11-02)

1 env, 60 s, no harness, no viewer, Isaac Sim PhysX dt 1 ms, latency 5–10 ms, no randomization (`runs/gait/*_zcfinal_<s>`);
robustness 64 envs, 60 s, full randomization (`runs/robustness/*_zcrob_<s>`). Snapshot cad/v4 as of 2026-11-01 (r1 392.5 g, r3 399.6 g).

| | r1 | r3 | Criterion |
|---|---|---|---|
| Standing 60 s / robustness standing rate | ✔ / 100 % | ✔ / 100 % | ≥ 90 % |
| Slide mean (min) / L-R difference (target 50) | 45.4 (44.8) / 0.6 % | 47.3 (46.3) / 3.5 % | > 45 mm / < 10 % |
| Backward distance 60 s (robustness mean) | 1743 (1756) mm | (1819) mm | — |
| Support slip fwd / back max | 1.45 / 0.31 mm | 0.66 / 0.35 mm | < 5 mm |
| Sliding sole \|pitch\| p99 / both axles down | 0.22° / 100 % | 0.00° / 100 % | < 1.5° / > 95 % |
| Body lean mean / pelvis pitch range | +2.1° / +0.1 … +1.4° | +2.7° / +0.0 … +1.2° | ≤ 4° / < 3° |
| **Measured ZMP margin min / p1 / time < 10 mm** | **10.9 / 11.7 / 0.00 %** | **11.3 / 12.2 / 0.00 %** | ≥ 10 mm |
| Static CoM margin min (reported) | 9.7 mm | 8.9 mm | — |
| Tracking max / joint speed p99 | 3.64° / 191°/s | 3.17° / 194°/s | < 5° / < 307°/s |
| Torque p99 worst | 0.093 N·m | 0.117 N·m | ≤ 0.62 |

**v11 meets the ZMP ≥ 10 mm criterion on both robots** (v10: 2.0 / 3.4 mm), with a 25 % longer step and 11 % faster cadence.

## Frozen (2026-11-08)

The user started train/v12 to make the step longer again. v11's policies were trained on the cad/v4 model of
2026-11-01 (no chosen electronics, 50 g placeholder); cad/v4 has since chosen the battery and controller board (73 g)
and fixed the fasteners (r1 419.5 g, r3 426.5 g), which v12 snapshots.

---

# Inherited from v10 (unchanged below unless stated above)

# train/v10 — five new cad/v4 robots, the sliding foot's whole sole parallel to the floor

- **Parent:** v9 (frozen 2026-11-01 at d211aa2). Copied from v9 without `runs/` and `snapshot/`; v7's final policy
  (track A, `model_5089.pt` + `config.json`) copied to `runs/init/` as the start point, as in v8 / v9.
- **Why (user, 2026-11-01):** none of v9's three feet was acceptable (sliding heel looks down, feet too long, body
  leaning forward). Redesign the robot and the gait, inherit only the control loop (`control.png`: gait reference
  table → rule-based controller (IK + flat-foot loop + sag feedforward) + PPO residual × start-up gate → servo model →
  PhysX), support foot on its toe, the sliding foot's whole sole parallel to the floor and as close to it as possible;
  build five robots (cad/v4) and train them all here.
- **Snapshot:** `tools/make_snapshot.py` → cad/v4 (commit 32eb69b) `robot.yaml`, `gait.yaml`, `phase1.json` and per robot
  `robot_<s>.yaml` / `gait_<s>.yaml` (foot variant "wheel", front + rear axle) and the USDs (check_model ALL PASS).
- **No packages installed.**

## What v10 changes

| File | Change |
|---|---|
| `tools/make_snapshot.py`, `lib/snapshot.py`, `tools/_boot.py`, `tools/compare_structures.py` | robots r1 … r5 from cad/v4 (leg geometry, stance, two wheel axles) |
| `lib/stepping.py` | hip height and constant-speed pelvis start read from the snapshot's cad/v4 phase-1B plan (v9 typed a table) |
| `lib/contact.py`, `lib/margin_vec.py` | wheel contacts per axle (front + rear); the sole plate's corners are the `sole` zone (must never touch) |
| `lib/rl_env.py`, `lib/env_cfg.py`, `tools/run_gait.py`, `tools/play_rl.py` | both wheel bodies per foot (contact sensor `[LR]_.*wheel`); wheel normal force per foot = sum of its axles (critic input keeps its size) |
| `lib/foot_wheel.py` | rolling-resistance damping per axle with the foot's load shared by two axles |
| `lib/vec_controller.py` | **`flat_ground`** (v10 default): a flat foot stands on two axles, so the floor sets its pitch; its ankle uses the controller's own `hipknee` rule (no pelvis-pitch term, no integrator). With v9's flat loop r1 tipped over backward in the start-up (pelvis pitch 1.4 → 35° in 0.9 s, the ankles following the pelvis: positive feedback through the ground, as v1's `full` mode) |
| `lib/rl_env.py` `pelvis_shift_mm`, `--pelvis-shift` | the constant-speed pelvis line moved forward of the plan (below) |
| `lib/rl_env.py` reward | new terms: `sole` (flat feet: relu(\|pitch\| − 0.5°)/1°, w 0.5), `lean` (relu(\|pelvis − ankle midpoint\| − 12 mm)/5 mm, w 0.5), `pitch` ((pelvis pitch / 3°)², w 0.3). Slope checked (hard rule 10): r1 zero policy 20 s, sole −0.94 … 0, lean −0.26 … 0, pitch −0.06 … 0; all gated off in the start-up like `track` |
| `tools/validate.py` | new rows: sole-plate contact (never), sliding foot's sole parallel (p99 \|pitch\| < 1.5°, both axles down > 95 %), body lean (\|mean\| ≤ 4°) and pelvis pitch (< 3°) |
| `tools/play_rl.py`, `tools/train_rl.py` | `--pelvis-shift`; run config records `flat_ground`, `pelvis_shift_mm` |
| controller structure, PPO settings, observation (35) and action (6 × 4°) | unchanged |

## Rule-based fast gait (hard rule 7; zero policy in the RL env, 60 s, 1 env, latency 5–10 ms, 2.0 s cycle, step 40)

The four-wheel sliding foot now carries most of the weight; with the cad/v4 planned pelvis line the toe support of r1
was nearly unloaded (0–2.8 N of 3.9 N) and hopped 9 mm forward once per slide (slip 6.8 mm mean, slide 29 mm). Moving
the pelvis line forward loads the toe: per robot the smallest shift that keeps the slip < 4 mm without leaning more
than 4° (`runs/gait/*_zsh<shift>_<s>`):

| | r1 | r2 | r3 | r4 | r5 |
|---|---|---|---|---|---|
| Pelvis shift | +4 | +6 | +7 | +4 | 0 mm |
| Slide (target 40) | 36.3 | 37.1 | 37.0 | 36.4 | 35.1 mm |
| Support slip fwd max | 2.95 | 1.95 | 1.95 | 0.60 | 2.91 mm |
| Body lean mean | +2.8° | +3.0° | +3.1° | +3.5° | +3.4° |
| Sliding sole \|pitch\| p99 | 0.53° | 0.64° | 0.56° | 0.37° | 0.65° |
| Sole plate lowest | 1.71 mm (never touches) | | | | |
| ZMP margin min (measured) | 6.4 | 6.5 | 6.0 | 7.1 | 3.0 mm |

## Training

Same for the five robots and as v8 / v9: from v7 model_5089, action std reset to 0.1, 800 iterations, 4096 randomized
envs, 26 s episodes, 2.0 s cycle, O4n timing (v4 role swap from gait.yaml), step 40 mm, ease-in 6 s, preview 20 ms,
gate 4.2–5.0 s, joint-speed penalty 2, margin weight 20, pelvis shift per robot (above); rsl-rl-lib 5.5.1, Isaac Sim PhysX.
Final checkpoint `model_5888.pt` per robot (`runs/rl/*_s40_<s>`), ~50 min each.

## Results — the five robots (2026-11-01)

Final policy, 1 env, 60 s, no harness, no viewer, Isaac Sim PhysX dt 1 ms, latency 5–10 ms, no randomization
(`runs/gait/*_final_<s>`; validate / smoothness / zmp_margin / cycle_profile). Robustness: 64 envs, 60 s, full
randomization (train/CLAUDE.md), seed 7, random start phase (`runs/robustness/*_rob_<s>`, zero policy `*_robzero_<s>`).
ZMP from the measured CoM acceleration, margin to the support polygon (+ = inside). Lateral drift = lateral displacement
per m backward from 10 % of the run to the end (+ = toward +X). Side-by-side: `runs/analysis/structures/walk_r1_r5.gif`,
plots `runs/analysis/structures/compare_*.png` (zero policy: `structures_zero/`).

| | r1 | r2 | r3 | r4 | r5 | Criterion |
|---|---|---|---|---|---|---|
| Standing 60 s / robustness standing rate | ✔ / 100 % | ✔ / 100 % | ✔ / 100 % | ✔ / 100 % | ✔ / 100 % | ≥ 90 % |
| Slide mean (min) / L-R difference | 41.2 (38.6) / 8.1 % | 40.6 (37.7) / 10.0 % | 44.3 (41.1) / 9.2 % | 40.7 (35.7) / **17.8 %** | **34.7** (29.5) / **22.1 %** | > 36 mm / < 10 % |
| Backward distance 60 s (robustness mean) | 1442 (1436) | 1462 (1465) | 1434 (1428) | 1421 (1414) | 1250 (1254) mm | — |
| Support slip fwd / back max | 1.02 / 0.29 | 0.36 / 1.01 | 0.86 / 0.49 | 0.80 / 0.84 | 0.65 / 0.39 mm | < 4 mm |
| **Sliding sole \|pitch\| p99 (max) / both axles down** | **0.02° (0.07)** / 100 % | 0.31° (0.36) / 100 % | 0.09° (0.32) / 100 % | **1.52°** (2.16) / 98.2 % | 1.36° (1.67) / 97.5 % | < 1.5° / > 95 % |
| Sole plate lowest (never touches) | 1.66 mm | 1.69 | 1.69 | 1.44 | 1.55 | > 0.5 mm |
| Body lean mean (range) | +1.6° (+0.7 … +10.3 mm) | +1.3° | +1.8° | +2.2° | +2.6° | ≤ 4° |
| Pelvis pitch range | −0.7 … +1.7° | +0.1 … +2.6° | −0.9 … +1.8° | −1.8 … +2.8° | −0.3 … +1.9° | < 3° |
| **Measured ZMP margin min / p1 / time < 10 mm** | 2.0 / 5.8 / 3.9 % | 0.8 / 4.7 / 4.7 % | 3.4 / 6.3 / 3.9 % | 1.2 / 5.3 / 5.6 % | 3.2 / 6.5 / 3.0 % | ≥ 10 mm |
| ZMP margin median | 17.3 | 17.4 | 18.7 | 15.8 | 15.8 mm | — |
| Static CoM margin min fa / lat | 11.4 / 23.5 | 10.7 / 21.9 | 10.6 / 22.1 | 10.3 / 14.7 | 11.3 / 16.7 mm | (reported) |
| Tracking max | 3.8° | 3.2° | 2.9° | 4.1° | 3.0° | < 5° |
| Torque p99 worst / joint speed p99 | 0.095 / 230 | 0.103 / 213 | 0.099 / 233 | 0.136 / 230 | 0.114 / 236 | ≤ 0.62 N·m / < 307°/s |
| Pelvis speed CoV | 0.31 | 0.41 | 0.46 | 0.38 | 0.22 | — |
| Lateral drift / heading | −22 mm/m / −1.3° | +49 / +2.8° | −25 / −1.4° | −30 / −1.7° | −52 / −3.0° | — |
| zero policy: robustness / ZMP min / drift | 100 % / 6.6 / −68 | 100 % / 6.2 / −55 | 100 % / 6.0 / −28 | 100 % / 7.2 / −117 | 98.4 % / 3.8 / +28 | — |

Findings:
1. **The new gait requirements hold on all five**: the sole plate never touches (lowest 1.4–1.7 mm against 1.75
   designed), the sliding sole stays parallel (r1–r3 p99 ≤ 0.31°; r4 / r5 rock up to 1.5–2.2° on the rear axle), the
   support stands on its toe with < 1.1 mm slip, the body leans 1.3–2.6° and the pelvis pitches < 3°. RL also removed
   1–1.5° of the rule-based lean.
2. **No robot meets ZMP ≥ 10 mm over the whole cycle.** All dips are in the role swap (half-cycle phase 0.8–0.9 =
   `transfer` → `raise`): the margin is ≥ 10 mm 94–97 % of the time, median 16–19 mm, but drops to 1–3 mm for ~40 ms
   each swap. Same failure as v9's best (fwf14 7.7 mm), now shorter and confined to the swap.
3. **r1 and r3 pass every other acceptance row**; r2 is at the symmetry limit (10.0 %) and drifts most to +X;
   r4 (wide stance) fails symmetry and sole flatness; r5 (short heel, most lean) fails slide length and symmetry.
4. **Recommended: r1** (compact, shortest foot 62 mm = 0.34 × leg, flattest sole, smallest drift) or **r3** (long
   shank, best ZMP p1 and median, longest slide, lowest CoM acceleration). Next: make the swap's ZMP the target
   (ZMP-margin reward / a longer `transfer` keyframe) on r1 and r3.

## Frozen (2026-11-02)

The user chose **r1 and r3** as the development focus (r2, r4, r5 kept for reference) and started train/v11 to make
the step longer, the cadence faster and the dynamic (ZMP) margin larger. Analysis after the results above (reported to the
user, not acted on in v10): the margin is lost only at the role swap; at `raise` the new support foot's toe pad lies
between the front foot's two axles, so the support polygon spans only the front foot's axle spacing (30–33 mm
fore-aft, r1–r5), while the CoM is still decelerating from the roll-back surge of `transfer` (0.36–0.52 m/s² at phase
0.425; v7 had finished decelerating). Per-bin decomposition: scratch script `zmp_decomp.py` on the final runs.
Report with charts: https://claude.ai/artifact/XRWUENpGxyFiuiQN2kYN9S

---

# Inherited from v9 / v8 (unchanged below unless stated above)

## train/v8 — v7 control architecture on the cad/v2 wheeled forefoot feet (fw4 / fw9 / fw14), compared

- **Parent:** v7 (frozen 2026-10-25 at 0c3c430). Copied from v7 without `runs/`; v7's final policy (track A,
  `v7/runs/rl/20261023-202243_a4_gate/model_5089.pt` + its `config.json`) copied to `runs/init/` as the start point.
- **Why (user, 2026-10-30):** "continue the v7 control architecture, train the new structures, compare the stability of
  each structure". The structures are cad/v2's wheeled forefoot feet (cad/v2 README): one-way wheels Ø 12 mm at
  **+4 (fw4) / +9 (fw9) / +14 mm (fw14)** ahead of the ankle, toe 62 mm, TPU toe pad 18 mm, PTFE heel skid.
- **Snapshot (new, cad/v2):** `tools/make_snapshot.py` → `snapshot/robot.yaml`, `gait.yaml` (cad/v2 as is),
  `phase1.json`, and per structure `robot_<s>.yaml` / `gait_<s>.yaml` in the v1–v7 layout (foot variant named
  `wheel`) + the USD (`train/assets`, cad v2, check_model ALL PASS: fw4 388.5 g, fw9 389.8 g, fw14 392.0 g).
- **No packages installed.**

## What v8 changes

| File | Change |
|---|---|
| `lib/snapshot.py` | structure chosen by `MOONWALK_STRUCTURE` (fw4 / fw9 / fw14): `robot_<s>.yaml`, `gait_<s>.yaml`, USD `*_<s>_*g` |
| `tools/_boot.py` | `--structure` sets `MOONWALK_STRUCTURE` before any lib import; default = the structure in the run config of `--checkpoint` / `--resume` |
| `tools/train_rl.py` | run `config.json` records `structure` |
| `lib/stepping.py` | per structure and step (16 / 24 / 32 / 40 / 50 mm): hip height + constant-speed pelvis start (cad/v2 analysis, O4n times, knee ≥ 15°); table in the docstring |
| `lib/gait_fsm.py` | hip height from `stepping.hip_height_for(step)` when a step is given (v7: gait.yaml's single hip height) |
| `tools/make_snapshot.py` | new; also a train-side gait change: **standing in the `switch` state** (wheels + toe-pad rear edge, as v1's wheel foot) instead of cad/v2's flat standing, H / pelvis y per structure |
| `tools/validate.py` | phase-1 reference from `snapshot/phase1.json` (v7 bug: path `cad/out/` gone since cad/ is versioned, and a missing file blanked the whole static-margin row; v7's own results are unaffected, it had the file) |
| `tools/compare_structures.py` | new: overlays the cycle profiles (margins, torques, angles) and trajectories of fw4 / fw9 / fw14 (version rule 7) |

### Why the start-up / hip height changed (rule-based gait, 1 env, latency 10 ms, 4 s cycle)

1. Standing flat (cad/v2 phase 1B pose), every structure fell in the 2 s start-up: (a) with the v7 flat loop on both
   standing feet, the ankles followed the pelvis pitch and the robot tipped over backward in the stand hold; (b) the
   rising foot rolls through 0–10° on its wheels only. A two-stage start-up and no flat loop in the start-up fixed fw9 /
   fw14 but not fw4 (CoM 14 mm from the front of a heel-to-wheel polygon). **Standing in `switch` (as v1) fixed all
   three with the v7 start-up and the v7 controllers unchanged**; those two experiments were reverted.
2. With the snapshot's hip height (172–174 mm) and the constant pelvis far forward, the slider at the end of the slide
   was out of the controller's IK reach (99.5 % of the leg = knee ≈ 11.5°). The per-step hip height in `stepping.py`
   keeps the knee ≥ 15°.

### Checks

- `check_model` (train/assets, Isaac Sim PhysX): ALL PASS for the three USDs.
- **Slow rule-based gait** (hard rule 7; 4 s, O4n, constant pelvis, static step fw4 24 / fw9 16 / fw14 16 mm, 60 s,
  1 env, latency 10 ms): all three stand 60 s; slide 23.0 / 15.7 / 15.1 mm; tracking max 4.6 / 4.1 / 3.8°; joint speed
  p99 ≤ 151 °/s; torque p99 ≤ 0.134 N·m. **Static margin briefly negative in the weight transfer** (min fore-aft
  −6.4 / −6.3 / −2.9 mm): after `transfer` the old support foot should stay at the switch angle (wheels + pad edge), but
  its wheels lift 0.6–1.3 mm and both feet stand on their toe pads only, with the CoM behind them; it recovers at the
  swap. fw14 L/R slide differs 26 %. The feet also roll back up to 15–16 mm while loaded in the transfer (the one-way
  clutch allows backward rolling — train/CLAUDE.md "unresolved risk"), so the robot travels more than step × cycles.
- **Fast rule-based gait (zero policy, RL env)**: 2.0 s, O4n, ease-in 6 s, preview 20 ms, 60 s, latency 10 ms: all
  three stand 60 s at step 40 and 24 mm.
- **Hard rule 3** (fw14, step 40, 2.0 s, ease-in 6 s, preview 20 ms, latency 10 ms, 24 s): run_gait 487.62 mm, RL env
  zero policy 489.18 mm — **not bit-identical** (v7 was). The measured states agree until t = 1.56 s, where the first
  difference is 3e-8 rad in one ankle target (the RL reference table is float32, the single-env controller float64);
  contact dynamics amplify it to 0.3 % in 24 s. Judged equivalent.
- **Reward check** (fw14, step 40, 1024 randomized envs): every term differs between zero and random policy; with the
  zero policy the margin term is already −11.0 per step (margin < 10 mm 22 % of the time).

## Training

Same for the three structures (v7 track A settings, step 40 mm instead of 50 — fw14 cannot reach 50): from v7
model_5089, action std reset to 0.1, 800 iterations (→ model_5888), 4096 randomized envs, 26 s episodes, 2.0 s cycle,
O4n, ease-in 6 s, preview 20 ms, gate 4.2–5.0 s, joint-speed penalty 2, margin weight 20; rsl-rl-lib 5.5.1, Isaac Sim
PhysX. 46–50 min each (2026-10-30/31). Runs: `runs/rl/20261030-223644_s40_fw4`, `20261030-232514_s40_fw9`,
`20261031-001228_s40_fw14`.

## Results — stability of the three structures (2026-10-31)

Conditions: **RL** = model_5888 of each structure; **zero** = the same env with a zero policy (= the rule-based
controller). 2.0 s cycle, step 40 mm, O4n, ease-in 6 s, preview 20 ms. Single env: 60 s, no harness, no viewer, latency
random 5–10 ms, no randomization (`runs/gait/*_final_<s>`, `*_zero_<s>`; tools validate / smoothness / zmp_margin /
cycle_profile). Robustness: 64 envs, 60 s, full randomization (train/CLAUDE.md list), seed 7
(`runs/robustness/rl_random_64env_*_rob_<s>`, `*_robzero_<s>`). Steady state = after the first two half cycles.

| | fw4 RL | fw9 RL | fw14 RL | fw4 zero | fw9 zero | fw14 zero |
|---|---|---|---|---|---|---|
| Stands 60 s (1 env) | ✔ | ✔ | ✔ | ✔ | ✔ | ✔ |
| Robustness standing rate (64 env) | **100 %** | **100 %** | **100 %** | 100 % | 100 % | 100 % |
| Backward distance 60 s (1 env / 64-env mean) [mm] | 1152 / 1160 | 1050 / 1051 | 1021 / 1018 | 1356 / 1286 | 1340 / 1315 | 1335 / 1313 |
| Slide per step (target 40, > 36) [mm] | 38.5 ✔ | 35.4 ✘ | 34.7 ✘ | 42.0 | 41.8 | 41.2 |
| L/R slide difference | 2.9 % | 0.6 % | 0.0 % | 0.4 % | 0.2 % | 0.3 % |
| **Static margin min fa / lat (validate)** [mm] | **11.5 / 13.8** | **8.8 / 12.1** | **6.2 / 13.0** | CoM out | CoM out | CoM out |
| Time with margin < 10 mm | 0 % | 0 % | 0.8 % | 21.6 % | 19.0 % | 23.1 % |
| **ZMP margin min / time < 10 mm** | **9.1 mm / 0.5 %** | 6.4 mm / 3.2 % | 4.8 mm / 2.9 % | out / 17 % | out / 15 % | out / 18 % |
| CoM acceleration RMS [m/s²] | 0.159 | 0.189 | 0.193 | 0.665 | 0.597 | 0.512 |
| Robustness margin median / worst env [mm] | 11.1 / −20 | 8.9 / 6.9 | 5.5 / −9.8 | −49 / −54 | −48 / −55 | −46 / −54 |
| Pelvis speed CoV / time moving forward | 0.125 / 0 % | 0.122 / 0 % | 0.271 / 0 % | 1.63 / 36 % | 1.07 / 15 % | 0.94 / 9 % |
| Pelvis pitch / roll rate RMS [°/s] | 4.4 / 0.7 | 7.7 / 0.4 | 12.6 / 0.5 | 19.9 / 11.5 | 13.9 / 10.5 | 11.1 / 9.4 |
| Slide pause ratio (1 = none) | 0.95 | 0.89 | 0.75 | 0.42 | 0.57 | 0.63 |
| Foot roll-back in the transfer (max) [mm] | 12.1 | 11.5 | 12.9 | 14.7 | 13.5 | 14.1 |
| Support slip fwd / back max [mm] | 0.46 / 0.25 | 0.58 / 0.32 | 0.75 / 0.08 | 0.29 / 2.03 | 0.68 / 1.22 | 0.88 / 1.12 |
| Lateral drift (per m backward) / heading | 3 mm/m / +0.1° | 54 mm/m / +3.0° | 64 mm/m / +3.5° | 55 / +2.6° | 48 / +2.4° | 72 / +3.9° |
| Tracking error max (p99) | 5.2° (4.9) ✘ | 5.4° (4.3) ✘ | 5.6° (4.3) ✘ | 5.6° (3.7) ✘ | 3.6° (2.6) | 3.1° (2.4) |
| Torque p99 max [N·m] (≤ 0.62; rms ≤ 0.216) | 0.143 | 0.141 | 0.221 | 0.229 | 0.197 | 0.186 |
| Joint speed p99 max [°/s] (< 307) | 269 | 271 | 279 | 308 ✘ | 287 | 271 |

"CoM out" = the CoM's Y or X line misses the support polygon in some steps (validate prints −1000; it happens in the
transfer, when the old support's wheels lift and both feet stand on their toe pads only — see Checks above).

**Findings**

- **All six configurations stand in every test**, including 64 randomized envs (no falls at all), so standing rate does
  not separate the structures; the margins do.
- **The RL residual is what makes the gait statically stable**: with the zero policy the CoM leaves the support polygon
  in every structure (~20 % of the time below 10 mm); the policy keeps it inside for the whole cycle and cuts the CoM
  acceleration by 3×, the pelvis pitch rate by 2–4× and the roll rate by 15–25×, and removes the pelvis' forward
  motion. The price is a shorter slide (−3.5 / −6.4 / −6.5 mm): only fw4 still meets > 90 % of the 40 mm step.
- **Stability ranks with the wheel position, fw4 > fw9 > fw14**, as phase 1 predicted (15.4 / 13.3 / 11.2 mm): static
  margin 11.5 / 8.8 / 6.2 mm, ZMP margin 9.1 / 6.4 / 4.8 mm, robustness median 11.1 / 8.9 / 5.5 mm. The binding margin is
  **back** (CoM behind the toe-raised support) around the transfer and swap (cycle plots). The further forward the
  wheels, the shorter the support polygon behind the CoM.
- **fw4 is the only structure that meets the static-margin criterion (≥ 10 mm) under RL**, and it is also the straightest
  (3 mm/m lateral, heading 0.1°) and steadiest (pelvis CoV 0.125, pitch rate 4.4 °/s). One robustness env reached −20 mm
  once; its median env keeps 11.1 mm.
- **fw9 and fw14 drift to the right** (54 / 64 mm per metre, heading +3.0 / +3.5°, growing quadratically in time: a
  steady yaw), and fw14's ankle torque is asymmetric (L p99 0.22 vs R 0.16 N·m).
- All torques are far below the limits (p99 ≤ 0.23 N·m); the binding constraint is balance, not torque, as in phase 1.
- Not passing: joint tracking max 5.2–5.6° under RL (knee / ankle, criterion < 5°; p99 ≤ 4.9°); slide distance for fw9 /
  fw14 under RL; static margin < 10 mm for fw9 / fw14 under RL.

Plots (version rule 7) — per run in its folder (`cycle_margin.png`, `cycle_torque.png`, `cycle_angle.png`,
`trajectory.png`) and overlaid for the three structures by `tools/compare_structures.py` in
`runs/analysis/structures/` (RL) and `runs/analysis/structures_zero/` (zero policy). Video (rule 6):
`runs/gait/*_gif_<s>/walk_wheel.gif` (20 s each) and side by side `runs/analysis/structures/walk_fw4_fw9_fw14.gif`.


## Frozen (2026-10-31)

The user judged none of the three structures acceptable: the PTFE heel skid touches the floor while the foot slides,
whereas a real moonwalk keeps the heel off the floor with both feet on the forefoot / toes. cad/v3 (forefoot wheels,
heel never touching, dynamic stability criterion) and train/v9 follow.

---

# Inherited from v7 (unchanged below unless stated above)

# train/v7 — longer steps, crisper swap: v6 RL residual policy with a larger step and a higher slide share (wheel foot)

- **Parent:** v6 (frozen 2026-10-23 at commit eebd803). Copied from v6 without `runs/`; v6's final policy
  (`v6/runs/rl/20261016-152442_s5_c2.0_pv20/model_3693.pt` + its `config.json`) copied to `runs/init/` as the start point.
- **Why (user, 2026-10-23):** v6 is stable but does not look enough like a moonwalk next to `~/Desktop/bipedal`; the main
  cause found was the short slide (40 mm = 0.59 foot lengths, the feet never pass each other; bipedal ~1.8) and the
  slower tempo relative to leg length. Goal: larger step and faster tempo, so the swap is crisper and the slide takes a
  larger share of the cycle; toe-raise angle unchanged (18°, the toe-pad wedge); pelvis as steady as possible.
- **Snapshot unchanged** (same robot.yaml / gait.yaml / USD as v1–v6). No packages installed.

## What v7 changes (so far)

| File | Change |
|---|---|
| `lib/timing.py` | presets `S80` (slide 80 % of the half cycle, swap 20 %) and `S85` (85 / 15 %): same keyframe sequence and foot states as O4n, transfer at 40 % and raise at 70 % of the swap |
| `lib/rl_env.py`, `tools/train_rl.py` | joint-speed penalty `w_jspeed` (default 0 = v6), `--w-jspeed` |
| `tools/train_rl.py`, `tools/play_rl.py` | `--step-mm`, `--timing` (play_rl defaults to the checkpoint run's values; the run's gate is reused only if cycle, ease-in, step and timing all match) |
| `tools/steady_training_stats.py` | planned speed from the run's `step_mm` (v6 bug: fixed at 40 mm, so `v_ratio` is wrong for any other step; v6's own results are unaffected, its step was 40 mm); `--allow-falls N` accepts runs with at most N falls (each fallen env leaves the synchronous reset schedule; b1 had 1 fall in 4096 envs x 500 it.) |

Checks: zero policy through the RL env at step 50, O4n, 2 s, ease-in 6 s, preview 20 ms, latency 10 ms = `run_gait.py`
with the same options bit for bit (527.086 mm in 24 s). Reward check (1024 randomized envs, 8–14 s): every term differs
between zero and random policy (track 0.54 / 0.22, stall −1.33 / −4.99, margin −0.39 / −1.94, …).

## Step 1 — rule-based feasibility sweep

24 s, 1 env, no harness, no viewer, Isaac Sim PhysX, wheel foot, latency 10 ms, nominal; v6 settings (clock ease-in 6 s,
preview 20 ms), zero policy. Swap = (1 − slide share) × half cycle.

| Step | Timing (slide share) | Cycle | Swap | Joint speed p99 | Tracking max | Stop (< 2 mm/s) | CoV | Pitch rate RMS | Margin < 10 mm |
|---|---|---|---|---|---|---|---|---|---|
| 40 | O4n (72 %) | 2.0 s | 0.28 s | 270 °/s | 7.8° | 25.2 % | 1.26 | 10.2 °/s | 21.3 % |
| 40 | S80 (80 %) | 2.0 s | 0.20 s | **354 °/s ✘** | 11.1° | 18.5 % | 0.82 | 17.0 °/s | 12.2 % |
| 40 | S85 (85 %) | 2.0 s | 0.15 s | **436 °/s ✘** | 15.6° | 19.1 % | 1.35 | 22.8 °/s | 6.7 % |
| 50 | O4n (72 %) | 2.0 s | 0.28 s | 278 °/s | 7.8° | 21.0 % | 1.02 | 11.3 °/s | 18.4 % |
| 50 | S80 (80 %) | 2.0 s | 0.20 s | **371 °/s ✘** | 10.8° | 9.0 % | 0.67 | 17.6 °/s | 15.6 % |
| 50 | S85 (85 %) | 2.0 s | 0.15 s | **436 °/s ✘** | 15.6° | 21.6 % | 1.18 | 21.6 °/s | 8.7 % |
| 50 | S80 (80 %) | 2.5 s | 0.25 s | 275 °/s | 9.3° | 19.3 % | 0.95 | 11.8 °/s | 15.0 % |
| 50 | S80 (80 %) | 2.8 s | 0.28 s | 245 °/s | 8.3° | 24.2 % | 1.05 | 8.6 °/s | 13.0 % |
| 60 | any | 2.0 s | — | — | — | — | — | — | — |

- **Step 60 mm is out of reach**: the leg IK fails (reach 151.3 mm > 99.5 % of thigh + shank) at the gait.yaml hip
  height 174.3 mm. A longer step would need a lower hip (more knee bend), a gait.yaml / posture change.
- **The swap cannot get shorter than ~0.25 s**: the joint speed (ankle, knee) scales with 1 / swap time; a 0.20 s swap
  needs 354–371 °/s, above the 307 °/s limit (70 % of no-load), and the ±4° residual cannot change that.
- So "faster tempo" and "higher slide share / crisper swap" compete. The user chose to train both and compare:
  **A** step 50, O4n, 2.0 s (pelvis 25 mm/s, slide 72 %, swap 0.28 s) and **B** step 50, S80, 2.5 s (pelvis 20 mm/s,
  slide 80 %, swap 0.25 s).

## Step 2 — RL

| Stage | Settings | Start | Run | Result |
|---|---|---|---|---|
| a1 | step 50, O4n, 2.0 s, ease-in 6 s, preview 20 ms | v6 model_3693 | `runs/rl/20261023-150618_a1_s50_O4n`, 500 it., 54.0 min → model_4192 | see below |
| b1 | step 50, **S80, 2.5 s**, ease-in 6 s, preview 20 ms | a1 model_4192 | `runs/rl/20261023-160733_b1_s50_S80_c2.5`, 500 it., 54.5 min → model_4691 | see below |
| a2 | as a1 + joint-speed penalty (w 2) | a1 model_4192 | `runs/rl/20261023-171337_a2_jspeed`, 300 it., 33.0 min → model_4491 | joint speed fixed |
| b2 | as b1 + joint-speed penalty (w 2) | b1 model_4691 | `runs/rl/20261023-174650_b2_jspeed`, 300 it., 32.7 min → model_4990 | joint speed fixed |
| a3 | as a2, margin weight 5 → 20 | a2 model_4491 | `runs/rl/20261023-185217_a3_margin20`, 300 it., 33.2 min → model_4790 | start-up dip 7.8 mm |
| b3 | as b2, margin weight 20, ease-in 8 s | b2 model_4990 | `runs/rl/20261023-192545_b3_margin20_R8`, 300 it., 32.6 min → model_5289 | start-up dip 7.4 mm |
| a4 | as a3, gate **4.2–5.0 s** | a3 model_4790 | `runs/rl/20261023-202243_a4_gate`, 300 it., 32.9 min → **model_5089 (track A final)** | all pass |
| b4 | as b3, gate **4.5–5.5 s** | b3 model_5289 | `runs/rl/20261023-205624_b4_gate`, 300 it., 32.3 min → **model_5588 (track B final)** | all pass |

**a3 / b3** (60 s, 1 env, latency 10 ms): a3 steady p1 margin 13.6 / 13.1 mm, start-up dip 7.8 mm for 0.12 s at ~5.4 s,
joint speed p99 267 °/s, CoV 0.057, pitch / roll 1.45 / 0.35 °/s; b3 dip 7.4 mm for 0.18 s at ~6.3 s (its pre-gate dip is
gone with the 8 s ease-in), joint speed 274 °/s, CoV 0.063, pitch / roll 1.41 / 0.62 °/s. The heavier margin weight did
not remove the dip right after the gate starts opening.

**Gate before the ease-in swaps** (evaluation only): a3 with gate 4.2–5.0 s → margin min after the start-up **10.6 mm**,
no step < 10 mm; b3 (8 s ease-in) gate 5.0–6.0 → 9.4 mm, **4.5–5.5 → 10.9 mm**, 4.0–4.8 → 10.9 mm. With the slow
ease-in, the policy at full strength carries the first ease-in swaps better than a half-open residual. a4 / b4
fine-tune with these gates so the checkpoints are trained with the gate they are evaluated with.

**a2 / b2** (60 s, 1 env, latency 10 ms, nominal): joint speed p99 299 → **274 °/s** (a) and 314 → **283 °/s** (b);
|τ| / available max 53 → 41 % (a), 65 → 46 % (b); pelvis a 25.1 mm/s, CoV 0.049, p1 +22.2, pitch / roll 1.46 / 0.40 °/s;
b 20.0 mm/s, CoV 0.059, p1 +16.8, pitch / roll 1.42 / 0.83 °/s. Start-up margin dips remain (a2 7.7 mm for 0.1 s at
~5.4 s; b2 ≈ 0 mm for 0.03 s at ~5.3 s, before the gate, and ~6.8 s).

**Where the start-up dips come from** (evaluation only, no retraining): a longer ease-in (8 / 10 s, gate re-derived)
moves the dip to just after the gate opens (a2: 6.8 / −29 mm; b2: 7.1 / 7.2 mm); opening the gate mid-slide instead
(a2 5.75–6.1 s, b2 6.08–6.5 s or 6.86–7.4 s with 8 s ease-in) moves it to the rule-based swap before the gate (7.3 /
−0.4 / 7.0 mm). The rule-based swaps during the ease-in dip on their own, and the policy, which must carry them, is
barely pushed to: the margin penalty for a 0.1 s dip is ~1 % of the episode reward. a3 / b3 raise w_margin to 20 (active
only below 12 mm, which the steady gait never reaches); b3 also eases in over 8 s so its first, rule-based swap is slow
enough.

**a1** (60 s, 1 env, latency 10 ms, nominal; `runs/gait/*a1_lat10`): stands 60 s; slide 49.4 mm; pelvis **25.0 mm/s**,
stop / forward 0 %, CoV **0.051**, slowest 1 % +22.1 mm/s, pitch rate RMS 1.57 °/s, roll 0.60 °/s; tracking max 3.73°;
torque p99 ≤ 0.111 N·m, no saturation; |τ| / available max 53 % (left knee); joint speed p99 **299 °/s (97 % of the
limit)**; support slip 0.14 / 0.13 mm; steady margin never < 10 mm, but fore-aft 8.0 mm for 0.09 s at t ≈ 5.4–5.5 s
(second half cycle of the 6 s ease-in, while the gate opens).

**b1** (same conditions; `runs/gait/*b1_lat10`): stands 60 s; slide 49.8 mm; pelvis 20.0 mm/s, stop / forward 0 %,
CoV 0.054, slowest 1 % +17.6 mm/s, pitch rate RMS 1.43 °/s, roll 1.02 °/s; tracking max 3.65°; |τ| / available max 65 %
(left ankle); support slip 0.00 / 0.34 mm; steady margin never < 10 mm, start-up dips to ~0 mm for 0.03 s at t ≈ 5.3 s
and 6.8 s. **Joint speed p99 314 °/s > 307 °/s ✘** (the rule-based gait alone: 275 °/s): the policy's corrections
speed the ankle up during the 0.25 s swap.

**Joint-speed penalty** (`RewardCfg.w_jspeed`, `jspeed_free_deg_s` 260): − mean over joints of
(relu(|joint speed| − 260 °/s) / 50 °/s)², capped at 5; 0 below 85 % of the acceptance limit. Reward check (S80, 2.5 s,
1024 randomized envs, w 1): zero −0.015, random −0.065 per step. a2 / b2 fine-tune with w 2.

## Result: track A vs track B (both final, 2026-10-23)

**Final: track A** (user choice 2026-10-25): `runs/rl/20261023-202243_a4_gate/model_5089.pt`. Track B stays below as a comparison.
Technical report (Claude Docs): https://claude.ai/artifact/VdzyeVNw729xX7xn5JwTjQ ; comparison GIFs v4–v7 A (+ bipedal v2) in
`runs/analysis/compare_gif/` (not in git).

60 s, 1 env, no harness, no viewer, Isaac Sim PhysX dt 1 ms, control 100 Hz, wheel foot, nominal parameters, latency random
5–10 ms per reset. A = `runs/gait/wheel_20261023-212936_a_final_accept`, B = `wheel_20261023-215335_b_final_accept`;
v6 = `v6/runs/gait/wheel_20261016-154822_final_accept`. Pelvis metrics: `tools/smoothness.py` (same code for all).

| Item | Criterion | v6 (40 mm, 2.0 s, slide 72 %) | **A** (50 mm, 2.0 s, slide 72 %) | **B** (50 mm, 2.5 s, slide 80 %) |
|---|---|---|---|---|
| Stand 60 s | no fall | ✔ | ✔ | ✔ |
| Slide per step | > 90 % of target | 38.7 / 40 mm | 49.4 / 50 mm | 49.6 / 50 mm |
| Slide ÷ foot length (68 mm) | — | 0.57 | 0.73 | 0.73 |
| Swap duration | — | 0.28 s | 0.28 s | **0.25 s** |
| L/R slide difference | < 10 % | 1.7 % | 2.6 % | 2.5 % |
| Static margin min after start-up (fa / lat) | ≥ 10 mm | 11.5 / 12.7 mm | 11.9 / 12.8 mm | 10.2 / 13.1 mm |
| Dynamic (ZMP) margin min / time < 10 mm | — | 9.9 mm / 0.18 % | 9.2 mm / 0.49 % | 8.5 mm / 0.39 % |
| Tracking max | < 5° | 3.37° | 4.17° | 4.24° |
| Torque RMS / p99, saturation | ≤ 0.216 / ≤ 0.62 N·m, < 2 % | 0.047 / 0.110, 0 % | 0.047 / 0.105, 0 % | 0.046 / 0.113, 0 % |
| Max \|τ\| ÷ available torque | — | 57 % | 41 % | 40 % |
| Joint speed p99 | < 307 °/s | 287 °/s | 267 °/s | 272 °/s |
| Support slip fwd / back | < 4 mm | 0.04 / 0.14 mm | 0.04 / 0.04 mm | 0.00 / 0.11 mm |
| Pelvis mean backward speed | — | 19.8 mm/s | **25.1 mm/s** | 19.9 mm/s |
| Stop / forward time | → 0 | 0 / 0 % | 0 / 0 % | 0 / 0 % |
| Pelvis speed CoV | — | 0.059 | **0.048** | 0.054 |
| Slowest 1 % speed (p1) | — | +17.9 mm/s | **+22.9 mm/s** | +17.2 mm/s |
| Pelvis pitch / roll rate RMS | — | 1.45 / 0.45 °/s | 1.23 / 0.56 °/s | **1.16 / 0.41 °/s** |
| Slide pause ratio (1 = slider never slows) | — | 0.89 | 0.80 | 0.83 |
| Lateral drift (single sample) | — | −3.2 mm/m | +13.3 mm/m | +12.4 mm/m |

**Robustness** (64 envs, 60 s, randomized as v5/v6, seed 7): A 64/64 stand, stop 0.35 % mean (max 0.41 %), forward
0.29 %, steady margin min median 11.1 / worst 9.9 mm, first cycle 15.3 / 12.7 mm, backward 1393–1523 mm. B 64/64,
stop 0.75 % (max 1.11 %), forward 0.02 %, steady margin median 10.5 / worst 1.8 mm (one env), first cycle 15.6 / 12.4 mm,
backward 1081–1173 mm.

**Videos:** full body `runs/gait/*_a_gif/`, `*_b_gif/`; feet close-up (camera 0.30 m away, 5 cm high) `*_a_gif_feet/`,
`*_b_gif_feet/` (`play_rl.py --cam-dist --cam-z --cam-target-z`).

Both tracks: training total from v6's policy A 500 + 300 + 300 + 300 = 1400 it. (153 min), B (from A's a1) 500 + 300 + 300
+ 300 = 1400 it. (152 min) plus a1 (54 min).

---

# Inherited from v6 (unchanged below unless stated above)

- **Parent:** v5 (frozen 2026-10-16 at commit c055028). Copied from v5 without `runs/`; v5's final policy
  (`v5/runs/rl/20261010-040257_r3_ft_gate/model_1598.pt` + its `config.json`) copied to `runs/init/` as the start point.
- **Why (user, 2026-10-16):** v5 RL's smoothness, pelvis motion and sway meet the user's standard, but the motion is too
  slow (4 s cycle, 10 mm/s), so the whole still does not look continuous. Goal: start from v5 RL and speed the motion up
  so the whole performance is more continuous.
- **Snapshot unchanged** (same robot.yaml / gait.yaml / USD as v1–v5). No packages installed.

## What v6 changes

| File | Change | At a 4 s cycle |
|---|---|---|
| `lib/rl_env.py` | `cycle_s` option (None = gait.yaml 4 s). Cycle-dependent settings derived when left at None: speed target = step / cycle, bell width 0.8×, stall threshold 0.4×; standing hold 0–1 cycle; residual gate starts 0.05 s after the first half cycle ends (rounded up to 0.1 s), 1 s long. Resolved values are written back into the cfg (so `config.json` records them) | identical to v5 final (10 / 8 / 4 mm/s, hold 0–4 s, gate 3.9–4.9 s) |
| `lib/rl_env.py`, `lib/ref_table.py` | `ramp_s` option: cycle-clock ease-in after the start-up (GaitFSM already had it; v5 fixed 1 s). Speed reward target and stall threshold are scaled by the planned clock speed d tc/dt (`RefTable.clock_speed`), so the slow ease-in is not penalised as stopping | identical in steady state (clock speed 1); during v5's 1 s ease-in the target is now the planned (lower) speed |
| `lib/vec_controller.py`, `lib/rl_env.py` | `preview_ms`: rule-based reference read ahead after the start-up (servo-lag lead); the controller also returns `tgt_now` (targets from the current tick) | preview 0 = v5 |
| `tools/train_rl.py` | `--cycle`, `--hold-max`, `--ramp-s`, `--preview-ms` | — |
| `lib/rl_env.py` (logging) | `metric/steady_*`: v_back, stall, forward, margin, per-step reward on envs past start-up + ease-in + one cycle; `metric/steady_frac` | logging only |
| `tools/steady_training_stats.py`, `tools/zmp_margin.py`, `tools/dynamic_torque.py` | steady-gait training curves from logs; dynamic (ZMP) vs static margin; actual torque per cycle bin with the speed-dependent available torque | analysis only |
| `tools/play_rl.py` | `--cycle`, `--ramp-s`, `--preview-ms` (default: the checkpoint run's values, else 4 s / 1 s / 0); `q_plan` = plan at the current tick (`tgt_now`); the checkpoint's gate is used only when its cycle matches, else derived; first-cycle / steady split uses the cycle time instead of a fixed 4 s | — |

Check (hard rule 3): `play_rl.py --zero-policy --cycle 3.0 --latency-ms 10` = `run_gait.py --cycle 3.0 --latency-ms 10`
bit for bit (backward 939.508 mm both). Reward check at 3.0 s (1024 envs, randomized, 8–14 s): every term differs
between the zero and the random policy (track 0.51 / 0.10, stall −0.61 / −4.67, margin −0.08 / −2.65, …).

## Step 1 — the rule-based v5 controller at shorter cycles (hard rule 7)

60 s, 1 env, no harness, no viewer, Isaac Sim PhysX dt 1 ms, control 100 Hz, wheel foot, step 40 mm, servo latency
10 ms fixed, nominal parameters, v5 rule-based controller (zero policy). Pelvis metrics from `tools/smoothness.py`
(steady state = from the 2nd half cycle; 0.1 s moving average).

| Cycle | Stand 60 s | Pelvis mean speed | Stop (< 2 mm/s) | Forward | Speed CoV | Pitch rate RMS | Margin min fa / lat | Time margin < 10 mm | Tracking max | Joint speed p99 |
|---|---|---|---|---|---|---|---|---|---|---|
| 4.0 s (v5 acceptance run) | ✔ | 12.3 mm/s | 8.1 % | 6.5 % | 0.68 | 4.95 °/s | 12.3 / 15.3 mm | 0 % | 2.56° | 167 °/s |
| 3.0 s | ✔ | 15.9 | 12.3 % | 7.0 % | 0.77 | 8.54 | −3.8 / −7.9 | 1.1 % | 6.60° | 215 |
| 2.5 s | ✔ | 18.4 | 25.7 % | 22.3 % | 1.07 | 8.41 | −2.4 / −6.6 | 13.4 % | 6.69° | 222 |
| 2.0 s | ✔ | 21.4 | 24.4 % | 22.1 % | 1.24 | 10.2 | −18.8 / CoM off polygon | 22 % | 7.87° | 282 |
| 1.5 s | ✔ | 31.0 | 12.8 % | 10.0 % | 0.69 | 18.1 | CoM off polygon | 20.4 % | 10.5° | **370 ✘** |

- Every cycle down to 1.5 s stands 60 s open loop, but the shorter the cycle the more the pelvis stops and rocks, the
  static margin collapses briefly around the role swap, and the ankle lags its target (tracking > 5°).
- **1.5 s is out:** the ankle needs p99 370 °/s, above the 307 °/s limit (70 % of the servo's no-load speed). 2.0 s
  already uses 282 °/s (92 % of the limit).
- The static-margin criterion is written for the slow (4 s) version; at faster cycles dynamic balance is allowed
  (train/CLAUDE.md "Gait"). The margin stays in the reward (w_margin 5, as v5's final fine-tune).

## Step 2 — RL curriculum from v5's final policy

Resume v5 `model_1598` and fine-tune at successively shorter cycles (3.0 → 2.5 → 2.0 s), each stage starting from the
previous stage's policy; stop at the fastest cycle whose policy passes acceptance. Same reward as v5's final
(w_margin 5), action std re-opened to 0.1 at each stage, 4096 envs, randomization as v5.

| Stage | Cycle | Start | Run | Result |
|---|---|---|---|---|
| s1 | 3.0 s | v5 model_1598 | `runs/rl/20261016-125746_s1_c3.0`, 500 it., 32.2 min → model_2097 | see below |
| s2 | 2.5 s | s1 model_2097 | `runs/rl/20261016-133422_s2_c2.5`, 500 it., 31.8 min → model_2596 | see below |
| s3 | 2.0 s | s2 model_2596 | `runs/rl/20261016-141328_s3_c2.0`, 500 it., 32.5 min → model_3095 | see below |
| s4 | 2.0 s, ease-in 6 s | s3 model_3095 | `runs/rl/20261016-145038_s4_c2.0_ramp6`, 300 it., 18.9 min → model_3394 | see below |
| s5 | 2.0 s, ease-in 6 s, preview 20 ms | s4 model_3394 | `runs/rl/20261016-152442_s5_c2.0_pv20`, 300 it., 19.4 min → **model_3693 (final)** | all acceptance items pass |

**s1 at 3.0 s** (60 s, 1 env, latency 10 ms, nominal; `runs/gait/wheel_20261016-133037_s1_c3.0_lat10` vs the zero
policy `wheel_20261016-125143_zero_c3.0`): stands 60 s; slide 39.3 mm; pelvis mean 13.3 mm/s, speed CoV 0.77 → **0.075**,
slowest 1 % **+11 mm/s backward** (zero policy −18.8), pitch rate RMS 8.54 → **1.19 °/s**, roll rate 6.95 → 0.88 °/s;
tracking max 4.00°; torque p99 ≤ 0.082 N·m, no saturation; joint speed p99 181 °/s; support slip 0.30 / 0.18 mm;
margin min 6.9 / 3.6 mm (start-up), steady time < 10 mm 0 %, p5 15.7 / 16.0 mm.

**s2 at 2.5 s** (same conditions; `wheel_20261016-140624_s2_c2.5_lat10` vs zero policy `wheel_20261016-140940_zero_c2.5`):
stands 60 s; slide 39.7 mm; pelvis mean 16.0 mm/s, stop 25.7 % → **0 %**, forward 22.3 % → **0 %**, CoV 1.07 → **0.065**,
slowest 1 % **+14 mm/s**, pitch rate RMS 8.41 → **1.19 °/s**, roll rate 8.0 → 0.56 °/s; tracking max 4.54°; torque
p99 ≤ 0.085 N·m, no saturation; joint speed p99 217 °/s; support slip 0.11 / 0.04 mm; margin min −1.7 / −3.9 mm
(outside the steady state), steady time < 10 mm 0 %, p5 15.8 / 15.9 mm.

**s3 at 2.0 s** (same conditions; `wheel_20261016-144626_s3_c2.0_lat10` vs rule-based `wheel_20261016-124523_rule_c2.0`):
stands 60 s; slide 39.6 mm; pelvis mean 20.0 mm/s, stop 24.4 % → **0 %**, forward 22.1 % → **0 %**, CoV 1.24 → **0.058**,
slowest 1 % **+17 mm/s**, pitch rate RMS 10.2 → **1.41 °/s**, roll rate 6.92 → 0.67 °/s; torque p99 ≤ 0.108 N·m, no
saturation; joint speed p99 279 °/s (91 % of the 307 °/s limit); support slip 0.16 / 0.08 mm; steady time margin
< 10 mm 0 %, p5 16.0 / 15.7 mm. **Two misses:** (1) tracking vs the plan max 5.28° (p99 4.51°, criterion < 5°): over 5°
in 29 of 5786 steady steps, all at the role swaps (phase ≈ 0.49 / 0.99), ankle near its speed limit; (2) the first role
swap after the start-up (rule-based, gate still closed) drops to −14.7 mm / CoM off the polygon.

**Why the first swap fails at fast cycles.** With the 1 s clock ease-in, the rule-based controller at 2.0 s drops to
about −14 mm at *every* swap (12 s runs, `runs/gait/*ramp1_c2.0`); the policy fixes the steady swaps but is gated off
for the first. A longer ease-in runs the first swaps slower: first half cycle min margin −14.7 / 4.2 / 12.5 mm with a
1 / 4 / 6 s ease-in (`*ramp{1,4,6}_c2.0`), the second half (still easing in) −13.9 / −14.3 / −5.8 mm. s4 therefore
fine-tunes with a 6 s ease-in (gate after the first half cycle, derived) so the policy learns to carry the easing-in
swaps.

**s4 at 2.0 s, 6 s ease-in** (`wheel_20261016-*_s4_c2.0_lat10`; gate derived 5.2–6.2 s): stands 60 s; slide 39.5 mm;
**static margin min 12.4 / 12.5 mm over the whole run after the start-up** (first swaps included; 0 steps < 10 mm);
CoV 0.053, slowest 1 % +17.9 mm/s, stop / forward 0 %, pitch rate RMS 1.33 °/s, roll rate 0.27 °/s; joint speed p99
284 °/s. Still misses tracking: max 5.84° (p99 4.42°). Decomposition (steady state): q vs the commanded target (servo
lag) max 5.91°, commanded target vs plan (residual + ankle feedback) max 3.07°; at the worst step the residual is 0.07°
and the ankle trails its command by 5.9° while moving at ~280 °/s with 10 ms latency, i.e. servo lag.

**Reference preview** (v6 `VecController.preview_ticks`, MoonwalkController's `preview_s` vectorized): after the
start-up the rule-based reference is read 10 / 20 ms ahead. Tracking is measured against the plan at the *current*
time (`tgt_now`, logged as `q_plan` by `play_rl.py`; with preview 0 it equals the old log). s4 policy unchanged
(not trained with preview): preview 0 / 10 / 20 ms → tracking max 5.84 / 4.23 / **3.36°** (p99 4.42 / 2.80 / 2.60°),
margin min 12.4 / 12.5 / 12.4 mm, joint speed p99 284 / 285 / 285 °/s, CoV 0.053 / 0.065 / 0.080. s5 fine-tunes with
the 20 ms preview.

## Result (final policy `runs/rl/20261016-152442_s5_c2.0_pv20/model_3693.pt`)

Training total from v5's final policy: 500 + 500 + 500 + 300 + 300 iterations, 135 min, 4096 envs, rsl-rl-lib 5.5.1.
Settings: cycle 2.0 s (step 40 mm → planned pelvis 20 mm/s), clock ease-in 6 s, preview 20 ms, gate 5.2–6.2 s (derived),
w_margin 5, residual ±4°.

**Acceptance** — `runs/gait/wheel_20261016-154822_final_accept`: 60 s, 1 env, no harness, no viewer, Isaac Sim PhysX
dt 1 ms, control 100 Hz, wheel foot, nominal parameters, servo latency random 5–10 ms per reset. Rule-based comparison =
the zero policy with the same settings (`wheel_20261016-155144_zero_accept`); v5 = v5's final acceptance run (4 s cycle,
measured with v5's tools; pelvis metrics recomputed with this version's `smoothness.py`, same code as v5's).

| Item | Criterion | v5 RL (4 s) | Rule-based, 2 s | **v6 RL, 2 s** |
|---|---|---|---|---|
| Stand 60 s | no fall | ✔ | ✔ | ✔ |
| Slide per step (target 40 mm) | > 90 % | 38.9 mm | — | 38.7 mm (97 %) ✔ |
| L/R slide / cycle difference | < 10 % | 1.2 % / 0 % | — | 1.7 % / 0 % ✔ |
| Static margin min after start-up (fore-aft / lateral) | ≥ 10 mm | 12.7 / 12.2 mm | −18.4 mm / CoM off polygon | **11.5 / 12.7 mm** ✔ |
| Time any margin < 10 mm (steady) | — | 0 % | 21.5 % | **0 %** |
| Tracking error vs plan | < 5° | max 3.79° | — | max 3.37°, p99 2.65° ✔ |
| Torque RMS / p99 / saturation | ≤ 0.216 / ≤ 0.62 N·m / < 2 % | 0.043 / 0.077 / 0 % | — | 0.047 / 0.110 N·m / 0 % ✔ |
| Joint speed p99 | < 307 °/s | 142 °/s | — | 287 °/s ✔ (93 % of the limit) |
| Support slip forward / backward | < 4 mm | 0.19 / 0.15 mm | — | 0.04 / 0.14 mm ✔ |
| Foot-zone wrong contact | < 5 % | 0 % | — | 0 % ✔ |
| Pelvis mean backward speed | — | 10.2 mm/s | 21.3 mm/s | **19.8 mm/s** |
| Pelvis stop (< 2 mm/s) / forward | → 0 | 0 / 0 % | 24.6 / 22.3 % | **0 / 0 %** |
| Pelvis speed CoV | — | 0.101 | 1.25 | **0.059** |
| Slowest 1 % backward speed (p1) | — | +7.5 mm/s | −23.7 mm/s | **+17.9 mm/s** |
| Pelvis pitch rate RMS | — | 1.61 °/s | 10.2 °/s | **1.45 °/s** |
| Pelvis roll rate RMS | — | 1.29 °/s | 6.95 °/s | **0.45 °/s** |
| Lateral drift (end / per m backward) | — | 17.4 mm/m (60 s, 607 mm) | +66.8 mm/m | **−3.2 mm/m** (−3.6 mm over 1134 mm) |

Torque: `cycle_torque.png` plots the raw per-physics-step servo torque (bin p99), which briefly reaches ~0.21 N·m at the
role swaps (rated 0.216 N·m): the transient that accelerates the joints. The static torque (50 ms moving average,
`tools/rl_report_data.py`) has |p99| hip 0.061 / 0.062, knee 0.064 / 0.060, ankle 0.069 / 0.071 N·m (L / R), i.e. ≤ 33 %
of rated (rule-based at 2 s: ≤ 0.074; v5: ≤ 0.069). Over the whole run raw p99 ≤ 0.110 N·m, RMS ≤ 0.047 N·m.

**Dynamic (ZMP) margin** (`tools/zmp_margin.py`, linear inverted pendulum from the CoM trace, steady state, same 60 s
runs): CoM acceleration RMS / max v5 0.08 / 0.38, v6 0.16 / 0.71, rule-based 2 s 0.39 / 1.14 m/s²; ZMP–CoM shift max
4.7 / 8.8 / 14.0 mm; ZMP margin min **10.5 / 9.9 / −4.5 mm** (static 12.2 / 12.7 / −49.3); time ZMP margin < 10 mm
0 / 0.18 / 20.4 %. At 2 s the static margin overstates stability by ~3 mm; ZMP stays inside the polygon throughout.
Faster versions should judge (and reward) a dynamic margin, ideally a contact-force CoP. Per-step values: `<run>/zmp_margin.csv`
(runs of other versions are read only: their CSV goes to `runs/analysis/`). Folded over the 2 s cycle, the ZMP margin
is below the static one at the role swaps (median up to 2.8 mm lower, min 9.9 mm at 0.76 s) and above it right after
them (median up to 7.1 mm higher); during the slide both coincide.

**Steady-gait training curves** (`tools/steady_training_stats.py`, from the TensorBoard logs, no re-run): resets are
synchronous and no env fell (fall_frac 0 in all stages), so only iterations in which every env is past hold + 2 s
start-up + ease-in + one cycle are kept (one point per episode). Steady stop / forward ≤ 0.004 % in every episode of
every stage (the first one included); speed 0.99–1.01 × plan; steady per-step reward 1.21–1.26 in the first episode of
s1–s3, ~1.38 from the second, ~1.40 after. The raw per-iteration metrics spike to 25–97 % at every reset (start-up and
ease-in counted as stops). `lib/rl_env.py` now also logs `metric/steady_*` (logging only, training unchanged).

**Actual torque vs the torque–speed limit** (`tools/dynamic_torque.py`, physics-step torque, no smoothing, steady
cycles): RL v6 RMS ≤ 0.047 N·m (heating, vs rated 0.216), p99 ≤ 0.110, max 0.225 N·m (knee, at the swap); the largest
|τ| / available torque at the current speed (0.88 × (1 − |ω| / 7.64)) is 57 % (left ankle, ~257 °/s, ~0.96 s in the
cycle), knee 35–38 %, hip ≤ 15 %; never above 80 %. v5 RL (4 s): ≤ 18 %. Rule-based at 2 s: ≤ 41 %.

**Report:** Claude Docs "Moonwalk Mini v6：加速到 2 秒週期的強化學習月球漫步"
(https://claude.ai/code/artifact/60c2474f-d53a-44bd-81f5-0ee93bf46d7b).

**Robustness** — 64 envs, 60 s, randomized (friction ±30 %, mass ±15 %, electronics ±50 % / ±1 cm, latency 0–15 ms,
backlash 0–1°, rolling resistance ±50 %), seed 7: **64/64 stand** (no falls), backward 1096–1204 mm; pelvis stop
0.44 % mean (max 0.81 %), forward 0.31 % (max 0.53 %); first-cycle margin min median 16.2 mm, worst 13.8 mm; steady
margin min median 10.6 mm, worst ≤ −20 mm (one or more envs; the static-margin criterion is for the slow version).
Same randomization, rule-based (zero policy) at 2 s: 64/64 stand, stop 19.9 % (max 31.8 %), forward 16.5 %, steady
margin min median −25.4 mm.

**Plots** (train/CLAUDE.md version rule 7) in `runs/gait/wheel_20261016-154822_final_accept/`: `cycle_margin.png`,
`cycle_torque.png`, `cycle_angle.png` (one 2 s cycle, 27.7 steady cycles), `trajectory.png` (+ CSV / JSON); the same for
the rule-based run. **Video:** `runs/gait/wheel_20261016-160212_final_gif/walk_wheel.gif` (20 s, side view, headless).

---

# Inherited from v5 (unchanged below unless stated above)

- **Parent:** v4 (frozen 2026-10-09 at commit 479fcaa). Copied from v4 without `runs/`.
- **History of this version.** First developed as a rule-based controller (2026-10-09: timing O4n + toe-support
  ankle sag feedforward −0.6°, section "Rule-based base controller" below). The user then asked (2026-10-10) to
  **redo v5 with reinforcement learning**, like `~/Desktop/bipedal`, with the goal that the pelvis keeps moving
  backward and the time it stops tends to 0. Per train/CLAUDE.md RL normally goes into a new version; here the
  user explicitly asked for v5 to be redone, so v5 = the RL version, and the rule-based v5 controller is its base
  (zero action = rule-based gait, reproduced bit-for-bit).
- **Result (60 s, 1 env, nominal, latency 5–10 ms):** pelvis stop time (< 2 mm/s) 8.1 % → **0 %**, moving forward
  6.5 % → **0 %**, slowest 1 % of the time still **+7.5 mm/s backward**, speed CoV 0.68 → **0.10**, pitch rate
  4.95 → 1.61°/s; every acceptance item passes. 64 randomized envs: 64/64 standing, stop time 17.3 % → 0.003 %.
- **Report:** separate Claude Docs report "Moonwalk Mini v5：強化學習讓骨盆持續後退"
  (https://claude.ai/code/artifact/67a2e455-3caa-4703-949a-2b442fb19903). The original technical report is unchanged.
- **Snapshot unchanged** (v1–v4). `gait.yaml` not edited. No packages installed (rsl-rl-lib 5.5.1 and TensorBoard
  were already in Isaac Sim's Python).

## How to run (conda deactivated)

```
E="env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_SHLVL -u VIRTUAL_ENV -u PYTHONPATH"; I=~/Desktop/IsaacLab/isaaclab.sh
$E $I -p tools/train_rl.py --reward-check --envs 1024          # hard rule 10: per-term means, zero vs random policy
$E $I -p tools/train_rl.py --envs 4096 --iterations 1500       # -> runs/rl/<stamp>/ (model_*.pt, TensorBoard, config.json)
$E $I -p tools/train_rl.py --resume <ckpt> --iterations 200 --w-margin 5 --reset-std 0.05 [--gate 3.9 4.9]
$E $I -p tools/play_rl.py --checkpoint <ckpt> [--latency-ms 10] [--gif]   # 60 s trace in run_gait.py format
$E $I -p tools/play_rl.py --zero-policy                         # the rule-based v5 through the same env
$E $I -p tools/play_rl.py --checkpoint <ckpt> --envs 64 --random  # robustness (standing, stop %, margins)
python tools/validate.py | measure_torque.py | smoothness.py | cycle_profile.py <run>   # unchanged tools
python tools/rl_report_data.py OUT --run rl=<run> --run rule=<run> --events runs/rl/<train run>
```

`play_rl.py` reads the residual gate from the checkpoint's `config.json`. Final policy:
`runs/rl/20261010-040257_r3_ft_gate/model_1598.pt` (runs/ is not in git).

## RL design

| Item | Choice |
|---|---|
| Action | 6 joint-target residuals in [−1, 1] × 4°, added to the v5 rule-based targets, clipped to joint limits; gate ramps the residual in (final: 3.9–4.9 s of gait time, i.e. after the first role swap) |
| Clock | `lib/ref_table.py`: GaitFSM reference precomputed per 10 ms tick; each env has its own tick and a random standing hold of 0–4 s per reset (envs spread over the cycle) |
| Base controller | `lib/vec_controller.py` (vectorized v5 rule-based); zero policy = `run_gait.py` v5 (targets differ < 2e-6°, base identical, 726.3 mm both) |
| Actor obs (35) | clock sin/cos + start-up progress, joint pos (noise 0.05°), joint vel ×0.1 (noise 1°/s), rule-based targets, previous action, projected gravity, gyro, flat-loop integrators |
| Critic obs (51) | actor obs + pelvis world velocity, filtered backward speed, lateral offset, yaw, foot / wheel normal forces, 4 static margins, servo latency, backlash |
| Reward | track exp(−((v−10)/8)²) ×1; stall −3·max(0, 4−v)/10; pitch rate −0.3·min((ω/10°/s)², 5); margin −1·max(0, 12−m)/5 (final fine-tune ×5); toe-pad slip −0.5; action −0.1; rate −0.5; torque −0.05; lateral −0.3; alive +0.5; fall −50. v = pelvis backward speed mm/s, EMA 0.05 s; speed/margin/slip terms only from 0.5 s after start-up |
| Static margin | `lib/margin_vec.py`, hull-free vectorized version of lib/contact.py (≤ 0.0002 mm from validate.py's numpy version) |
| PPO | rsl-rl-lib 5.5.1, 4096 envs × 32 steps, 5 epochs × 4 minibatches, lr 3e-4 adaptive (KL 0.01), γ 0.99, λ 0.95, clip 0.2, entropy 0.002; actor 256-128-64 ELU (output layer zeroed at start), critic 512-256-128, obs normalization, init std 0.25 |
| Randomization (training) | friction ±30 %, mass ±15 %, electronics ±50 % / ±1 cm, latency 0–15 ms, backlash 0–1°, rolling resistance ±50 %, observation noise |

Training: `runs/rl/20261010-010315_r1` 1500 iterations (98.6 min, RTX 5080). Stop time in training fell from ~33 %
to 0.01 % by iteration 150. Checkpoints compared on 64 randomized envs + nominal runs; model_1200 had the lowest
CoV (0.099). It dipped to a 6.3 mm margin (once, ~0.07 s on one foot) at the **first** role swap after start-up, so
two fine-tunes followed: `r2_ft_margin` (200 it., margin weight ×5, std reset 0.05: first-cycle margin 3.7 / 8.4 mm,
not enough) and `r3_ft_gate` (200 it., residual gate moved to 3.9–4.9 s so the first swap is rule-based: 12.7 /
12.5 mm). Final = r3 model_1598, 1600 iterations in total.

## Acceptance (`wheel_20261010-042311_final_accept`)

1 env, 60 s, no harness, no viewer, Isaac Sim PhysX dt 1 ms, control 100 Hz, servo model, zoned friction, wheel foot,
4 s cycle, nominal parameters, latency 5–10 ms random per reset (drew 10 ms: bit-identical to the fixed-10 ms run).
Rule-based comparison = `wheel_20261010-031548_zero_accept` (same env, zero action).

| Criterion | Rule-based v5 | RL v5 | Pass |
|---|---|---|---|
| Stand 60 s | yes | yes | ✔ |
| Slide per cycle (target 40) | 44.2 mm | 38.9 mm | ✔ |
| L/R slide asymmetry | 0.2 % | 1.2 % | ✔ |
| Static margin min incl. first cycle (fa / lat) | 12.3 / 15.3 mm | 12.7 / 12.2 mm | ✔ |
| Tracking error max / p99 | — | 3.79 / 3.09° | ✔ |
| Torque RMS / p99 max, saturated | — | 0.043 / 0.077 N·m, 0 % | ✔ |
| Speed p99 max | — | 142°/s | ✔ |
| Support slip fwd / back | 0.19 / 0.67 mm | 0.19 / 0.15 mm | ✔ |
| Pelvis stop (< 2 mm/s) / forward (< −2 mm/s) | 8.1 / 6.5 % | **0 / 0 %** | ✔ (goal) |
| Pelvis speed CoV, p1 | 0.68, −14.0 mm/s | **0.10, +7.5 mm/s** | |
| Pitch / roll rate RMS | 4.95 / 2.26°/s | 1.61 / 1.29°/s | |
| Quasi-static torque p99 hip / knee / ankle | 0.068 / 0.070 / 0.066 N·m | 0.047 / 0.049 / 0.069 N·m | |
| Trajectory lateral end / per m | 7.4 mm / 10.1 mm/m | 10.5 mm / 17.4 mm/m | — (worse) |

Latency fixed 5 ms: RL CoV 0.116, stop 0 %, forward 0 %, p1 +8.1 mm/s (rule-based 0.84 / 12.2 % / 7.9 %).

Robustness, 64 envs randomized (seed 0), 60 s: RL 64/64 standing, backward 580–642 mm, stop 0.003 % mean
(worst env 0.13 %), forward 0 %, steady margin min median 11.7 / worst 6.1 mm, first cycle 11.2 / 4.2 mm.
Rule-based in the same envs: 64/64, stop 17.3 % (27.5 %), forward 12.3 % (20.3 %), margin 9.8 / 3.5 mm.
Vectorized vs single (4 nominal envs): 604–607 mm, margin 12.2 mm vs single 606 mm, 12.2 mm — consistent.

Cycle plots (version rule 7) in the run folder and in the report (margins 4 directions, quasi-static torque and
angle of the 6 motors, trajectory, pelvis V-t). Video (rule 6): `runs/gait/wheel_20261010-043957_final_gif/walk_wheel.gif`.

## Open items (RL)

- Simulation only; the residual compensates the simulated servo (Kp 4 N·m/rad estimate, not randomized). Re-train
  after bench identification of Kp / backlash.
- Lateral drift 17.4 mm/m (rule-based 10.1); no hip roll / yaw to correct it.
- First half cycle after start-up is rule-based (gate), so the pelvis can still pause there.
- Randomized worst-case margin 4–6 mm in a few envs (rule-based 3.5 mm).
- Mean speed still 10 mm/s; PTFE foot not trained.

---

# Rule-based base controller (v5 rule-based, 2026-10-09)


- **Parent:** v4 (frozen 2026-10-09 at commit 479fcaa). Copied from v4 without `runs/`.
- **Purpose (user request 2026-10-09):** the moonwalk of `~/Desktop/bipedal` (`./watch.sh`) looks smoother — its
  pelvis practically never stops while moving back. Analyse that gait, combine what transfers with this robot's CAD
  and part parameters, and get a smoother gait; explain the main causes of the difference.
- **Result:** v5 default = v4 + **timing O4n** (O4 without the 0.08 s slide lead) + **−0.6° sag feedforward on the
  ankle of the toe-raised support foot**. At the same conditions as v4 (10 ms latency): time the pelvis moves
  forward 14.3 → **6.4 %**, backward-speed CoV 1.01 → **0.64**, pelvis pitch rate RMS 7.2 → **4.4°/s**, static margin
  min 4.7 → **12.2 mm** (first version that passes the margin criterion with no exception), slide 49 → 44 mm.
- **Snapshot unchanged** (v1–v4). `gait.yaml` not edited: everything is a v5 controller / tool option.

## How to run (conda deactivated)

As v4 (`tools/run_gait.py`, `validate.py`, `measure_torque.py`, `smoothness.py`, `cycle_profile.py`,
`robustness.py`, `./watch.sh`). New options (defaults = v5):

| Option | Default | Meaning |
|---|---|---|
| `--timing` | **O4n** | O4 keyframe times without the slide lead (`O4` = v3/v4; `v2p` = v2 times, no raise pelvis) |
| `--step-mm` | **40** | step length per cycle; pelvis start from `lib/stepping.py` (40 → 16.0, 50 → 20.0, 60 → 23.5 mm) |
| `--sag-ff-deg` | **−0.6** | offset on the toe-support ankle target, weight ramps over plantarflexion `--load-deg 10 14` |
| `--pitch-kd` | 0 | toe-support ankle += kd · pelvis pitch rate (failed, see below) |
| `--preview-ms` | 0 | command the plan this far ahead (no effect, see below) |
| `--ilc-gain` | 0 | iterative learning compensation of the tracking error per cycle bin (worse, see below) |

`--timing O4 --sag-ff-deg 0` reproduces v4 exactly (same step 40, pelvis start 16).

## 1. The bipedal gait (`~/Desktop/bipedal`, read-only)

`./watch.sh` there plays the PPO v2 policy (`ppo/runs/ppo_v2/best.pt`, env `ppo/versions/v2`). Traced headless for
30 s (no render) with its own code:

| Quantity | bipedal PPO v2 | moonwalk v4 (acceptance) |
|---|---|---|
| Robot | 15 kg, legs 0.55 m, hip roll, ideal torque / impedance joints | 0.38 kg, legs 0.18 m, no hip roll, HD-1910 position servos (Kp 4 N·m/rad, 5–10 ms latency, 0.5–0.7° backlash) |
| Cycle / step | 1.6 s / 12 cm | 4 s / 4 cm |
| Pelvis backward speed mean | 139.3 mm/s | 11.45 mm/s |
| Pelvis speed std | 14.0 mm/s | 12.3 mm/s |
| CoV (std / mean) | 0.10 | 1.08 |
| Time pelvis moves forward | 0 % (p1 speed +115 mm/s) | 14.4 % |
| Pelvis pitch / roll rate RMS | 9.2 / 9.3°/s | 7.5 / 2.1°/s |
| Joint speed p99 | ~30°/s (smoothness penalties) | 173°/s (ankle, at the swap) |
| Feet sliding > 20 mm/s | 92–97 % of the time, **both feet, the toe "support" also slides 25–75 mm/s** | support slip < 1 mm per slide |
| Speed / leg length | 0.25 /s | 0.064 /s |
| Cycle / pendulum time constant √(h/g) | ~6.8 | ~36 |

**Main causes of the smoothness difference** (in order of weight):

1. **Speed ratio, not a smaller disturbance.** The absolute fluctuation is the same (std 14 vs 12 mm/s); bipedal's
   mean is 12× higher, so a ±14 mm/s disturbance never reverses the motion. Ours plans 10 mm/s — the same size as
   the disturbance — so every disturbance shows as a stop or a step forward.
2. **Body pitch at the role swap (the direct cause here).** Pelvis velocity decomposition (v5 O4n, 10 ms, while the
   pelvis moves forward): whole-robot pitch −30 mm/s, joints +18, support foot +3.7. When the weight lands on the new
   toe-support foot its ankle sags ~1.5° (holding torque / Kp ≈ 0.045 / 4 rad ≈ 0.65° plus up to 0.7° backlash),
   the foot is held by the ground, so the whole robot pitches forward 1.5–2° within 0.2 s; at a ~170 mm lever that is
   5 mm forward. Staying monotone at 10 mm/s needs a pitch rate below ~3.4°/s.
3. **Actuators.** Bipedal's joints are ideal torque sources with impedance control and no backlash; ours are compliant
   position servos with latency and backlash, so load changes become angle errors (item 2).
4. **Momentum.** 15 kg at 139 mm/s and a cycle of ~7 pendulum time constants carry through the swap; our robot is
   quasi-static (cycle ~36 time constants), nothing carries it.
5. **Rules it does not follow.** Its toe foot slides too (both feet move most of the time) and joint speed is limited
   to ~30°/s; ours keeps the support foot still (moonwalk illusion, hard rule) and swaps in 0.5 s at up to ~170°/s.
   Copying its speed is not possible with this robot: the static check limits the step (below) and faster cycles
   tipped the robot.

## 2. What was tried (60 s, 1 env, no harness, no viewer, PhysX dt 1 ms, control 100 Hz, wheel foot, latency 10 ms fixed)

Static check first (`cad/analysis` `GaitModel`, read-only, O4 times, constant pelvis, 0.5 mm grid, 120 samples):
step 40 → p0 16.0, margin 14.1 / 13.8 mm; 50 → 20.0, 13.3 / 13.2 mm (knee min 12.8°); 60 → 23.5, 11.9 / 12.9 mm
(knee min 6.9°; out of reach in the v5 FSM: 151.4 mm needed); 70 infeasible.

| Config | Back mean mm/s | CoV | Fwd % | Not back % | Pitch rate °/s | Margin min fa / lat mm | Note |
|---|---|---|---|---|---|---|---|
| v4 equivalent (O4, step 40, cycle 4) | 11.7 | 1.01 | 14.3 | 17.1 | 7.2 | 4.7 / 13.1 | slide 49.9 mm |
| step 50, cycle 4 | 14.7 | 1.15 | 19.6 | 24.5 | 8.9 | 11.2 / 13.6 | faster = larger swap disturbance |
| step 50, cycle 3 | 19.3 | 1.22 | 14.5 | — | 14.2 | 0.4 / 1.2 | rocking 1.8°, < 4 contacts 6 % |
| step 40, cycle 3 | 16.0 | 1.05 | 14.4 | — | 11.0 | −2.7 / −4.8 | ✘ |
| O4n (no slide lead) | 11.7 | 1.03 | 13.1 | 16.3 | 7.5 | 4.9 / 13.4 | slide 43.8 mm (closer to 40) |
| v2p (v2 times, p0 13.5) | 11.1 | 1.16 | 13.3 | 22.4 | 6.0 | 8.9 / 4.5 | |
| O4n + preview 15 / 30 ms | — | — | 13.2 / 13.1 | — | — | 12.1 / 15.2 (15 ms) | no effect on the forward motion |
| O4n + ILC 0.05 / 0.15 | — | 1.40 / 1.69 | 13.1 / 17 | — | — | −5.6 / −9.8 (fa) | worse |
| O4n + pitch kd 0.2 / 0.5 s | 9.0 / 7.3 | 1.93 / 2.68 | 25 / 31 | 35 / 42 | 22 / 24 | < 0 | ankle oscillation (jerk ×20) |
| O4n + pitch kd 0.01 s | 11.8 | 0.84 | 11.6 | 15.3 | 6.7 | 4.7 / 13.2 | small gain: small effect |
| O4n + sag ff −1.2° | 12.4 | 1.16 | 18.1 | 22.2 | 5.2 | 10.6 / 15.2 | over-compensates: body tilts back 2.4° then returns |
| O4n + sag ff −0.8° | 12.3 | 0.76 | 6.8 | 11.7 | 4.3 | 12.2 / 15.2 | |
| **O4n + sag ff −0.6° (v5)** | **12.3** | **0.64** | **6.4** | **7.8** | **4.4** | **12.2 / 15.2** | |
| O4n + sag ff −0.4° | 12.4 | 0.68 | 6.1 | 7.5 | 5.3 | 12.2 / 15.2 | |
| O4n + sag −0.6° + kd 0.03 s | 12.2 | 0.64 | 7.2 | 8.7 | 3.9 | 12.4 / 15.3 | no gain over sag alone |
| O4 (with lead) + sag −0.6° | 12.3 | 0.65 | 7.1 | 8.8 | 4.3 | 12.3 / 15.2 | |
| step 50 + sag −0.6° | 15.0 | 1.17 | 18.1 | 24.6 | 8.4 | 7.3 / 13.1 | ✘ margin |
| sag −0.6°, load window 10–18° / 12–16° | 12.4 | 0.70 / 0.67 | 6.0 / 6.5 | 7.2 / 7.7 | 5.3 / 4.9 | 11.9 / 12.3 (fa) | window barely matters |

At 5 ms latency: O4n 13.9 % forward, CoV 1.22 → with sag −0.6°: 7.9 %, 0.84, pitch rate 8.0 → 5.6°/s, margin min
10.3 / 15.3 mm. The −0.4 … −0.8° range works at both latencies; −0.6° is in the middle.

**Why the sag feedforward works and the others do not.** The forward motion is a body pitch caused by the support
ankle's compliance at a known instant, the same every swap. Preview shifts the command in time but the sag is a
load-dependent *offset*, not a lag. ILC learns from the tracking error of all joints including the ones the flat-foot
loop already corrects, and its per-bin corrections fought the ankle loops. Pitch-rate damping through the toe ankle
closes a loop through the ground contact with 10 ms latency + servo lag; any gain large enough to matter made the
ankle oscillate. The feedforward is open loop and bounded (−0.6° only while that foot is past the switch angle), so
it cannot wind up like v2's toe integrator. **It is a compensation of the simulated servo stiffness (Kp 4 N·m/rad)
and backlash: on the real robot it must be re-tuned after the bench identification of Kp and backlash.**

**Where the remaining 6 % forward is:** at half-cycle time 1.5 s (just after `slide_end`, the old support starts to
lower its heel and the robot pitches forward ~0.6° in 0.1 s; −13 mm/s median) and briefly at 1.9–0.0 s.

## 3. Acceptance (`wheel_20261009-231228_accept`)

Conditions: 1 env, no harness, no viewer, Isaac Sim PhysX dt 1 ms, control 100 Hz, servo model, zoned friction, wheel
foot, 4 s cycle, 60 s, v5 defaults. Latency "5–10 ms random per reset": with the fixed seed the draw was 10 ms — the
trace is bit-identical to the fixed-10 ms run `wheel_20261009-223512_sag06`.

| Criterion | v4 | v5 | Pass (v5) |
|---|---|---|---|
| Stand 60 s | yes | yes | ✔ |
| Slide per cycle (target 40 mm) | 49.2 mm | **44.2 mm** (43.7–44.5) | ✔ |
| L/R slide asymmetry | 0.2 % | 0.1 % | ✔ |
| Support slip per slide | 0.87 fwd / 0.19 back mm | 0.41 / 0.35 mm | ✔ |
| Tracking error max / p99 | 4.70 / 2.89° | 4.67 / 3.09° | ✔ |
| Torque p99 max / RMS max | 0.091 / — N·m | 0.075 (hip) / 0.036 N·m (ankle), 0 % saturated | ✔ |
| Toe-support ankle mean holding torque | — | −0.045 N·m (21 % of rated) | ✔ |
| Speed p99 max | 173°/s | 164°/s | ✔ |
| **Static margin, steady state** | min 4.9 / 13.6 mm ✘ | **min 12.2 / 15.2 mm, never < 10 mm** | **✔** |
| Robustness, 64 envs randomized, 60 s | 64/64 | **64/64**, 661–782 mm | ✔ |
| Vectorized vs single (4 nominal envs) | consistent | 725–733 vs 726 mm | consistent |
| Trajectory: lateral end / per m | 3.7 mm / 5.5 mm/m | 9.8 mm / 13.5 mm/m (heading 0.76°) | — (worse) |

Smoothness (same run; v4 acceptance in brackets): pelvis backward mean 12.3 (11.5) mm/s, CoV 0.64 (1.08), forward
6.4 (14.4) %, not moving back 7.8 (16.6) %, slide pause ratio 0.98 (0.94), pitch rate RMS 4.4 (7.5)°/s, foot roll
p2p 0.64 (0.45)°, roll rate RMS 2.6 (2.1)°/s.

Cycle plots (version rule 7) in the run folder (`cycle_margin.png`, `cycle_angle.png`, `cycle_torque.png`,
`trajectory.png`). Video (rule 6): `runs/gait/wheel_20261009-232114_gif/walk_wheel.gif` (20 s, no fall).

## Open items

- Pelvis still moves forward 6 % of the time (half-cycle 1.5 s: old support's heel drop). Candidates: the mirror
  feedforward on the old support while it unloads, or a slower heel drop.
- Lateral drift 13.5 mm/m (v4 5.5): the sag offset adds a little roll (foot roll p2p 0.45 → 0.64°).
- Sag feedforward value depends on the simulated servo Kp and backlash; re-tune after bench identification.
- Step 50 mm / 3 s cycle not usable (margin); bipedal-like speed is out of reach with these servos without hip roll.
- PTFE foot not run.

## Fixes of older versions' tools (rule 2)

- `tools/robustness.py` (v2–v4): the result's `conditions` string said "v2 controller" and omitted timing and pelvis
  (the separate `timing` / `pelvis` fields were correct). Fixed in v5; earlier results unaffected.


## Results (2026-11-17): Q1 (`runs/rl/20261117-152552_Q1/model_14675.pt`)

- Latency sweep 5–10 ms (60 s, 1 env, nominal): ZMP min 10.02–11.35 mm, all ≥ 10 ✔; validate rows all pass.
- Robustness: 64 envs, 60 s, full randomization, seed 7: standing 64/64, backward mean 2446 mm (v13 policy: 2335)
  (`runs/robustness/rl_random_64env_20261117-174447_rob64Q1_r1`).
- MP4 (rule 6): `runs/gait/wheel_20261117-174447_mp4Q1_r1/walk_wheel.mp4`.
- Cycle plots (rule 7): `runs/gait/wheel_20261117-161416_fQ1L7_r1/cycle_margin.png`, `cycle_torque.png`, `cycle_angle.png`, `trajectory.png`;
  pelvis comparison `runs/analysis_sway_base_vs_Q1.png` (t = 20–26 s, 7 ms).
- Sway vs the v13 policy (same conditions, 5–10 ms): pitch per-cycle p2p 2.0° → 0.70–0.89° (−60 %), pitch std
  0.54° → 0.13°, pitch rate RMS 4.0 → 2.3°/s, z bob 4.15 → 3.33 mm (−20 %), roll unchanged (0.1°).
- Worse: lateral drift 38–83 mm/m (v13 2–30; heading drift 2.1–4.5°) and the speed CoV 0.24 → 0.29 (the swap surge
  that keeps the ZMP inside is kept). The look (example.mp4) is unchanged: duty 0.82, slide 0.50 leg, heel lift 17°;
  the slider-speed term (SV) cost ZMP margin and is not in Q1.

## Wheel rolling-resistance sweep (2026-12-26, after stage 6)

The real wheels measure a total rolling coefficient > 0.12 (`snapshot/measurements.yaml`). The v10–v17 wheel model is a
viscous equivalent fitted at 40 mm/s (the 2.0 s gait). The 8 s gait slides at 13 mm/s, so in v18 the effective total
coefficient was only about 0.03; the design value (0.02 rolling + 0.0005 N·m axle) is about 0.10.

- New option `MoonwalkEnvCfg.wheel_crr` / `run_gait.py --wheel-crr`: a Coulomb torque crr × F_n × r per wheel.
  F_n is the wheel's contact-sensor normal force from the last step, and crr is the total coefficient. It is
  implemented as drive damping 0.05 N·m·s/rad, capped by the drive's effort limit, and reverts to the ratchet spring
  while the clutch is locked. The default (None) is still the viscous model. The robustness randomization scales crr ±50 %.
- Check (`tools/test_wheel_coulomb.py`, staggered flat cart, gravity tilted backward, 1 env, 3 s, one slope per process):
  - crr 0.025 on 2°: rolls at 91.4 mm/s² vs 97.3 predicted (rolling inertia neglected); summed torque 0.61 mN·m as configured.
  - crr 0.15 on 2°: holds (−0.48 mm).
  - crr 0.025 on 1°: creeps 3.3 mm in 3 s.
- Tool issues found during the check:
  - `test_wheel_incline.py` (v1-era) uses a hip height of 140 mm, which puts the r1 ankle at 58°, past its limit, so
    the pose is wrong on r1. The new tool uses `tools/tools_wheel_cart.py` (H 174, stagger ±20 mm).
  - A second env created in the same process reads zero wheel force.

Sweep: s3h settings (`--gait slow8z --ankle-mode shankloop --k-shank 1 --shank-limit 2 --ankle-enc --latency-ms 10`),
60 s, 1 env, no harness, Isaac Sim PhysX. Runs are `runs/gait/wheel_20261226-11*_crr*`.

| crr (total) | Stands | Slide mm (target 65) | Symmetry | Support slip fwd max | Static margin min (slide) | Pelvis pitch |
|---|---|---|---|---|---|---|
| 0.03 (≈ old model at 13 mm/s) | 60 s | 68.9 | 4.6 % | 0.4 mm | 5.3 mm | −2.4 … +4.6° |
| 0.06 | 60 s | 59.2 | 13.2 % ✘ | 16.3 mm ✘ | 4.3 mm | −2.0 … +4.7° |
| 0.10 (design equivalent) | fell 45.7 s | 22.4 | 4.0 % | 37.6 mm | < 0 | — |
| 0.12 (real, lower bound) | fell 21.6 s | 18.6 | 19.9 % | 35.4 mm | < 0 | up to +37° |
| 0.15 | fell 37.7 s | 14.6 | 11.5 % | 40.0 mm | < 0 | — |
| 0.20 | fell 54.3 s | 8.6 | 30.7 % | 46.1 mm | < 0 | — |
| 0.30 | 60 s (nothing slides) | 2.7 | 70 % | 51.1 mm | < 0 | −5.3 … +6.0° |

Mechanism (steady slides, trace contact forces):
- In the slow8z static plan the **slider carries ~3 N of the 4.07 N weight** and the toe-raised support only ~1 N
  (0.5–0.7 N on the toe pad + ~0.5 N on its front wheels, which it touches 32–55 % of the slide).
- The slider's resistance crr × 3 N therefore soon exceeds the grip of the lightly loaded support foot. Instead of the
  slider rolling back, the support foot is pushed forward:
  - crr 0.03: support foot −0.2 mm/s, slider −26.8 mm/s
  - crr 0.12: support +6.3 mm/s, slider −7.9 mm/s
  - crr 0.30: support +14.1 mm/s, slider −1.1 mm/s
- The 0.03 run reproduces the viscous baseline (`_final`: 68.3 mm, margin 4.5 mm), so the old results stand for a
  wheel at about 0.03.
- **Conclusion:** the 8 s static gait passes at a total rolling coefficient of 0.03 and fails at 0.06
  (the limit lies in between and was not bisected). The real wheels (> 0.12) cannot run it: fixing the wheel/clutch friction is a precondition for floor
  trials, and is not a matter of tuning.

## No-wheel test (2026-12-26)

Question: does the 8 s gait work without rolling wheels? I did not make a new cad version. Instead
`run_gait.py --wheel-lock` locks all four axles in both directions (ratchet spring around angle 0), so the wheels
become fixed skids at the same places. `--wheel-mu` sets the friction of the wheel shapes once at start
(`env.set_wheel_friction`, read back 0.1 on all 8 shapes). Same s3h settings, latency 10 ms fixed, 60 s, 1 env,
no harness, Isaac Sim PhysX.

| Case | Stands | Net travel | Slide per step | Support foot slip fwd | Notes |
|---|---|---|---|---|---|
| locked, μ 0.4 (PETG tyre; = real wheels jammed) | 60 s | **334 mm forward** | 0.6 mm | 46.9 mm mean, 53.5 max | Static margin p5 8.9 mm in the slide; pelvis pitch −4.1 … +3.9° |
| locked, μ 0.1 (PTFE skids in place of the wheels) | **fell 5.6 s** (first lower stage) | — | — | — | The support foot is back on its skids for most of the slide and slides forward ~40 mm (R −19 → +20 mm); the feet end up spread and the robot falls with the nose up (+35°) |

Mechanism, as in the sweep:
- The slider carries ~3 N and the toe-raised support ~1 N (μ 0.4: 0.77 N on the toe pad, 0.26 N on its skids).
- Without wheels the slider needs μ × 3 N to move, more than the support's grip, so the support foot is the one that
  slides. With μ 0.4 the robot walks forward instead of moonwalking backward.
- With μ 0.1 even the support foot's skids slide, and it falls during the first cycle.

The same static plan therefore cannot work on sliding (non-rolling) contact. A wheel-less foot would need a gait that
puts the weight on the toe-raised foot during the slide (the CLAUDE.md division of labor). With the 8 mm toe pad as
the only support, that is not statically stable at 1 cm.

## Bearing-drag method study (2026-12-26/27)

User, 2026-12-26: a new HF0306 one-way bearing turned by hand is about as stiff as a wheel, so the bearing itself
causes the drag, and it cannot be quantified yet. The floor is sandpaper (the wheels roll there, but stiffly). The
foot design must not change; the wheels may. The task was to find a way to walk with high bearing drag.

**Model.** `MoonwalkEnvCfg.wheel_drag_nm = (front, rear)`, a constant free-wheel torque per axle in N·m that does
not depend on the load, added to `wheel_crr` × F_n × r. `rear_free` removes the rear clutches (plain MR63ZZ
bearings). `floor_mu` sets the floor friction, `env.set_toe_friction` the toe pads (the shape whose friction is
0.75), and `--enc-limit` the hip/knee integrator limit. `plan_slow.py --bias` targets the slide toward the forward
edge of the allowed pelvis interval. `robustness.py` has the same wheel options; the bearing drag is scaled ×0.5–1.5
together with the rolling resistance.

**Score.** The largest bearing drag T per axle (mN·m) at which the gait still walks. "Walks" = stands 60 s, slide
≥ 58.5 mm, symmetry < 10 %, support-foot forward slip < 6.5 mm. The table also gives the static margin in the slide
(min / p5, −1000 = CoM outside the polygon), the pelvis pitch, and the support foot's share of the vertical load in
the slide (p5 / mean).

Base command: `run_gait.py --ankle-mode shankloop --k-shank 1 --shank-limit 2 --ankle-enc --latency-ms 10 --seconds
60 --wheel-crr 0.02` plus the method's flags. Conditions: Isaac Sim PhysX dt 1 ms, 1 env, no harness, no viewer.

Run tag key:
- `v0` = 4 clutches (`--wheel-drag T T`); `v1` = rear plain bearings (`--wheel-drag T 0.05 --rear-free`);
- `flat` = plan `flat8` (`plan_slow.py --toe 0 --lean 0 --robust`: the support foot stays flat);
- `T08` / `T10` = `--wheel-mu 0.8 / 1.0 --floor-mu 1.0`; `toe10` = `--toe-mu 1.0 --floor-mu 1.0`;
- `bias10` = plan `slow8z_b1.0_s0.5`; `bias10s3` / `toeT08bias` = plan `slow8z_b1.0_s3.0`; `flatbias` = `flat8_b1.0`;
- `sag2` / `sag3` = `--sag-ff-deg -2 / -3`; `E5` = `--k-enc 6 --enc-limit 5`; `E8` = `--k-enc 10 --enc-limit 8`;
- `flat12` / `slow12z` = 12 s cycles;
- `cand*` = flat8 + T08 + E5 with 4 clutches; `candT04` = the same with the stock tyre.

| run | stand | back mm | slide mm | sym % | sup slip fwd mm | margin slide min/p5 | pelvis pitch ° | support load share p5/mean % | gait OK |
|---|---|---|---|---|---|---|---|---|---|
| drag_v0_0.25 | 60 s | 596 | 67.7 | 2.9 | 0.53 | 2.2 / 6.1 | -2.28 … +4.33 | 10/23 | PASS |
| drag_v0_0.5 | fell 5.6 s | -9 | nan | nan | nan | - / - | -2.56 … +34.58 | - | fail |
| drag_v0_0.75 | fell 13.9 s | -5 | 24.9 | nan | 26.15 | -1000.0 / -2.0 | -4.12 … +32.41 | 0/26 | fail |
| drag_v0_1.0 | 60 s | -71 | 19.7 | 7.7 | 38.60 | -1000.0 / 6.0 | -5.07 … +5.02 | 0/26 | fail |
| drag_v0_1.5 | fell 26.6 s | 3 | 12.7 | 19.3 | 45.58 | -1000.0 / 5.7 | -3.90 … +31.87 | 0/25 | fail |
| drag_v1_0.25 | 60 s | 586 | 67.5 | 3.7 | 0.50 | 5.7 / 6.8 | -2.45 … +4.86 | 10/24 | PASS |
| drag_v1_0.5 | 60 s | 503 | 61.8 | 5.7 | 3.47 | 3.8 / 7.0 | -1.93 … +4.69 | 10/24 | PASS |
| drag_v1_0.75 | 60 s | 466 | 61.8 | 10.4 | 13.68 | -1000.0 / 5.6 | -2.68 … +4.89 | 9/25 | fail |
| drag_v1_1.0 | fell 5.5 s | -9 | nan | nan | nan | - / - | -2.92 … +35.22 | - | fail |
| drag_v1_1.5 | fell 45.8 s | -7 | 25.3 | 4.3 | 33.48 | -1000.0 / 5.0 | -6.04 … +44.93 | 0/25 | fail |
| flat_v0_0.5 | 60 s | 504 | 67.3 | 0.2 | 0.20 | 14.1 / 15.1 | -1.87 … +2.59 | 26/50 | PASS |
| flat_v0_1.0 | 60 s | 93 | 26.6 | 4.3 | 22.21 | 9.5 / 15.5 | -4.68 … +3.48 | 17/48 | fail |
| flat_v0_1.5 | 60 s | -14 | 16.9 | 19.9 | 26.46 | 3.8 / 15.5 | -4.32 … +3.57 | 14/47 | fail |
| flat_v0_2.0 | 60 s | -26 | 16.1 | 28.5 | 27.26 | 3.6 / 15.2 | -4.03 … +3.70 | 13/47 | fail |
| flat_v1_0.5 | 60 s | 508 | 67.2 | 0.9 | 2.79 | 12.3 / 14.7 | -1.58 … +3.82 | 32/53 | PASS |
| flat_v1_1.0 | 60 s | 321 | 54.8 | 11.9 | 17.07 | 9.9 / 14.1 | -2.73 … +3.57 | 27/50 | fail |
| flat_v1_1.5 | 60 s | 104 | 36.1 | 15.9 | 27.48 | 2.4 / 14.2 | -3.60 … +4.08 | 22/50 | fail |
| flat_v1_2.0 | 60 s | 32 | 30.5 | 12.9 | 31.95 | 2.2 / 13.5 | -3.36 … +4.20 | 18/49 | fail |
| tyre08_v1_0.75 | 60 s | 532 | 66.0 | 1.1 | 3.39 | -1000.0 / 6.4 | -2.53 … +4.80 | 10/25 | PASS |
| tyre08_v1_1.0 | fell 5.7 s | -10 | nan | nan | nan | - / - | -2.74 … +33.47 | - | fail |
| tyre08_v1_1.5 | 60 s | 356 | 55.4 | 14.9 | 24.12 | -5.9 / 7.4 | -3.54 … +3.43 | 0/24 | fail |
| toe10_v1_0.75 | 60 s | 461 | 61.4 | 12.8 | 16.19 | 4.1 / 5.9 | -2.46 … +4.93 | 9/26 | fail |
| toe10_v1_1.0 | fell 5.5 s | -9 | nan | nan | nan | - / - | -2.82 … +34.60 | - | fail |
| toe10_v1_1.5 | fell 45.8 s | -7 | 27.4 | 16.6 | 33.87 | -1000.0 / 5.8 | -6.07 … +42.71 | 0/27 | fail |
| bias10_v1_0.75 | 60 s | 383 | 50.6 | 3.2 | 12.92 | 3.3 / 7.6 | -3.01 … +3.86 | 9/30 | fail |
| bias10_v1_1.0 | 60 s | 277 | 46.3 | 14.4 | 25.75 | -1000.0 / 6.1 | -3.75 … +5.07 | 9/33 | fail |
| bias10s3_v1_0.75 | 60 s | 507 | 65.2 | 0.6 | 2.81 | -17.3 / 6.2 | -2.98 … +4.07 | 10/33 | PASS |
| bias10s3_v1_1.0 | 60 s | 445 | 60.7 | 11.1 | 13.50 | -18.2 / 5.9 | -2.94 … +4.27 | 10/32 | fail |
| sag2_v1_0.75 | 60 s | 430 | 59.2 | 10.8 | 13.66 | -1000.0 / 6.3 | -2.75 … +4.55 | 9/27 | fail |
| sag2_v1_1.0 | fell 5.5 s | -9 | nan | nan | nan | - / - | -2.90 … +34.62 | - | fail |
| sag3_v1_0.75 | 60 s | 449 | 60.7 | 7.0 | 14.08 | -1000.0 / 6.3 | -2.76 … +4.11 | 8/29 | fail |
| sag3_v1_1.0 | fell 5.5 s | -9 | nan | nan | nan | - / - | -4.14 … +35.07 | - | fail |
| flatT08_v0_1.0 | 60 s | 469 | 64.3 | 9.7 | 6.17 | 14.0 / 14.6 | -2.42 … +2.92 | 13/45 | PASS |
| flatT08_v0_1.5 | 60 s | 192 | 33.6 | 64.0 | 24.74 | 9.0 / 15.4 | -9.91 … +6.73 | 5/45 | fail |
| flatT08_v0_2.0 | 60 s | 39 | 23.2 | 39.8 | 28.60 | 9.6 / 14.3 | -3.68 … +3.25 | 0/45 | fail |
| flatT08_v0_3.0 | 60 s | -31 | 16.6 | 39.4 | 29.47 | 3.4 / 14.0 | -3.85 … +2.81 | 0/45 | fail |
| flatT08_v1_1.0 | 60 s | 325 | 55.9 | 4.6 | 15.12 | 11.9 / 13.8 | -2.51 … +3.02 | 24/49 | fail |
| flatT08_v1_1.5 | 60 s | 190 | 44.7 | 26.7 | 29.89 | 2.2 / 13.9 | -3.41 … +3.84 | 20/49 | fail |
| flatT08_v1_2.0 | 60 s | 80 | 35.4 | 25.2 | 33.34 | 1.9 / 12.9 | -3.57 … +4.13 | 16/49 | fail |
| flatT10_v0_2.0 | 60 s | 73 | 26.6 | 39.5 | 28.73 | 10.6 / 14.2 | -3.63 … +3.28 | 0/45 | fail |
| flatT10_v0_3.0 | 60 s | 6 | 19.4 | 54.5 | 29.42 | 3.4 / 13.9 | -3.96 … +3.02 | 0/45 | fail |
| flatbias_v1_1.0 | 60 s | 149 | 40.0 | 40.9 | 38.41 | 4.7 / 11.2 | -2.25 … +5.13 | 11/43 | fail |
| toeT08bias_v1_1.0 | 60 s | 505 | 65.3 | 3.1 | 5.69 | -17.5 / 5.7 | -3.25 … +4.40 | 9/32 | PASS |
| toeT08bias_v0_1.0 | 60 s | 6 | 30.4 | 19.3 | 40.76 | -2.2 / 8.1 | -3.91 … +4.21 | 0/29 | fail |
| toeT08bias_v1_1.5 | 60 s | 335 | 54.9 | 11.4 | 19.91 | 3.3 / 8.8 | -3.54 … +3.41 | 0/29 | fail |
| toeT08bias_v1_2.0 | 60 s | 22 | 32.2 | 30.3 | 42.74 | 1.7 / 8.5 | -4.16 … +4.92 | 0/32 | fail |
| toeT08biasE5_v1_1.5 | 60 s | 276 | 49.5 | 21.1 | 26.81 | 1.2 / 8.8 | -3.29 … +2.78 | 0/28 | fail |
| flatT08E5_v0_1.5 | 60 s | 396 | 55.0 | 9.8 | 7.66 | 13.4 / 14.7 | -1.57 … +1.31 | 23/49 | fail |
| flatT08E5_v0_1.0 | 60 s | 504 | 66.9 | 1.5 | 0.24 | 12.5 / 14.6 | -1.45 … +1.33 | 33/51 | PASS |
| flatT08E5_v0_2.0 | 60 s | 177 | 33.9 | 43.1 | 20.08 | 10.1 / 15.4 | -3.29 … +2.91 | 0/51 | fail |
| flatT08E5_v1_1.0 | 60 s | 454 | 63.9 | 1.9 | 3.97 | 12.8 / 14.4 | -1.91 … +4.64 | 31/51 | PASS |
| flatT08E5_v1_1.5 | 60 s | 403 | 60.7 | 8.3 | 8.21 | 12.6 / 14.3 | -1.86 … +4.31 | 31/51 | fail |
| flatE5_v0_1.0 | 60 s | 162 | 31.6 | 15.6 | 11.88 | 12.9 / 14.7 | -2.21 … +2.71 | 34/53 | fail |
| toeE5_v1_0.75 | 60 s | 480 | 60.9 | 1.3 | 12.45 | 2.0 / 7.8 | -2.10 … +3.50 | 7/22 | fail |
| flatT08E8_v0_1.5 | 60 s | 380 | 55.0 | 12.7 | 10.05 | 13.2 / 14.8 | -1.27 … +3.23 | 21/49 | fail |
| flatT08E8_v0_2.0 | 60 s | 159 | 31.0 | 45.3 | 18.97 | 9.7 / 17.0 | -2.05 … +3.10 | 0/52 | fail |
| flat12T08_v0_1.5 | 60 s | 154 | 42.3 | 53.5 | 22.75 | 12.0 / 15.7 | -5.88 … +2.62 | 9/48 | fail |
| slow12z_v1_1.0 | 60 s | 284 | 60.7 | 12.2 | 15.19 | 5.7 / 6.9 | -2.67 … +3.71 | 7/25 | fail |
| cand_0.25 | 60 s | 525 | 67.1 | 0.6 | 0.03 | 12.7 / 14.5 | -1.49 … +2.44 | 34/52 | PASS |
| cand_0.5 | 60 s | 501 | 66.5 | 0.8 | 0.03 | 12.8 / 14.6 | -1.40 … +2.63 | 30/51 | PASS |
| cand_1.25 | 60 s | 468 | 63.2 | 0.1 | 2.79 | 12.5 / 14.7 | -1.46 … +1.16 | 31/51 | PASS |
| candT04_0.5 | 60 s | 497 | 66.2 | 0.6 | 0.15 | 12.6 / 14.6 | -1.47 … +2.62 | 32/51 | PASS |
| cand_export | 60 s | 504 | 66.9 | 1.5 | 0.24 | 12.5 / 14.6 | -1.45 … +1.33 | 33/51 | PASS |

Findings:
- **Toe gait:** the slider carries ~75 % of the weight; the support carries ~25 % on average and ~10 % at p5.
  - Ankle play drops the support foot onto its front wheels, which are locked forward but skid at tyre μ × a small load.
  - The toe pad's friction is irrelevant (toe10).
  - The toe gait fails at T 0.5 with 4 clutches and at 0.75 with rear plain bearings. The real wheels (> 0.12
    equivalent, ≥ ~0.7 mN·m) are beyond it.
- **Methods that did not help:** support-ankle preload, CoM bias without giving up margin, a slower cycle.
- **Flat support** raises the support's share to ~50 % (p5 ≥ 30 %) on two locked axles, and its static margin is
  12–14.6 mm planned.
  - With tyre 0.8 and the stronger integrator (E5) it passes **the full acceptance** up to T 1.25.
  - At 1.5 it is borderline (slide 55 mm, slip 7.7 mm); at 2.0 it fails.
  - E8 is no better than E5.
- **Candidate** (`cand_export`, T 1.0, tyre 0.8, floor 1.0): `runs/gait/wheel_20261227-000042_cand_export`.
  - Acceptance all ✔: slide 66.9 mm, symmetry 1.5 %, slip 0.24 mm, static margin min 12.5 mm (never < 10 mm),
    pelvis pitch −1.45 … +1.33°, tracking p99 1.40°, torque p99 ≤ 0.09 N·m.
  - Cycle plots and trajectory (+6.7 mm lateral over 504 mm, 13 mm/m) are in the run folder.
  - Robustness: `runs/robustness/wheel_random_64env_20261226-234004`, 64/64 stand 60 s with bearing drag ×0.5–1.5
    around 1.0 and the v18 randomization; backward 103–509 mm, mean 450.
  - Exported with `--export ../../firmware/handoff/drag_flat8/data`; replay 1.46e-7 rad.
- Cost: no heel-toe illusion; both soles stay flat.
- Hand-off for the robot computer: `firmware/handoff/drag_flat8/HANDOFF_DRAG.md`.


## Foot-structure sweep (what-if study, 2026-12-28)

User, 2026-12-28: "Suppose the foot is now modified: simulate many different foot structures"; at least 10 new feet,
compared for good and bad points. Continues the bearing-drag study above: the question is which foot geometry lets
the robot walk with a stiff one-way bearing.

**What this is, and is not.** A simulation-side screen on the cad/v7 r1 robot. A foot variant only moves the
foot's collision primitives (toe pad, sole and foot-body boxes, wheel spheres and axles) with the cad/v7 `urdf.py`
formulas. Link masses and the visual meshes stay the r1 ones, except the wheel mass (∝ diameter²). The MP4s
therefore show r1's feet. Nothing in `cad/` was touched. A chosen foot must go through a new cad version (phase 1
analysis, `build.py`, `checks.py`, re-import) and a new train version before anything is built (root CLAUDE.md
hand-off rules).

**Code (v18, all no-ops while `MOONWALK_FOOT` is unset).**

| file | change |
|---|---|
| `lib/foot_variant.py` (new) | variant yaml → `geometry.foot` overrides (deep merge); sole clearance derived from the wheel (clutch seat d/2 − 4.25 mm); collision primitives and toe-pad corners from the cad/v7 `urdf.py` formulas |
| `lib/snapshot.py` | `robot()` applies the active variant; `usd_path()` returns the variant USD |
| `lib/static_model.py` | toe-pad corners, wheel radius / track and axle positions from the variant (r1 values unchanged when unset) |
| `tools/plan_slow.py`, `lib/slow_gait.py` | the plan records its foot; loading a plan with a different `MOONWALK_FOOT` raises |
| `tools/make_foot_usd.py` (new) | copies the snapshot USD to `runs/footsweep/usd/<name>/` and moves the foot primitives / wheel joints (pure pxr) |
| `tools/footsweep_report.py` (new) | collects the runs → `runs/footsweep/report.md`, `results.json`, `score.png`, `slide_vs_drag.png` |

Checks:
- The `base` variant writes the same USD as the snapshot (pad centre 35.5365 / −22.1924 mm etc., differences
  < 1e-7 m), and its plans equal `slow8z` / `flat8` (joint angles identical, margins within 4e-7 mm).
- A 4 s comboB run put the wheel centres 8 mm above the floor (Ø16) at axle y +18 / −20, as designed.

**Variants** (`runs/footsweep/variants/*.yaml`). Every variant keeps ankle height 28 mm. The flat-foot toe pad clears
the floor (recess 0.94–4.14 mm), the sole plate clears by 1.75–5.75 mm, and the foot is ≤ 68 mm (0.38 × 180 mm
leg).
- **base**: control: r1 as built (cad/v7), through the variant path
- **comboA**: sw6 + d16: early toe pad and larger wheels
- **comboB**: toe46 + face11/sw6 + d16 + rear axle -20 / heel 22: long flat toe pad, large wheels, long wheelbase (foot 68)
- **comboC**: comboB without the lowered switch-over (pad face 18 / switch 10 kept) and with 20 mm wheels: forefoot 46, pad 12, front axle 18, rear axle -20 (foot 68)
- **d16**: wheels 12 -> 16 mm: same bearing torque gives 3/4 the force at the tyre; sole plate 3.75 mm up
- **d20**: wheels 12 -> 20 mm: half the tyre force per bearing torque; sole plate 5.75 mm up, axle 18 mm below the ankle
- **fa20**: front axle 14 -> 20 mm (wheelbase 29 -> 35): longer support under the flat foot
- **fa8**: front axle 14 -> 8 mm (wheelbase 23): the toe pad sits further ahead of the pivot
- **face11**: pad face 18 -> 11 deg (= planned toe angle) and switch 6: the pad face lies flat on the floor at the toe pose (area, not edge contact)
- **pad14**: toe pad 8 -> 14 mm long (rear edge moves back from y 32 to 26), switch 10
- **ra22**: rear axle -15 -> -22, heel 22 -> 28 (foot 68 mm = the 0.38 x leg limit): wheelbase 36
- **sw3**: switch-over 10 -> 3 deg: pad rear edge almost at wheel level
- **sw6**: switch-over 10 -> 6 deg: toe pad rear edge lowered (thicker wedge), so the pad takes the load earlier; planned toe 11 deg is 5 deg past it (> ankle play)
- **toe46**: forefoot 40 -> 46 mm with a 12 mm pad and the front axle at 18 (foot 68 mm): toe support further ahead
- **wide54**: foot 44 -> 54 mm wide (wheels 5 mm further out each side): lateral margin

d20 / comboC: the Ø20 wheel top (8 mm below the ankle) overlaps the r1 foot-body box laterally. A real design needs
a relieved foot body.

**Method.**
- Per variant, two plans: `plan_slow.py --toe 11 --lean 0 --robust` (toe gait, as slow8z) and `--toe 0` (flat
  gait, as flat8) → `plan/footsweep/<variant>_{toe,flat}`.
- Run command: `run_gait.py --ankle-mode shankloop --k-shank 1 --shank-limit 2 --ankle-enc --latency-ms 10
  --seconds 60 --wheel-crr 0.02 --k-enc 6 --enc-limit 5 --wheel-drag T T` (4 clutches).
- Conditions: Isaac Sim PhysX dt 1 ms, control 100 Hz, 1 env, no harness, no viewer.
- Round 1: stock tyre μ 0.4, floor 0.9. Ladder T = 0.25 / 0.5 / 0.75 / 1.0 / 1.5 / 2.0 mN·m per axle; a chain
  stops after two non-walking steps.
- Round 2: `--wheel-mu 0.8 --floor-mu 1.0` (the drag_flat8 candidate's wheels), flat gait,
  T = 1.0 / 1.25 / 1.5 / 2.0 / 2.5 / 3.0.
- "Walks" is as in the bearing-drag study.
- Score = the highest T with every lower ladder step walking.
- Run folders: `runs/gait/wheel_*_fs_<variant>_<gait>_<T>` (round 2: `_fsT08_`); logs in `runs/footsweep/logs/`.
- 146 runs in all, plus 5 robustness runs and 2 MP4s.

### Round 1: stock tyre μ 0.4

Metrics at the score's drag. Planned margin = `plan_slow` path minimum over leans 0 / ±1.5°.

| foot | gait | planned margin (worst lean) mm | ladder 0.25 / 0.5 / 0.75 / 1 / 1.5 / 2 mN·m | score mN·m | slide mm | sup slip fwd mm | sim margin slide min mm | pelvis pitch ° | support share p5/mean % |
|---|---|---|---|---|---|---|---|---|---|
| base | toe | 8.5 | ✔ ✘ ✘ · · · | **0.25** | 66.8 | 5.75 | 2.3 | -1.9 … +3.8 | 7/22 |
| base | flat | 12.0 | ✔ ✔ ✔ ✘ ✘ · | **0.75** | 59.1 | 4.10 | 13.6 | -1.5 … +3.4 | 27/50 |
| comboA | toe | 7.1 | ✘ ✘ · · · · | **0** | - | - | - | - | -/- |
| comboA | flat | 12.0 | ✔ ✔ ✔ ✔ ✘ ✘ | **1** | 61.1 | 2.27 | 13.8 | -1.6 … +3.4 | 31/51 |
| comboB | toe | 10.1 | ✔ ✘ ✘ · · · | **0.25** | 66.2 | 3.47 | 8.6 | -1.7 … +4.7 | 4/24 |
| comboB | flat | 16.5 | ✔ ✔ ✔ ✔ ✘ ✘ | **1** | 66.3 | 0.34 | 17.2 | -1.3 … +2.7 | 32/50 |
| comboC | toe | 11.7 | ✔ ✔ ✘ ✘ · · | **0.5** | 62.3 | 5.62 | 8.5 | -1.7 … +3.8 | 8/21 |
| comboC | flat | 16.5 | ✔ ✔ ✔ ✔ ✔ ✘ | **1.5** | 64.1 | 1.82 | 17.2 | -1.2 … +2.9 | 35/52 |
| d16 | toe | 8.5 | ✔ ✘ ✘ · · · | **0.25** | 65.8 | 3.35 | 7.7 | -1.9 … +3.9 | 7/23 |
| d16 | flat | 12.0 | ✔ ✔ ✔ ✔ ✘ ✘ | **1** | 61.1 | 2.28 | 13.2 | -1.5 … +3.0 | 31/51 |
| d20 | toe | 8.5 | ✔ ✘ ✔ ✘ ✘ · | **0.25** | 68.5 | 1.50 | 7.5 | -1.9 … +3.5 | 8/22 |
| d20 | flat | 12.0 | ✔ ✔ ✔ ✔ ✘ ✘ | **1** | 66.1 | 0.42 | 12.9 | -1.5 … +2.6 | 35/51 |
| fa20 | toe | 10.8 | ✔ ✘ ✘ · · · | **0.25** | 64.2 | 4.30 | 6.8 | -3.5 … +3.5 | 9/24 |
| fa20 | flat | 15.0 | ✔ ✔ ✔ ✘ ✘ · | **0.75** | 65.8 | 1.12 | 9.9 | -2.8 … +1.2 | 27/53 |
| fa8 | toe | 4.1 | ✔ ✘ ✘ · · · | **0.25** | 68.1 | 1.81 | 6.4 | -1.3 … +3.6 | 10/24 |
| fa8 | flat | 9.0 | ✔ ✔ ✘ ✘ · · | **0.5** | 64.1 | 0.51 | 11.0 | -1.2 … +3.3 | 25/48 |
| face11 | toe | 6.9 | ✘ ✘ · · · · | **0** | - | - | - | - | -/- |
| face11 | flat | 12.0 | ✔ ✔ ✔ ✘ ✘ · | **0.75** | 59.1 | 3.15 | 13.6 | -1.4 … +3.4 | 27/50 |
| pad14 | toe | 8.5 | ✔ ✘ ✘ · · · | **0.25** | 68.9 | 2.04 | 1.9 | -3.1 … +3.7 | 7/25 |
| pad14 | flat | 12.0 | ✔ ✔ ✔ ✘ ✘ · | **0.75** | 59.1 | 3.15 | 13.6 | -1.4 … +3.4 | 27/50 |
| ra22 | toe | 10.9 | ✘ ✘ · · · · | **0** | - | - | - | - | -/- |
| ra22 | flat | 15.6 | ✔ ✔ ✘ ✘ · · | **0.5** | 65.8 | 1.62 | 17.3 | -1.1 … +2.6 | 21/48 |
| sw3 | toe | 6.9 | ✘ ✘ · · · · | **0** | - | - | - | - | -/- |
| sw3 | flat | 12.0 | ✔ ✔ ✔ ✘ ✘ · | **0.75** | 59.1 | 3.15 | 13.6 | -1.4 … +3.4 | 27/50 |
| sw6 | toe | 6.9 | ✘ ✘ · · · · | **0** | - | - | - | - | -/- |
| sw6 | flat | 12.0 | ✔ ✔ ✔ ✘ ✘ · | **0.75** | 59.1 | 3.15 | 13.6 | -1.4 … +3.4 | 27/50 |
| toe46 | toe | 10.0 | ✔ ✘ ✘ · · · | **0.25** | 63.5 | 5.88 | 5.8 | -3.0 … +3.6 | 9/24 |
| toe46 | flat | 14.0 | ✔ ✔ ✔ ✘ ✘ · | **0.75** | 63.4 | 1.66 | 9.8 | -2.2 … +1.2 | 29/51 |
| wide54 | toe | 9.7 | ✘ ✘ · · · · | **0** | - | - | - | - | -/- |
| wide54 | flat | 12.1 | ✔ ✔ ✔ ✘ ✘ · | **0.75** | 60.9 | 4.20 | 11.0 | -2.1 … +2.7 | 28/51 |

### Round 2: tyre μ 0.8, floor μ 1.0, flat gait

| foot | ladder 1 / 1.25 / 1.5 / 2 / 2.5 / 3 mN·m | score mN·m | slide mm | sup slip fwd mm | sim margin slide min mm | pelvis pitch ° |
|---|---|---|---|---|---|---|
| base | ✔ ✔ ✘ ✘ · · | **1.25** | 63.6 | 2.85 | 12.6 | -1.4 … +2.7 |
| comboB | ✔ ✔ ✔ ✘ · ✘ | **1.5** | 67.7 | 0.23 | 17.2 | -1.2 … +2.2 |
| comboC | ✔ ✔ ✔ ✔ ✔ ✘ | **2.5** | 64.0 | 5.86 | 17.5 | -1.4 … +3.1 |
| d16 | ✔ ✔ ✔ ✘ · ✘ | **1.5** | 66.2 | 0.64 | 12.7 | -1.5 … +2.7 |
| d20 | ✔ ✔ ✔ ✔ ✘ ✘ | **2** | 65.4 | 1.32 | 12.9 | -1.5 … +2.5 |

Charts: `runs/footsweep/score.png` (score per foot and condition) and `runs/footsweep/slide_vs_drag.png` (slide
and support slip against drag).

### Full acceptance and robustness of the best feet

Full acceptance (`validate.py`, 60 s, 1 env):
- comboC stock tyre T 1.0, comboC tyre 0.8 T 1.0 / 1.5 and d20 tyre 0.8 T 1.5 pass every row: stand 60 s, slide
  66.7–67.2 mm, symmetry ≤ 2.6 %, support slip ≤ 0.25 mm, static margin in the slide ≥ 12.8 mm (comboC 17.1),
  sole plate never < 5.7 mm, body lean −3.3°, pelvis pitch −1.5 … +2.8°, tracking p99 ≤ 1.38°, torque
  p99 ≤ 0.09 N·m, no saturation.
- d20 stock tyre T 0.75 passes too.

Robustness (`robustness.py --gait footsweep/<v>_flat --ankle-mode shankloop --ankle-enc --k-enc 6 --enc-limit 5
--wheel-crr 0.02 --wheel-drag T T [--wheel-mu 0.8 --floor-mu 1.0]` with `MOONWALK_FOOT` set):
- 64 envs, 60 s, no harness.
- v18 randomization: friction ±30 %, mass ±15 %, electronics ±50 % / ±1 cm, latency 9–20 ms, Kp ×0.4–1.2,
  dead band ×0.5–1.5, ankle play 1.5–2.5°, derating ×0.8–1, rolling resistance and bearing drag ×0.5–1.5.
- The robustness `conditions` string does not name the foot; the `timing` field does (`footsweep/<v>_flat`).

| foot | tyre | T mN·m | stand 60 s | backward mm in 60 s (min / mean / max) | folder |
|---|---|---|---|---|---|
| r1 (drag_flat8 candidate, for reference) | 0.8 | 1.0 | 64/64 | 103 / 450 / 509 | `runs/robustness/wheel_random_64env_20261226-234004` |
| d20 | 0.8 | 1.0 | 64/64 | 396 / 497 / 520 | `runs/robustness/wheel_random_64env_20261228-131337` |
| d20 | 0.8 | 1.5 | 64/64 | 227 / 475 / 513 | `runs/robustness/wheel_random_64env_20261228-133406` |
| d20 | 0.4 | 0.75 | 64/64 | 274 / 488 / 530 | `runs/robustness/wheel_random_64env_20261228-135004` |
| comboC | 0.8 | 1.5 | 64/64 | 322 / 495 / 516 | `runs/robustness/wheel_random_64env_20261228-143951` |
| comboC | 0.4 | 1.0 | 64/64 | 222 / 475 / 519 | `runs/robustness/wheel_random_64env_20261228-144422` |

MP4s (20 s, side camera, r1 visuals):
- `runs/gait/wheel_20261228-141342_fsmp4_d20_flat_T08_1.5/walk_wheel.mp4`
- `runs/gait/wheel_20261228-142026_fsmp4_comboC_toe_0.5/walk_wheel.mp4`

### Findings

1. **No foot geometry rescues the toe gait.** r1 manages 0.25 mN·m.
   - Every round-1 variant scores 0.25 or 0. Only comboC reaches 0.5, and it fails the full acceptance there
     (static margin 8.5 mm, pelvis pitch +3.8°).
   - The cause is unchanged: during the slide the support foot carries 0–10 % of the weight at p5 and ~22 % on
     average, so its grip is tyre or pad μ × a small load.
   - Larger wheels halve the support slip at 0.5 mN·m (r1 17 mm → d16 9, d20 8.6, comboB 10), but not below the
     6.5 mm limit.
2. **Lowering the switch-over angle hurts the toe gait** (sw6, sw3, face11, comboA: score 0; sw3 falls within 1.4–2.9 s, the others at
   10.6–26.9 s).
   - With the pad taking the load earlier, the toe foot pivots about the pad's rear edge, nearer the ankle. The
     planned margin drops 8.5 → 6.9 mm, and the support share at p5 falls to ~4 %.
   - This contradicts the earlier expectation (the "foot changes" answer of 2026-12-27) that a 5–6° switch-over
     would help.
3. **Larger wheels are the strongest lever for the flat gait.** At the same bearing torque the tyre force is T / r.
   - Stock tyre: r1 0.75 → d16 / d20 / comboA / comboB 1.0 → comboC 1.5 mN·m.
   - Tyre 0.8: r1 1.25 → d16 / comboB 1.5 → d20 2.0 → comboC 2.5 (marginal: slip 5.86 mm, pitch +3.07°).
4. **A longer forefoot with the axles spread raises the static margin** (comboB / comboC flat 17 mm vs r1 13–14 mm;
   planned 16.5 vs 12.0 mm).
   - Alone it does not raise the drag score (toe46 0.75, fa20 0.75).
   - With large wheels (comboC) it gives the best of both.
5. **Changes with no effect or a negative one:**
   - foot width (wide54: flat 0.75, toe 0);
   - pad length / angle in the flat gait (the pad never touches);
   - moving the front axle back (fa8: flat 0.5);
   - moving the rear axle back (ra22: flat 0.5, toe 0).
6. **Resolution: one ladder step.**
   - sw3 / sw6 / face11 / pad14 give bit-identical flat-gait runs (their pads never touch).
   - base, whose USD differs only by < 1e-7 m rounding, differs near its limit (slip 4.10 vs 3.15 mm at 0.75).
   - d20's toe ladder is non-monotonic (0.5 ✘, 0.75 ✔).

**Ranking for a bearing-drag-tolerant foot (flat gait):** comboC > d20 > comboB ≈ d16 > r1. comboC with stock tyres
passes the full acceptance at 1.0 mN·m and walks to 1.5. With μ 0.8 tyres it passes at 1.5 and walks to 2.5.

Cost of comboC:
- foot 68 mm (at the 0.38 × leg limit);
- Ø20 wheels, sole plate 5.75 mm up (the user's "as close to the floor as possible" asks for less);
- a relieved foot body;
- +23 g of wheel mass (four Ø20 wheels at 9.0 g instead of 3.3 g, estimate);
- the flat gait (no heel-toe illusion).

If the heel-toe look must stay, none of the 15 feet is enough. The toe gait needs a different support mechanism, not a
different foot outline.

Next step if the user picks a foot: a new cad version with that foot (phase 1: switch-over, pad clearance, sole
clearance, mass; phase 2: model, checks), then a new train version.

## Toe-gait search at fixed bearing drag (2026-12-28)

Question (user): with the bearing free-wheel drag unchanged, find any way to make the **toe gait** (support foot on its
toe pad) walk, and keep trying until it does.

Success definition used:
- bearing drag 0.75 mN·m per axle;
- 4 one-way clutches;
- the support foot actually on its toe pad;
- first "walks" (stands 60 s, slide ≥ 58.5 mm, symmetry < 10 %, support forward slip < 6.5 mm);
- then the full acceptance table (`tools/validate.py`).

This supersedes the last paragraph of the foot sweep above ("none of the 15 feet is enough").

All numbers below come from the same conditions unless a row says otherwise:
- 1 env, 60 s, no harness, no viewer, PhysX dt 1 ms, control 100 Hz;
- r1 + foot variant, servo latency 10 ms fixed;
- servo model `servo_measured`: ankle play 2.0° after the encoder, stop-short band L 1.5 / R 0.7°;
- shankloop controller, k_enc 6 (limit 5°), toe-ankle encoder integrator, k_shank 1 (limit 2°);
- Coulomb rolling crr 0.02, stock tyre μ 0.4.

79 runs in all (`runs/toegait/`: `rows.md`, `progress.log`, `logs/`). Run folders are `runs/gait/wheel_*_tg_<tag>`.

### Result

**The toe gait passes the full acceptance table at 0.75 mN·m** (`wheel_20261228-205243_tg_h20_br08l7`, latency 7 ms).
It uses the real servo play and dead band, and no torque press:

| Metric | Measured | Criterion |
|---|---|---|
| Standing | 60 s, no fall | 60 s |
| Slide (steady, 10 slides) | 67.8 mm (66.9–68.5) | > 58.5 mm |
| Symmetry | 1.5 % | < 10 % |
| Support slip forward / backward | 1.95 / 0.39 mm | < 6.5 mm |
| Static margin by stage (min) | rise 10.7, slide 10.1, lower 18.6, flat 19.1 mm | ≥ 10 mm |
| Static margin whole run (min) | fore-aft 10.1, lateral 13.0 mm | ≥ 10 mm |
| Sole plate | never within 0.5 mm (lowest 5.69 mm) | 0 % |
| Sliding sole parallel | p99 0.22°, both axles down 100 % | p99 < 1.5°, > 95 % |
| Body lean / pelvis pitch | +0.5° / −2.75 … +2.90° | ≤ 4° / ±3° |
| Zone switching | 0.0 % wrong | < 5 % |
| Tracking error | max 3.52° | < 5° |
| Torque | p99 ≤ 0.162 N·m, sat 0 % | p99 ≤ 0.62 |
| Joint speed | p99 52°/s | < 307°/s |

Support-foot load share: p5 11 %, mean 38 %. The r1 toe gait had 0–10 % at p5 with the foot on its front wheels.

**The configuration:**
1. **Foot `comboH4`** (`runs/footsweep/variants/comboH4.yaml`): comboC (Ø20 wheels, toe 46, pad 12, axles +18 / −20,
   foot 68) with the whole sole and its wheels shifted 4 mm outward. Width stays 44; the inner wheels move from ±8 to
   ±12 mm.
2. **Plan `footsweep/comboH4_toe14_br08`:** `plan_slow.py --toe 14 --lean 0 --robust --bias-rise 0.8`. The toe angle is
   14° (r1 plan: 11°), and in the rise the pelvis path sits at 80 % of the admissible band (forward).
3. **Controller:**
   - `--hip-psi-k 0.2`: both hip targets += 0.2 × pelvis pitch; the hip encoder integrator tracks plan + correction.
   - `--slow-ramp 16`: plan-gait clock eases in over 16 s.

Command:
```
MOONWALK_STRUCTURE=r1 MOONWALK_FOOT=$PWD/runs/footsweep/variants/comboH4.yaml isaaclab.sh -p tools/run_gait.py \
  --gait footsweep/comboH4_toe14_br08 --ankle-mode shankloop --k-shank 1 --shank-limit 2 --ankle-enc --k-enc 6 \
  --enc-limit 5 --latency-ms 7 --seconds 60 --wheel-crr 0.02 --wheel-drag 0.75 0.75 --slow-ramp 16 --hip-psi-k 0.2
```

**It is at the edge of the criteria.** The same configuration at other fixed latencies:

| Latency | Slide margin min / p5 | Whole-run fore-aft min | Pelvis pitch | Full acceptance |
|---|---|---|---|---|
| 5 ms | 10.0 / 10.9 | 6.4 | −2.75 … +3.38° | ✘ |
| 6 ms | 9.1 / 10.9 | 9.1 | −2.67 … +3.24° | ✘ |
| **7 ms** | **10.1 / 10.9** | **10.1** | **−2.75 … +2.90°** | **✔** |
| 8 ms | 7.7 / 10.5 | 6.5 | −2.41 … +3.16° | ✘ |
| 9 ms | 9.0 / 10.7 | 9.0 | −2.90 … +2.89° | ✘ (margin only) |
| 10 ms | 10.3 / 10.9 | −13.1 (one 10 ms sample, lower stage) | −2.68 … +3.05° | ✘ |

Every run walks: slip 1.7–2.7 mm, slide 67–68 mm. The p5 margins are always ≥ 10.5 mm. The failing minima are single
10–20 ms events where the robot rocks: one wheel or pad corner lifts > 0.5 mm, leaving a 3-point polygon. The pitch
overshoots are ≤ 0.4°.

**Robustness** (`tools/robustness.py`, 64 envs, 60 s, randomized):
- friction ±30 %, mass ±15 %, electronics ±50 % / ±1 cm;
- latency 9–20 ms;
- Kp ×0.4–1.2, dead band ×0.5–1.5, ankle play 1.5–2.5°, derating ×0.8–1.0;
- rolling resistance and bearing drag ×0.5–1.5.

Result (`runs/robustness/wheel_random_64env_20261228-213338`):
- standing 64/64 (criterion ≥ 90 %);
- backward mean 472 mm, median 513, p5 252, min −3 mm;
- 54/64 envs ≥ 400 mm.

Distance correlates with the drag scale (r = −0.59) and the friction scale (+0.22), not with latency (+0.07). The 4 envs
under 300 mm had drag ×1.2–1.5 (≈ 0.9–1.1 mN·m) or friction ×0.8–0.9.

A first run with the same seed (`…-211530`, no per-env output) gave standing 64/64 and backward mean 462, max 576 mm.
The runs are not bit-reproducible.

Reference: the r1 flat-gait candidate scored 103 / 450 / 509 mm (min / mean / max).

MP4: `runs/gait/wheel_20261228-213810_tgmp4_h4br08l7/walk_wheel.mp4` (40 s, latency 7 ms). Visual meshes are r1's; only the
collision primitives move with the foot variant.

### What each lever did (0.75 mN·m, 4 clutches)

Columns:
- back = backward distance (mm);
- slide (mm);
- sym = symmetry (%);
- slip = support forward slip (mm);
- margin = static margin min / p5 (mm);
- share = support load share p5 / mean (%).

"walks" = the walking criteria above.

| Step | Run | back | slide | sym | slip | margin | pitch (°) | share | walks |
|---|---|---|---|---|---|---|---|---|---|
| r1 foot, 11° toe (reference) | b_ref | 18 | 28.8 | 30.9 | 39.4 | 1.4 / 7.6 | −3.2 … +3.3 | 0/26 | ✘ |
| comboC, 11° toe | c_ref | 541 | 63.6 | 5.7 | 9.7 | 8.5 / 9.5 | −1.5 … +3.6 | 9/22 | ✘ |
| comboC, ankle play 0 + dead band 0 (ideal servo) | c_p0b0 | 510 | 62.2 | 1.0 | 5.6 | 5.6 / 8.4 | −2.1 … +3.1 | 11/37 | ✔ |
| comboC, unguarded 0.05 N·m toe press | c_tp05 | 554 | 67.5 | 2.0 | 2.6 | 4.7 / 9.0 | −7.6 … +4.5 | 13/33 | ✔ (lucky, see below) |
| **comboC, 15° toe** (real servo) | c_t15 | 628 | 68.1 | 8.9 | 5.8 | 8.5 / 10.3 | −3.0 … +4.2 | 5/28 | ✔ |
| + 16 s clock ramp | c7_t15sr16 | 549 | 67.7 | 4.4 | 3.1 | 8.1 / 10.4 | −3.5 … +3.6 | 5/27 | ✔ |
| comboH4 (sole 4 mm outward) | h11_4 | 535 | 67.3 | 2.4 | 2.5 | 9.9 / 10.7 | −3.1 … +3.6 | 9/28 | ✔ |
| + hip pitch gain 0.2 | h12_4hk | 535 | 67.1 | 2.5 | 2.2 | 9.9 / 10.8 | −3.2 … +3.1 | 10/32 | ✔ |
| + 14° toe | h13_4t14hk | 539 | 67.5 | 0.4 | 2.2 | 9.9 / 10.9 | −2.8 … +3.0 | 12/29 | ✔ |
| + rise bias 0.8 | h17_br08 | 546 | 68.0 | 1.8 | 2.1 | 10.3 / 10.9 | −2.7 … +3.05 | 11/31 | ✔ |
| same, latency 7 ms | h20_br08l7 | 546 | 67.8 | 1.5 | 1.95 | 10.1 / 10.9 | −2.75 … +2.90 | 11/38 | ✔ **full acceptance** |

### Why each step worked

1. **Toe 15° (from 11°): the support foot stays on its pad with the real servo.**
   - The r1 toe angle was 1° past the 10° switch-over. The ankle play (2°) plus the stop-short band (up to 1.5°) is
     larger than that gap, so the support foot fell back onto its front wheels (μ 0.4) and slid.
   - Setting the play and band to zero (c_p0b0) proved this was the cause.
   - 14–15° gives 4–5° of room. 13° is not enough (slip 8.4) and 17° is too much (symmetry 16.5 %).
2. **comboH4: the lateral margin.**
   - The measured margin minimum on comboC sat at 8.5 mm in run after run.
   - Cause: at the start of each slide the robot rolls 0.2–1.9° toward the support side. Only the support pad's outer
     corner and the slider's inner wheels stay within 0.5 mm of the floor, so the margin is the distance from the CoM
     to the slider's inner-wheel line (x = ±8 mm).
   - Widening the foot symmetrically to 54 mm (comboD) leaves 2 mm between the feet (centres are 56 mm apart). It
     failed: slide 33 mm, slip 40 mm.
   - Widening outward only (comboE 50 mm / +3, comboF 56 mm / +6) does not move the inner wheels, and the margin
     stayed at 8.3 mm.
   - A 15° pad face lying flat at the toe pose (comboG) did not help either: margin 8.5, slip 11–13 mm.
   - Shifting the sole outward with the width kept (comboH4: inner wheels at ±12 mm) raised the lateral minimum to
     11–13 mm. comboH6 (+6) is worse: fore-aft 2.2 mm, lateral 5.3 mm.
3. **Hip pelvis-pitch feedback, 0.2.**
   - Pelvis pitch overshoots came in the rise and early slide of the first cycles.
   - With the feet held by the floor, pelvis = foot − hip + knee − ankle, so more hip flexion tilts the pelvis back
     without changing the shank pitch the flat-ankle loop watches.
   - Sign checked: +0.5 cut the nose-up peak 3.57 → 2.57°; −0.5 made it 5.64°.
   - Gain matters: 0.3 gives slip 6.53; 0.25 on comboC gives slip 10.7; 0.5 gives slip 7.6 and margin 5.9; 1.0 falls
     backward at 13 s.
4. **Rise bias 0.8: the back edge in the rise.**
   - After comboH4 the steady minimum (9.9 mm) was on the back edge, from the support pad to the slider's rear wheels.
   - A whole-gait plan lean of −0.5 / −1 / −2° moves the CoM forward (+1° is the sign check: rise min 8.5) but costs
     the slide and lower margins.
   - The new `--bias-rise` moves only the rise path forward: 0.8 works, 1.0 overshoots (slide 7.4, pitch −4.6).
5. **Clock ramp 16 s (`--slow-ramp`)** trims the start-up pitch spike (+4.2 → +3.6° on comboC).

### Tried and rejected (0.75 mN·m)

- **Constant toe-press torque on the support ankle** (`--toe-press`, the servo's constant-current mode).
  - The direction is right (the ankle plantarflexes), but a fixed torque has no position limit. The foot keeps
    rotating onto its toe tip and the robot falls backward:
    - base 0.10 / 0.15 N·m: fell 1.9 / 1.2 s;
    - comboC 0.10 / 0.15 N·m: fell 2.6 / 1.2 s;
    - comboC 0.03 N·m: fell 3.2 s;
    - comboC 15° toe + 0.03 N·m: fell 3.0 s.
  - The one walking run (comboC 0.05, c_tp05) is not repeatable. With 0.03 N·m it falls.
  - A guard (`--press-lim`: back to angle mode once the ankle is that far past its target) stops the runaway but also
    the benefit: slip 11 mm at a 1–2° guard, and the 15° toe + 0.05 / 1° guard fell at 11 s.
- **CoM biased toward the support foot in the slide** (`--bias 0.8 / 1.0`): slip 9–12 mm.
- **Flat ankle following the measured hip–knee** (`--flat-meas 0.5 / 1`, hard rule 12): slip 11 / 17 mm, worse.
- **Stronger shank loop** (`--k-shank 3`): falls (6 s). 1.5 raises pitch.
- **Slower rise** (0.9 s) or **slower lower** (0.7 s, flat dwell 0.2 s): the slide and lower margins get worse.
- **Plan slack 0**: no measurable change.
- **Deeper toe-ankle offset** (`--sag-ff-deg -1.2`): margin 6.2, pitch ±5.0.
- **High-friction tyres** (μ 0.8 / floor 1.0) with play 0: walks, but no better than stock tyres.

### Flags that had no effect (general rule 3)

- `--pitch-kd` is applied only outside the shankloop branch: c4_t15pk is identical to c_t15.
- `--ramp-s` acts only on the fsm gait, not on SlowGait: d5_t15r3 and c5_t15r3 are identical to their no-ramp runs.
  `--slow-ramp` was added for the plan gait.

### Code changes (all in train/v18, uncommitted)

- **`lib/servo_model.py`:** optional `ff_mask` / `ff_tau` on the actuator.
  - Masked joints take a commanded torque instead of the PD, clipped by the same torque–speed curve. This is the
    constant-current mode.
- **`lib/controller.py`:** new options `flat_meas`, `hip_psi_k` / `hip_psi_lim_deg`.
- **`lib/slow_gait.py`:** `ramp` (cycle-clock ease-in, the GaitFSM formula; use 2 × half cycle to keep the half grid).
- **`tools/run_gait.py`:** `--ankle-play`, `--ankle-band`, `--toe-press`, `--press-lim`, `--press-ramp`, `--flat-meas`,
  `--hip-psi-k`, `--hip-psi-lim`, `--slow-ramp`. All are recorded in the run conditions.
- **`tools/robustness.py`:** `--slow-ramp`, `--hip-psi-k`, `--hip-psi-lim`.
  - Per-env `backward_mm` / `alive` / `latency_ms` in `result.json`.
  - The foot variant is recorded in the conditions.
- **`tools/plan_slow.py`:** `--bias-rise` (rise-only path bias).
- **Foot `outboard` (mm), whole sole shifted outward:**
  - `lib/foot_variant.py` (`prims`);
  - `lib/static_model.py` (contacts);
  - `lib/contact.py` (`FootContacts`; side taken from the sign of the foot's x);
  - `tools/make_foot_usd.py` (cubes and wheel spheres shifted).
  - Checked on the USD: comboE inner wheels stay at ±8, outer move ±48 → ±54 mm.
  - `lib/margin_vec.py` (RL only) does not apply it.
- **New variants:** comboD–comboI, comboH4 / H5 / H6 (`runs/footsweep/variants/`).

### Caveats

- **The full-acceptance pass is one run at one latency.** Over 5–10 ms the gait always walks, but single-sample margin
  dips (7.7–9.3 mm) and ≤ 0.4° pitch overshoots fail 5 of 6 runs.
- The failing minima are 10–20 ms rocking events at the 0.5 mm geometric contact tolerance. A stiffer or wider support
  in roll is what would remove them; there is no hip roll.
- **No torque press is needed.** Nothing here relies on the constant-current mode.
- comboH4 is a foot change, so it would be a new cad version: sole offset 4 mm outboard of the ankle and Ø20 wheels
  (+23 g, estimate). The visual meshes in the MP4 are still r1's.
- The bearing-drag tolerance is unchanged: ≥ 1.1 mN·m (drag ×1.5 in the robustness run) makes the gait stall.

## Toe-gait optimisation across servo latency (2026-12-29/30)

Request (user): keep optimising until the best foot shape and gait are found. The section above passed the full
acceptance table only at latency 7 ms. Goal used here: **full acceptance at every fixed servo latency 0–15 ms**, then
robustness.

Conditions (all runs unless stated):
- bearing drag 0.75 mN·m per axle, 4 one-way clutches;
- 1 env, 60 s, no harness, no viewer, PhysX dt 1 ms, control 100 Hz;
- the controller and servo settings of the section above (shankloop, k_enc 6 / limit 5°, toe-ankle encoder
  integrator, k_shank 1 / limit 2°, `servo_measured` play and dead band, Coulomb crr 0.02).

About 190 runs, batches o1–o18 (`runs/toegait/acc.md`, `progress.log`, `logs/`). Run folders are
`runs/gait/wheel_*_tg_o<N>_*`.

### Result

**Full acceptance at all 10 tested latencies (0, 3, 5, 6, 7, 8, 9, 10, 12, 15 ms) with both a 24 s and a 32 s clock
ramp: 20 / 20 runs** (batch o18). The chosen configuration uses the 24 s ramp:

| Latency (ms) | 0 | 3 | 5 | 6 | 7 | 8 | 9 | 10 | 12 | 15 |
|---|---|---|---|---|---|---|---|---|---|---|
| Static margin min (mm) | 11.3 | 11.2 | 11.5 | 11.6 | 11.7 | 11.3 | 11.8 | 11.2 | 10.9 | 11.4 |
| Pelvis pitch max (°) | +2.97 | +2.84 | +2.52 | +2.55 | +2.55 | +2.78 | +2.56 | +2.77 | +2.87 | +2.90 |
| Support slip fwd (mm) | 3.84 | 3.56 | 4.68 | 3.12 | 4.11 | 2.97 | 5.40 | 3.22 | 3.85 | 5.12 |
| Slide (mm) | 66.6 | 66.3 | 66.0 | 66.6 | 66.6 | 67.0 | 66.3 | 66.8 | 66.9 | 66.7 |

The lateral minimum is 12.5 mm in every run. With the 32 s ramp the margin minimum is 11.0–11.8 mm, the pitch maximum
+2.42…+2.98° and the slip 2.6–6.3 mm.

Run with the camera, latency 10 ms (`runs/gait/wheel_20261230-004400_toegait_final_mp4`), full acceptance ✔:

| Metric | Measured | Criterion |
|---|---|---|
| Standing | 60 s, no fall | 60 s |
| Slide (9 steady slides) | 66.8 mm (64.9–68.2) | > 58.5 mm |
| Symmetry | 2.4 % | < 10 % |
| Support slip forward / backward | 3.22 / 0.71 mm | < 6.5 mm |
| Static margin whole run (min) | fore-aft 11.2, lateral 12.5 mm | ≥ 10 mm |
| Static margin by stage (min) | rise 12.9, slide 11.2, lower 20.6, flat 20.7 mm | ≥ 10 mm |
| Sole plate | never within 0.5 mm (lowest 5.70 mm) | 0 % |
| Sliding sole parallel | p99 0.00°, both axles down 100 % | p99 < 1.5°, > 95 % |
| Body lean / pelvis pitch | +0.7° / −2.35 … +2.77° | ≤ 4° / ±3° |
| Zone switching | 1.2 % wrong | < 5 % |
| Tracking error | max 3.10° | < 5° |
| Torque | p99 ≤ 0.134 N·m, sat 0 % | p99 ≤ 0.62 |
| Joint speed | p99 52°/s | < 307°/s |
| Backward distance | 490 mm in 60 s | — |

The recording run matches the headless runs (rule 1).

MP4: `runs/gait/wheel_20261230-004400_toegait_final_mp4/walk_wheel.mp4`. It is 60 s at latency 10 ms, side camera
1920×1080, 50 fps, H.264. The visual meshes are r1's; only the collision primitives follow the foot variant.

**Robustness** (`tools/robustness.py`, 64 envs, 60 s), randomized:
- friction ±30 %, mass ±15 %, electronics ±50 % / ±1 cm;
- Kp ×0.4–1.2, dead band ×0.5–1.5, ankle play 1.5–2.5°, derating ×0.8–1.0;
- rolling resistance and bearing drag ±50 %.

| Latency range | Run | Standing | Backward mean / median / p5 / min / max (mm) | Envs ≥ 400 mm |
|---|---|---|---|---|
| 9–20 ms (as the section above) | `runs/robustness/wheel_random_64env_20261230-004349` | 64/64 | 448 / 470 / 351 / 180 / 540 | 50 |
| 0–15 ms (train/CLAUDE.md) | `runs/robustness/wheel_random_64env_20261230-005325` | 64/64 | 440 / 462 / 327 / 148 / 502 | 51 |

Previous best (comboH4, 9–20 ms): 64/64, 472 / 513 / 252 / −3 mm. The new gait walks less far in 60 s because its
clock ramp is 24 s instead of 16 s, but the low end is much better: p5 351 mm vs 252, min 180 mm vs −3.

### The configuration

1. **Foot `H4a20r22f15`** (`runs/footsweep/variants/H4a20r22f15.yaml`), comboH4 with three changes:
   - front axle +18 → **+20 mm**;
   - rear axle −20 → **−22 mm**: the heel is 22 mm, so the rear tyres (Ø20) stand 10 mm behind it;
   - toe-pad face 18° → **15°**, close to the 14° toe angle, so the pad lies nearly flat in the toe stance.
   - Kept from comboH4: whole sole 4 mm outboard, toe 46, pad 12, Ø20 wheels, width 44, switch-over 10°.
2. **Plan `footsweep/H4a20r22f15_toe14_br08_lsw1`:**
   ```
   plan_slow.py --name footsweep/H4a20r22f15_toe14_br08_lsw1 --toe 14 --lean 0 --robust --bias-rise 0.8 \
     --soft-switch 10 1 --soft-stages lower
   ```
   Planned bottleneck 11.5 mm (comboH4: 10.3).
3. **Controller:**
   - `--hip-psi-k 0.25`;
   - `--slow-ramp 24`;
   - `--toe-boost 3 16 1`: start-up support-toe boost, see below.

Command:
```
MOONWALK_STRUCTURE=r1 MOONWALK_FOOT=$PWD/runs/footsweep/variants/H4a20r22f15.yaml isaaclab.sh -p tools/run_gait.py \
  --gait footsweep/H4a20r22f15_toe14_br08_lsw1 --ankle-mode shankloop --k-shank 1 --shank-limit 2 --ankle-enc \
  --k-enc 6 --enc-limit 5 --wheel-crr 0.02 --wheel-drag 0.75 0.75 --hip-psi-k 0.25 --slow-ramp 24 \
  --toe-boost 3 16 1 --latency-ms 10 --seconds 60
```

### How it was found: failure mechanisms and fixes

1. **Wheel impact when the toe comes down (−13 mm margin samples).**
   - In the lower stage the support foot's front wheels hit the floor at the 10° switch-over, near the peak min-jerk
     ankle speed (~50°/s).
   - The whole robot rolls ~0.7°, and the outer wheels rise 0.51–0.56 mm, just past the 0.5 mm contact tolerance.
   - **Fix: soft switch-over on the lower stage only** (`--soft-switch 10 1 --soft-stages lower`). The toe trajectory
     becomes two min-jerk segments that meet at rest 1° before the switch-over, so the wheels touch down slowly.
   - The same on the rise stage made the steady slide pitch worse (+3.6 … +4.0°), so it was rejected there.
2. **Static margin in the steady slide and rise.**
   - The planned bottleneck rose from 10.3 (comboH4) to 11.5 mm with the axles 2 mm further apart (+20 / −22).
   - Running with the 15° pad face cut the start-up dips at most latencies. With the 14° face the slip rose (3–4.8 mm)
     and l0, l3 and l6 failed.
3. **The first left-support slide (start-up dip to 4.7–5.3 mm).**
   - With every other fix in place, the only failure left at most latencies (o10, o14) was one dip at the start of the
     first slide on the left support foot (cycle time ≈ 4.7 s, during the clock ramp).
   - The left support ankle lags there (error 2.3° vs 1.8–2.0° later), so the foot sits only ~1° past the switch-over:
     its front wheels at 0.28 mm, its pad rear at 0.8 mm. A +2.4° nose-up pitch then lifts the slider's front wheels to
     0.53 mm, and the polygon shrinks.
   - Which latencies failed depended chaotically on the ramp: 24 s failed 0 and 6 ms, 28 s failed 0, 7, 8, 10 and 12,
     32 s failed 3 and 10.
   - **Fix: start-up toe boost** (`--toe-boost DEG FADE [H0]`). Extra plantarflexion on the support foot during the
     start-up halves.
     - First form (`3 16`, fading with cycle time from 0): the dip went away at every latency, but the first rise
       (half 0, right support, where the boost is largest) gave +3.03…+3.23° pitch in 7 of 20 runs.
     - Per-half form (`3 16 1`): half 0 unboosted, half 1 (first left support) +3°, then −0.75° per half to 0 at half 5.
       Constant within a half, and the toe is 0 at each half's start and end, so the target is continuous (largest step
       0.058° per ms). This passes everywhere (o18).
4. **Clock ramp.** The 16 s ramp of the section above left start-up pitch spikes. 24 s and 32 s both pass with the
   boost; 20 s and 28 s were not retested with it.

### Tried and rejected

| Lever | Result |
|---|---|
| Front axle 22 (H4a22, H4a22p13, H4a22r22p13) | −13 mm events and pitch up to +4.2° |
| Pad 14 mm (H4p14, H4a20p14) | same −13 mm events |
| Toe 48 mm (H4t48, H4t48p14) | planned bottleneck 9.7–10.0 mm |
| Soft switch-over on the rise as well | steady slide pitch +3.6 … +4.0° |
| Hip pitch gain 0.15 / 0.30 | 0.15: pitch fails; 0.30: margin fails at 5 / 8 ms |
| Pelvis-pitch rate term `--hip-psi-kd` 0.03 / 0.06 / −0.03 | no help; 0.06 worse |
| Flat-stage-only clock ramp `--flat-ramp` (0.5/4/2, 0.6/3/2, 0.75/2/2) | margins down to −3.7 mm / CoM off the polygon |
| Pad face 14° (H4a20r22f14) | slip 3–4.8 mm, fails at 0, 3 and 6 ms |
| Rise bias 0.7 / 0.9 | 0.7: 3 ms static 4.8 mm; 0.9: worse |
| Clock ramp 40 s | mixed |
| Toe 15° for the whole gait (o15) | start-up dip remains (4.7–5.0 mm at 6, 0 and 10 ms), slip 3.8–5.0 mm |

### Code changes (all in train/v18, uncommitted)

- **`lib/slow_gait.py`:**
  - `soft_u()`: soft switch-over for the toe stage parameter, per stage.
  - `toe_boost` (both forms).
  - `flat_ramp` (rejected, kept for reference).
- **`tools/plan_slow.py`:** `--soft-switch SW DELTA`, `--soft-stages`, written into the plan JSON. The planned margins
  do not change.
- **`lib/controller.py`:** `hip_psi_kd` (rejected; 0 by default).
- **`tools/run_gait.py`, `tools/robustness.py`:** `--hip-psi-kd`, `--flat-ramp`, `--toe-boost`. All are recorded in the
  conditions string.
- **New foot variants and their USD** (`runs/footsweep/variants/`, `runs/footsweep/usd/`): H4p14, H4t48, H4t48p14,
  H4a20, H4a20p14, H4a22, H4a22p13, H4a20r22, H4a22r22p13, H4a20r22f14, H4a20r22f15.
- **A mistake during the work:** the first `--toe-boost` edit registered the argument on an undefined parser name. Six
  o15 runs that started after the edit crashed; they were rerun as o15b and no result above depends on the broken
  state.

### Caveats

- **This is a foot change, so it needs a new cad version:**
  - front axle +20 / rear axle −22 mm, with the rear tyres 10 mm behind the heel;
  - toe-pad face 15°;
  - sole and wheels 4 mm outboard;
  - Ø20 wheels (+23 g, estimate).
  - Then rerun phase 1 for the new foot length and check that the rear tyre clears the shank at full plantarflexion.
  - The visual meshes are still r1's.
- The margins are 0.9–1.8 mm above the 10 mm criterion and the pitch up to 0.03° below its 3° limit. The gait passes
  everywhere but not by much.
- Latency is fixed per run in the sweep. Randomized latency is covered by the two robustness runs.
- The bearing-drag tolerance was not re-measured beyond the ±50 % of the robustness runs.
