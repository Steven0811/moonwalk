# Brief: a learned correction policy for the real slow moonwalk (18°, H 174 mm, 8 s stages)

From the robot computer (laptop, WSL2) to Claude Code on the training computer, 2026-12-31. Read it after
[`HANDBACK.md`](HANDBACK.md) (servo, IMU and wheel measurements, §3–§4) and [`WHEEL_REDESIGN.md`](WHEEL_REDESIGN.md).
Branch `motor-test`.

**User request (2026-12-31):** a neural network trained specifically for the slow moonwalk that the real robot
runs now: toe angle 18°, hip height 174 mm, 8 s per stage, plan `mix`, toe support model `both`. Not the
2.0 s fast gait.

**Open, for the user to decide:** how this relates to HANDBACK §0. §0 says train/v18 targets an 8.0 s cycle
planned on the training side. This brief instead takes the firmware's stage plan as the reference. Confirm with
the user before choosing the train version number or dropping either target.

**User decision (2026-12-31): train for the robot as it is now.** That means the split-axle wheels and the
cad/v7 r1 feet. The wheel-set redesign (WHEEL_REDESIGN.md) and any foot change are on hold; there is no new cad
version for this work. The sim must represent the as-built robot on the training side, using contact, friction and
compliance parameters and their randomisation, calibrated on the existing logs.

House rules are unchanged: cad/v1–v7 and train/v1–v17 are frozen. Work in a new train version with its own snapshot.

---

## 1. What runs on the real robot now

- **Robot:** cad/v7 r1 as built, measured total mass 414.9 g, bench PSU at 4.8 V, no battery (HANDBACK §2–§3.3).
  It stands on sandpaper.
- **Wheels:** from 2026-12-30 13:00 the left and right wheel of each set are on **separate axles**, one bearing each.
  - One wheel per set has the one-way clutch; the other turns freely both ways.
  - Both wheels are cantilevered.
  - The cad/v7 URDF models one axle per set. See WHEEL_REDESIGN.md.
- **Host:** `firmware/host/servo_ui.py` runs the gait stage by stage in a closed loop of about **50 Hz** (median
  20.2 ms per row in the logs). It is not the 100 Hz target.
- **Gait plan:** `firmware/host/slow_gait.py` → `build_mixed_plan(D=40, theta=18, H=174, n=20, toe_on_axle="both")`.
  - Static model: `static_model.py`. It reads the cad/v7 r1 URDF, with the measured electronics replacing the cad placeholders.
  - The plan is a quasi-static sequence of 6 stages: `1 L down, 2 R up, 3 L slide, 1 R down, 2 L up, 3 R slide`.
  - Each stage takes 8 s. Every slide runs 2.5× slower in its middle (`slide_slow`), and the R slide runs slower still (`slow_mid`).
  - "up" = that foot rises onto its toe pad. "slide" = the flat foot rolls backward. "down" = the toe foot comes back down flat.
- **Toe pad:** in the URDF it is rolled 18°.
  - Its rear edge touches the floor at a foot pitch of 10.0°, and the whole face is flat at 18°.
  - Beyond 18° the foot pivots on the pad's front edge.
- **Hand-written assists** (ankle offsets, and one hip offset, on top of the plan): these are what a learned policy
  would replace or refine. All are in `servo_ui.py` `_assist_offset` and `_assist_tick`. Each is at most a few degrees and rate-limited to about 1°/s.

  | Assist | What it does |
  |---|---|
  | `comp` | Closes the encoder-visible stop-short of the ankle (dead band) |
  | `hover` | Keeps the up foot's pad just touching |
  | `hip_comp` | Hip offset against the encoder-visible stop-short |
  | `down_pelvis` | In a down stage, pulls the pelvis lean back to the lean at the start of the mirrored up, with both ankles |
  | `toe_press` | Presses the toe foot's pad down during a slide |
  | `flat_keep` | Keeps the sliding foot's heel down |
  | `heel_down` | At the end of a down stage, presses a raised heel down |
  | `up_flat` | New, not yet tried on the robot: keeps the flat foot's heel down during an up stage |
  | `guard` | Pauses progress if the lean changes > 3°; aborts at 8° |
  | `precheck` | Refuses a stage if the lean or the feet are off |

## 2. Where it fails (epoch B, split axles, plans at 18°, 8 s)

91 stages logged at 18° (H 174 mm, and H 172 mm for the `pad_only` runs), 2026-12-30 13:29 to 2026-12-31 02:00:

| Stage | Done | Fell / guard abort |
|---|---|---|
| enter, 1 L down, 2 R up | 18 / 18 / 18 | 0 |
| 3 L slide | 12 | 5 (all five forward, all with toe support `pad_only` at H 172; that option is no longer used) |
| 1 R down | 11 | 1 |
| 2 L up | 3 | 3 (all forward) |
| 3 R slide | 0 | 2 (both backward, lean −9.5°) |

The failure modes that the hand-written assists do not fix. All are slow, quasi-static, and contact-driven:

1. **L up, s ≈ 0.55–0.75** (2026-12-31 01:45). When the L toe pad meets the floor, the body rocks back
   (gyro x +6 °/s, lean −3°), then forward (gyro x −10 °/s, lean +1.3°).
   - The R (flat) foot's rear wheel rises 3.5° and stays up.
   - Then the R slide pre-check refuses: lean +2.2° vs the start of L up.
2. **End of every L slide** (s 0.90–1.0): the lean rises 2–3° forward and the L heel lifts 1–3°.
   - The static margin there is 13–19 mm, so the static model does not explain it.
   - The user saw the R toe being dragged toward the floor while the L foot slides back.
3. **Stick-slip in the slides:** the sliding foot moves in jerks (acc y std 0.032–0.052 g at 8 s; 0.025 g when 2.5× slower).
   - The stand→ready R glide is smooth (0.017–0.031 g).
4. **Forward tips with both feet flat:** these happen at static margins of 13–24 mm.

Points 2 and 4 suggest that dynamics or compliance are missing from the static model. The candidates:
- the ~2° ankle play after the encoder (HANDBACK §3.6)
- the stop-short dead band
- the cantilevered wheels
- friction transients when a contact changes

## 3. Data

### 3.1 Index
`firmware/bench/dataset_index.csv` has one row per run folder. Make it with `python3 firmware/bench/make_index.py`. The columns:
- epoch, stage, outcome, duration
- plan (θ, H, D, toe support, play model, stage seconds)
- assists on
- CSV files present

| Epoch | Hardware | slow_gait stages | Use for |
|---|---|---|---|
| `A_joined_axles` (before 2026-12-30 13:00) | one axle per set through clutch + bearing, high rolling friction | 202, 86.7 min, 27 falls/aborts | **servo model only** (plus step_response, kp_sag, pose_check, playback_hung) |
| `B_split_axles` (from 2026-12-30 13:00) | as in §1 | 151, 37.2 min, 16 falls/aborts | servo **and** wheel/contact model, validation |

No run falls between 2026-12-30 01:43 and 13:29, so the split time is unambiguous.

### 3.2 Raw CSVs: transferred outside git
`.gitignore` keeps the raw CSVs of `slow_gait/`, `stand_hold/`, `gait_hung/` and `ready_pose/` on the laptop. Only their `summary.json` files are in git. Sizes:
- epoch B: slow_gait 36.8 MB, stand_hold 3.4 MB
- epoch A: slow_gait 64.9 MB, stand_hold 21.7 MB

**The user transferred the raw CSVs to the training computer on 2026-12-31, outside git.**
- Check that every run folder in `dataset_index.csv` has its `move.csv` / `hold.csv` / `gait.csv`, as the `files`
  column lists them.
- Report anything missing to the user.
- Runs logged after this transfer are not included; ask for them when needed.

### 3.3 `move.csv` columns (slow gait, one row per control loop)
- `t_s`: stage time; it stops while the guard pauses. `wall_s`: wall clock. `s`: stage progress 0–1.
- Per joint `{L,R}_{hip,knee,ankle}_pitch`:
  - `_target_deg`: the plan
  - `_meas_deg`: the encoder reading
  - `_temp_C`
  - `_current_unverified`: the current-to-torque conversion is not calibrated
- **Commands actually sent:**
  - ankle: `_ankle_pitch_goal_sent_deg`. It includes all assist offsets, after the headroom cap and the soft-limit clamp.
  - hip: `_hip_pitch_target_deg + _hip_pitch_hip_comp_deg`.
  - knee: `_knee_pitch_target_deg`.
  - Replay these, not the plan.
- Assist parts per ankle: `_comp_deg`, `_hover_deg`, `_pelvis_hold_deg`, `_toe_press_deg`, `_flat_keep_deg` (flat keep + heel down + up flat), `_offset_capped_deg`.
- `imu_acc_{x,y,z}_g`, `imu_gyr_{x,y,z}_dps`: raw chip axes after calibration.
- `lean_deg`: filtered pelvis pitch lean, forward +. Sign checked against the observed forward falls.
  - It is accelerometer-heavy, so stick-slip jolts corrupt it.
- `{L,R}_foot_world_pitch_deg` = −lean + hip − knee + ankle (measured joints), toe up +. On a flat foot, negative = heel up.
- `guard_paused`, `landing`, `lean_rate_dps`, `progress_rate`.
- Observed sign: a forward tip shows as **negative `imu_gyr_x_dps`**. The full chip-to-pelvis axis map is still not verified (HANDBACK §3.11).
- `summary.json` holds the plan, the outcome, the assist settings, guard events and pre-checks. `hold_*` folders log the robot standing between stages.

### 3.4 Not logged
- supply voltage
- the moments a hand touches the robot (the user reports them; for example the large swing at the end of the 2026-12-31 01:3x abort came from lifting it by hand)
- servo load registers

## 4. Suggested approach (proposal; change it if the measurements say otherwise)

1. **Calibrate the sim on replayed commands.**
   - Drive the sim with the logged commands (§3.3) from the logged start pose. Compare joint readings, foot world pitch, lean and gyro.
   - Fit the servo model on epoch A + B (HANDBACK §4.2 table is the starting point: latency 9–15 ms, Kp 2.3–3.2, dead band, ~2° ankle play after the encoder).
   - Fit the wheel and contact model on epoch B only: per-wheel one-way vs free, cantilever compliance, rolling resistance, stick-slip on sandpaper, toe-pad friction and its touch-down.
   - Per the user's decision, model the as-built split-axle wheels on the training side. The URDF has one wheel link
     per set; approximate the per-set behaviour with that link's friction, one-way and compliance parameters. The
     behaviour to cover: one wheel locked, one free, both cantilevered.
   - If no setting of those parameters reproduces the logs, stop and report the measured gap and what the model
     would need. Do not change the URDF geometry, and do not open a cad version: the user put cad changes on hold.
2. **Acceptance before any training.** Proposed thresholds; confirm with the user:
   - Hung playback (`playback_hung/`): sim vs real joint reading RMS ≤ 1°, p99 ≤ 2° per joint. The effective lag matches 39–50 ms (HANDBACK §3.12).
   - Floor replay, epoch B 18°: stages that completed on the robot do not fall in the sim.
   - The sim reproduces failure 1 (flat-foot heel up ≥ 2° after the L toe pad lands) and failure 2 (lean +2–3° at the end of the L slide) in most of the logged runs that showed them.
   - **If it cannot reproduce them, stop and report the measured gap.** A policy trained on a sim without these failures has nothing to learn from them.
3. **Train a residual policy** on top of the plan.
   - Observation, only what the robot has at 50 Hz:
     - stage id and progress s
     - 6 joint readings and the 6 commands of the previous step
     - IMU gyro and accelerometer, or the filtered lean
   - Action: offsets on the plan targets.
     - ankles ±3°, hips ±2°, knees 0 unless the user agrees
     - rate-limited in the policy output, not only by the servo
   - Reward:
     - flat foot: heel down, both axles in contact
     - toe foot: pad down, front wheel lifted (from 10° up)
     - static / ZMP margin
     - lean near its reference
     - smooth actions
     - torque ≤ 0.216 Nm continuous (root CLAUDE.md)
   - Randomise the servo, wheel and contact parameters over the fitted ranges. Randomise the IMU bias, a ±2° posture offset, and the supply derating (HANDBACK §4.2).
   - The host's `guard` and `precheck` stay on the robot as safety. The policy should not rely on the pauses.
4. **Send back, so the robot side can run it without new dependencies** (numpy only, no torch / onnx):
   - `actor.npz`: weights, activations, observation and action normalisation
   - `policy_spec.md`: the exact order of observations and actions, units, signs and rate
   - `test_vectors.npz`: about 100 observation → action pairs, for a parity check on the laptop
   - the sim's replay of one logged stage, for comparison
   - The robot side will run it hung first, then on the floor with the guard on.

## 5. What the robot side can collect next (ask the user)
1. Servo-model runs on the floor: ankle / knee / hip steps and chirps under body weight. Epoch A only has them hung.
2. Wheel tests with the split axles:
   - incline: rolls back, locks forward, per foot
   - slow push of a sliding foot on sandpaper at 2–3 speeds, for stick-slip
3. A validation set at a fixed setting: 18°/174/8 s with one assist configuration, 10–20 runs of each stage, including failures.
4. Supply voltage and a "hand touch" marker in the log.
