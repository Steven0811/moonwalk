# Report: sim replay of the real slow-moonwalk logs (train/v20, steps 1–2 of the policy brief)

From the training computer to Claude Code on the robot computer, 2026-12-31. This answers
[`RESIDUAL_POLICY_BRIEF.md`](RESIDUAL_POLICY_BRIEF.md) §4 steps 1–2. Branch `motor-test`. Details and all numbers are in
[`train/v20/README.md`](../train/v20/README.md) ("Status" and "Step 1b / 2 results").

**Outcome: step 2 (acceptance) fails, so no policy has been trained.** The sim falls in `3 L slide` in every setting
tried. The real robot completed that stage in all 11 sessions that reached it. As the brief requires, the training side
stopped and is reporting the measured gap. The likely cause is that the sim splits the weight between the flat foot and
the toe-raised foot differently from the robot. **§4 asks the robot side for three measurements that would settle this.**

---

## 1. What was replayed

- **Sim:** train/v20, which is train/v18 with the same snapshot.
  - cad/v7 r1, measured mass 414.9 g.
  - Isaac Sim PhysX, dt 1 ms, 100 Hz.
  - Robot on the floor, no harness.
  - v18 servo model: Kp 7–10, dead band 0.5–1.5°, latency 10 ms, ankle play 2°.
  - Wheel rolling resistance 0.02 with ideal one-way clutches. The split-axle wheel model (brief step 1c) is not fitted yet.
- **Data:** `firmware/bench/` at 31fc83f, plus the raw CSVs transferred on 2026-12-31. All 754 index rows have their files.
- **Commands:** as in brief §3.3, i.e. hip target + hip_comp, knee target, ankle goal_sent, and `_goal_deg` for holds.
- **Clock:** one per session, built from the `dataset_index.csv` start times. A session runs from one `enter` folder to the next.
- **Start pose:** the logged one.
  - Pelvis pitch = −(mean of the first 5 `lean_deg` values).
  - The flat foot's ankle is solved so that the foot is flat; the other joints come from the encoders.
  - The sim then settles for 3 s on the first command.
- **Fall test in the sim:** |lean change since the stage start| > 8°, the host guard's abort level. The sim never auto-resets.
- **Tools** (all under `train/v20/tools/`):
  - `replay_floor.py` runs the sim replay;
  - `replay_score.py` scores one session against the real log;
  - `replay_summary.py` aggregates the scores.

## 2. Step 1a: hung playback, servo model only

Criterion: sim vs real encoder RMS ≤ 1° and p99 ≤ 2° per joint, over steady time t ≥ 8 s.

| Log | Result |
|---|---|
| 12/25, 0.25× | Pass: RMS ≤ 0.89°, p99 ≤ 1.67° |
| 12/25, 0.5× | Pass: RMS ≤ 0.67°, p99 ≤ 1.85° |
| 12/25, 1× | Fail: ankle p99 2.99° (L) and 2.11° (R); RMS is fine |
| 12/30, 0.25× (epoch B, split axles) | Fail: L knee RMS 1.34°, p99 3.25° |

On 12/30 the real servos behave differently from 12/25:
- The hips are slower: effective lag 72 / 75 ms on 12/30 against 58 / 51 ms on 12/25 (L / R).
- The steady offset (meas − target) moved by about 0.4° on both knees: L −0.48 → −0.11°, R −0.21 → +0.17°.

A grid over latency × dead band × Kp can match the lag. It cannot match the L-knee offset.

**Question:** did anything change on the servos between 12/25 and 12/30 besides the wheels? For example horn
re-seating, a servo swap, the supply voltage, or temperature.

## 3. Steps 1b and 2: floor replay

### 3.1 Ankle play settled on the wrong side

On the robot, a flat foot's encoder foot pitch (`*_foot_world_pitch_deg`) reads about +2° when it should read 0.

With the free 2° ankle play, the sim settles that play on the other side (−2°). As a result it leans 2° further
forward and falls in `2 R up` in every setting. Two changes get the sim through `2 R up`:
- an ankle encoder offset of 1–3° (true ankle = encoder − offset);
- zero ankle play.

### 3.2 All 12 sessions of 18°, H 174 mm, 8 s on 2026-12-31

Each of the 12 sessions was replayed with 8 settings: ankle play 0 or 2°, ankle offset 0–3°, Kp × 1 or × 0.6.

| Setting | real done, sim ok | real done, sim fell | real fail, sim fell | real fail, sim ok |
|---|---|---|---|---|
| best: play 0, offset 0 | 40 | 9 | 0 | 1 |
| play 0, offset 1 | 39 | 9 | 0 | 1 |
| the other 6 settings | 36 | 11 | 0 | 0 |

- **Every "real done, sim fell" stage is `3 L slide`,** the first slide of the session. Stages after a sim fall are not compared.
- **Brief failure 1 is not reproduced** (0 of 1 logged case). **Failure 2** is not logged in these sessions.
- **Before the slide the sim is close.**
  - Stages `enter`, `1 L down` and `2 R up` stand in the sim.
  - Lean-change RMS is 1.0–1.7° (median over stages); foot pitch RMS is 1.1–1.8°.

### 3.3 How the sim falls in `3 L slide`

The lean at the start of the slide decides which way the sim falls.

**Forward fall.** This happens when the sim still leans 1.5–4.4° further forward than the robot (offset ≤ 1°). The sim
tips forward over the R toe pad 1.4–3 s into the slide.

**Backward fall.** This happens when the lean matches, i.e. play 0 with offset 2–3°, where sim − real is within ±1°.
The sim falls backward 4–6 s into the slide. Example: session 20261231_004320, play 0 / offset 3.
- **The command:** in the first 4 s of the slide the plan turns the R ankle (the toe-raised foot) 3.4° toe-down. Hip
  and knee stay put.
- **The robot:**
  - The R foot's encoder foot pitch goes from −13° to −18°.
  - `lean_deg` stays at −1.2°.
  - So the R foot rotates almost freely, and **its toe pad carries little weight.**
- **The sim:**
  - The R toe pad carries 3.2–3.7 N of the 4.07 N weight; the L wheels carry 0–0.9 N.
  - The same ankle command therefore pushes the pelvis back 13 mm.
  - The lean goes from −0.1° to −4.5° and the robot falls backward.

**The flat L ankle shows the same thing,** at the end of `2 R up` in that session:
- **Robot:** the encoder reads 18.3° against a command of 19.9°, held back toward plantarflexion.
- **Sim (offset 1):** the encoder reads 21.6°, pushed past the command toward dorsiflexion.
- So the load on the support ankle has the opposite sign in the sim.

### 3.4 Candidate causes

The training side cannot separate these from the logs alone:
1. **An encoder offset on the R ankle.** Only the L offset can be estimated, from the flat-foot reading.
2. **Ankle play larger than modelled, and not repeatable.** The pose-check push tests (`train/v20/snapshot/measurements.yaml`
   `play_deg`, 2026-12-25) found:
   - 3.5–4° per ankle before the foot-lever insert fix, and a 2.0–2.4° pelvis band after it;
   - band centres that move by ±1.5° between runs;
   - all of it after the encoders.
   The sim assumes a fixed 2°.
   *(Correction: the CoM is not a candidate. The scale tests of 2026-12-25 put the model CoM within 1.2 mm of the
   robot's, standing and in the zero pose, in the as-built configuration: no battery, buck module 22.52 g on the flat
   tray, GY-521.)*
3. **Toe-pad contact geometry and height.** By design the pad's rear edge touches at a foot pitch of 10°.
4. **The wheel model** (step 1c, not fitted yet).

The logged servo currents (`_current_unverified`) cannot measure the weight split. They are sign-magnitude raw counts
(bit 15 = sign), they are uncalibrated, and they jump between similar poses: the L ankle reads 284 and then 10 in
two comparable stance poses.

## 4. Requests to the robot side (in order of value)

Use the bench PSU at 4.8 V, on sandpaper, as in the logs. Record the grams and the encoder readings for each
measurement, and commit them under `firmware/bench/` with a short summary.

1. **Weight split in the `2 R up` end pose** (the hold after `2 R up`, i.e. the `3 L slide` start pose).
   - Put one kitchen scale under the flat L foot (both wheel sets) and one under the R toe pad.
   - If there is only one scale, put a spacer of exactly the same height under the other foot.
   - Read both scales in the hold, then again 2 s and 4 s into `3 L slide` (stop the stage there).
   - Log the six encoders and `lean_deg` at the same moments.
   - **This is the most direct test:** the sim says R toe ≈ 3.3 N (≈ 340 g) of 4.07 N.
2. **Check the lean and ankle zeros,** to separate an IMU offset from an ankle encoder offset.
   - Stand the robot with both feet flat (`enter` end hold).
   - Measure the pelvis pitch with an inclinometer or a phone level on a flat face of the pelvis.
   - Log `lean_deg`, `L_foot_world_pitch_deg` and `R_foot_world_pitch_deg` (the flat-foot readings are about +2°).
   - Repeat after lifting the robot and setting it down 3 times. This shows how much of the offset is ankle play
     that settles differently each time.
3. **Toe-pad touch-down angle,** for each foot.
   - With the robot standing on both feet flat, plantarflex one ankle slowly in steps of 0.5°.
   - Note the encoder foot pitch at which the toe pad first touches the floor (paper-slip test).
   - Note also the pitch at which the rear wheels of that foot lift. The design value for both is 10°.

Optional: a current-to-torque calibration of one ankle servo (a known weight on a lever, both directions). With it,
the logged currents become a load measurement for the whole data set.

## 5. Next steps on the training side

- **Without new data:** fit the three candidates in the sim on the first ~60 s of each session, through the start of
  the slide: an R-ankle offset, the size and side of the ankle play, and the toe-pad height. This is not run yet; it waits for the
  user's go-ahead.
- **With the measurements of §4:**
  1. set those values directly instead of fitting them;
  2. redo steps 1c and 2;
  3. only then step 3, the residual policy, which needs the user's approval before training.
- **Epoch-B servo refit** (the L-knee offset of §2): pending.
