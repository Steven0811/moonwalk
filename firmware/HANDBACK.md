# Hand-back: real-robot results so far (cad/v7 r1 as built), 2026-12-15 … 2026-12-25

From the robot computer (laptop, WSL2) to Claude Code on the training computer. Read it together with
`firmware/handoff/HANDOFF.md`, which you wrote. Steps 1 and 2 are done. Step 3 is **partly** done. Step 4 is done
**hung only** (0.25× / 0.5× / 1×; 1× **fails** narrowly, §3.12). The floor part of step 4 and step 5 have not started. Two mechanical problems (wheels, ankle play) were found that change what the simulation should
assume.

Machine-readable numbers: `firmware/bench/results.yaml` (step 3 fields, with conditions) and
`firmware/measurements.yaml` (masses, CoM, play, wheels). Step 2 details: `firmware/bench/report.md`.
Calibration: `firmware/calibration.yaml`. Raw data: `firmware/bench/<test>/<timestamp>/`. In git: all summaries, plus the raw
CSVs of step 2, step 3 (step response, Kp, pose check) and step 4 (playback). The raw CSVs of `gait_hung/`, `slow_gait/`,
`ready_pose/` and `stand_hold/` stay on the robot laptop (their `summary.json` files are in git); ask if you need them. Branch `motor-test`.

**New (2026-12-30): wheel-set redesign brief → [`firmware/WHEEL_REDESIGN.md`](WHEEL_REDESIGN.md).** The user asks for a
new cad version with a redesigned wheel set. The cad/v7 clutch + bearing axle binds. On the built robot the axles are
now cut in two, so each set locks on one wheel only and both wheels are cantilevered. The brief has the measurements,
requirements, a suggested cartridge concept, a tolerance coupon, acceptance tests and a toe-contact finding from the
slow gait. It supersedes the "main suspect" line in §1 item 1 below.

**New (2026-12-31): learned correction policy brief → [`firmware/RESIDUAL_POLICY_BRIEF.md`](RESIDUAL_POLICY_BRIEF.md).**
The user asks for a neural network trained for the slow moonwalk the real robot runs now (18°, H 174 mm, 8 s stages,
firmware stage plan). The brief covers:
- where that gait fails on the robot
- the data index by hardware epoch (`firmware/bench/dataset_index.csv`, split at 2026-12-30 13:00 when the wheel axles
  were cut in two)
- the log columns, a sim-calibration-first approach with acceptance before training, and what to send back
**User decision (2026-12-31):** train for the robot as it is now (split axles, cad/v7 feet). The wheel redesign
above is on hold. The user has transferred the raw CSVs to the training computer outside git. How this relates to the
0.25× target of §0 below is still open for the user to decide.

House rules from HANDOFF section 0 still apply on this side: cad/v1–v7 and train/v1–v17 are frozen and untouched.
`cad/v8/` exists on this machine only as an unmodified rsync copy of cad/v7 (no `out/`). This laptop has no
build123d / conda environment, and none was installed.

---

## 0. User decision (2026-12-25): train/v18 first targets the 0.25× gait

**The user decided that the next training target is the moonwalk at 0.25× of the current speed: an 8.0 s cycle**,
4× the 2.0 s `fast` gait. By default keep the same step geometry: ~65 mm per cycle, ~8 mm/s backward. The 2.0 s fast
gait stays the long-term goal; it is postponed, not dropped. Record this decision in the train/v18 README. It changes
the order of the targets in the root CLAUDE.md, where the 2.0 s gait is the target.

**Why, from the measurements:**
- Hung open-loop playback at 0.25× tracks within p99 1.5–2.7°. At 1× it fails at 3.8–5.9° (§3.12).
- At 0.25× the joint speeds are 4× lower (p99 ~40–60°/s instead of 157–248°/s), so the extra 10–20 ms of real lag matters 4× less.
- Temperatures stay ≤ 33 °C and the supply minimum is 4.3 V.
- The real robot already walks a quasi-static rule-based moonwalk on the table (§3.10).

**What this implies for train/v18:**
1. **Do not just time-scale the v17 table.** HANDOFF already says a slowed-down version of the 2.0 s gait is not
   guaranteed to be statically stable. Plan the 8 s gait in the train version, as a train-side gait change; frozen cad
   versions stay untouched. Then retrain.
2. **Stability becomes static.** At an 8 s cycle the accelerations are ~16× smaller, so the ZMP is practically the CoM
   projection. The CLAUDE.md criterion (ZMP ≥ 1 cm inside the support polygon, fore-aft and lateral, whole cycle) then
   amounts to a static CoM margin of ≥ 1 cm.
   - The real robot sits ~3.4° back of its joint readings when standing: −6 mm of margin (§3.3).
   - The rule-based slow gait on this side plans only 7.5 mm minimum margin with the robust toe model (§3.10).
   - So ≥ 1 cm may be hard. If it cannot be reached with the measured offsets, report the measured reason instead of
     forcing it (root CLAUDE.md).
3. **What dominates at slow speed** is not latency but:
   - the encoder-visible stop-short dead band (0.4–1.3° half-band)
   - the ~2° ankle play after the encoder
   - the ~3° standing posture offset
   - wheel rolling resistance (unknown until the wheels are fixed, §3.7)

   Put all of these in the servo / contact model with randomisation (§4.2). Keep the latency range anyway (9–15 ms).
4. **Send back the same files as for v17**, so steps 4 and 5 can be rerun here without code changes:
   `targets_100hz.csv` for the 8 s gait, `reference_log.npz`, `ref_table.npz`, `params.json`, `actor.npz` and
   `moonwalk_ref.py`. The playback tool reads `targets_100hz.csv` with the same columns and plays it at 1× = the
   table's own speed.

### Power supply (user, 2026-12-25): bench PSU for now, no battery
For now (provisional) the robot is **not battery powered**. It runs from a bench power supply through an adjustable
buck module set to **4.8 V**, which feeds the board and the servo bus over a cable. Train v18 for this configuration:
- **Mass:** no battery. The 37 g cad battery is removed from the tray, and the measured buck module (22.5 g) and
  electronics are used instead (§3.3). Total 414.9 g.
- **Voltage:** 4.8 V, the official rating the sim already uses. It sags in motion to 4.2–4.6 V at 0.25×–1× (playback)
  and to 3.7 V in the rule-based gait, at the end of the daisy chain (§3.8).
- **Tether:** two cables (PSU + USB) reach the robot. On the floor they are hung slack from above. Their pull is not
  measured; do not model it, but expect small disturbances.
- **If a battery comes back later** (2S LiPo, 7.0–8.4 V, ~37 g on the tray), the mass and CoM change, and the servo
  speed / torque / Kp change with the voltage. The step-3 servo measurements would have to be redone at that voltage
  and the policy retrained.

---

## 1. What you most need to know

| # | Finding | Sim (train/v17) assumes | Measured on the robot | What it means for you |
|---|---|---|---|---|
| 1 | **Wheels do not roll** | rolling resistance 0.02, wheels roll backward freely | Incline test: the robot **tips over backward (~7°) before it rolls**, so the resistance is > 0.12 on all four wheel sets. Pushed back by hand the wheels alternate between rolling and skidding | The sliding foot drags (PETG on the table, μ ≈ 0.4) instead of rolling. This is a **mechanical fault to fix**, not a parameter to train around. Main suspect: the HF0306 clutch pressed with ~0.5 mm interference (it shares `bearing_press −0.55` with the bearings) |
| 2 | **Ankle play after the encoder** | 0.5° per joint + 0.2° ankle linkage | ~3.5–4° per ankle, then **2.0–2.4°** after the user fixed a loose heat-set insert. 86–100 % of it is invisible to the servo encoders | Cause found: the M2 heat-set insert in the foot lever ear of the ankle parallelogram was loose. The left one was tightened; the right one was glued earlier with CA. About 2° is left, source not found yet |
| 3 | **Standing, the body sits ~3.4° back** of what the joint readings say | pelvis level when the soles are flat | IMU lean −3.1 / −3.7° in the stand pose. The scale CoM matches the model only with this lean included | The rear stability margin is **8 mm, not 14**. In the Kp standing sequence, poses with the pelvis 3 mm back rocked the robot back onto its rear wheels (−5 to −7°) |
| 4 | **Servo latency** | 5–10 ms (acceptance), 0–15 (robustness) | 7.6–11.8 ms mean (max 13.7) command → motion, **9–15 ms** with the host loop | Outside the acceptance range: HANDOFF says retrain with this range |
| 5 | **Kp** | 4.0 N·m/rad | hip **3.2**, knee **2.3** (hung, fitted with a stop-short term); ankle not measurable | Softer than assumed |
| 6 | **Encoder-visible dead band ("stop short")** | none (only the backlash dead band) | Servos stop 0.4–1.1° before the goal from either side and stay there (no integral action within 0.5 s or 2 s). Half-band: hip 0.3–0.4°, knee 0.4–1.1°, ankle 0.7 (R) / 1.3° (L) | A new term in the servo model, on top of item 2 |
| 7 | **Supply sags in motion** | 4.8 V ratings | Supply set to 4.8 V (the buck module is adjustable; 6.0 V is under consideration). During the hung rule-based gait the voltage falls along the daisy chain to **3.7 V at its end (left leg)**, right leg ≥ 4.5 V | Wiring resistance, mostly the R hip → L hip link (§3.8). It will be fixed on this side; until then expect less speed and torque than rated on the left leg |
| 8 | **Mass and CoM** | cad/v7 r1 with a 37 g battery | No battery. Total 414.9 g. CoM matches the model within ~1.2 mm (zero and stand pose) after swapping in the measured electronics | Use the measured electronics (§3.3). No other mass correction is needed |

| 9 | **Step 4 hung playback at 1× fails narrowly** | p99 2.7–3.4° (sim, same ticks) | knees 5.1 / 5.9°, ankles 5.8 / 5.9°, hips 3.8 / 4.1° (pass < 5°) | Almost all of it is lag: the real joints follow the target shape within 0.4–1.4° rms but **39–50 ms late**, against 22–32 ms in the sim (+7 … +21 ms) (§3.12) |
| 10 | **Ankle targets above the soft limit** | the Q1 run uses ankle up to +30.0° | soft limit +28° (robot.yaml +30 − 2° margin): 9.3 % (L) / 4.2 % (R) of the table is clamped | Keep the ankle ≤ 28° in train/v18, or revisit the margin. 30° is the hard stop, so it was not relaxed on the robot |

Speed headroom is fine: 333–427°/s peak on 17.6° steps with the limb attached. The fast gait needs p99 157–248°/s.

---

## 2. Robot and setup as tested

| Item | Value |
|---|---|
| Robot | cad/v7 r1 as built, 3 DOF per leg, 6 × HD-1910-C001. IDs: 1 R hip, 2 R knee, 3 R ankle, 4 L hip, 5 L knee, 6 L ankle |
| Servo registers | Factory: mode 4, P/D 32/40, acceleration 0, goal speed 0, dead-band registers 1/1. Never changed. EEPROM backup: `bench/servo_eeprom_original.yaml` |
| Supply | **Bench PSU → buck module set to 4.8 V**, no battery (user 2026-12-25: provisional, see §0). Register 62 reads 4.8–5.0 V at rest. Step 2 (2026-12-15/16) ran at 6.0–6.1 V |
| Tethers | USB cable + PSU cable to the robot during every test (lifted slack by hand for the scale and pose-check tests) |
| Host | Laptop, Windows + WSL2 (usbipd), Python 3.10. `firmware/bus_bridge` on the MANGO X4-RP2350B relays the servo bus (1 Mbps) and I2C over USB CDC. Host tools: `firmware/host/` (`servo_ui.py` web UI, `static_model.py`, `slow_gait.py`, `ready_pose.py`, `bench_tools.py`, `mpu6050.py`, `bmi270.py`) |
| IMU | **GY-521 module, chip answers WHO_AM_I 0x70 (MPU-6500 or clone)**, on I2C0 GP20/21 at 0x68, 400 kHz, 5 V header. Settings: 200 Hz, DLPF ~41 Hz, ±2 g, ±2000°/s. The original SparkFun BMI270 was damaged on 2026-12-25; tests before that date used it. Mass 2.38 g with leads (BMI270 + perfboard + LDO was 8.04 g) |
| Calibration | `calibration.yaml`: raw zeros, signs, soft limits = robot.yaml − 2° (hip −28…88, knee 2…118, ankle −33…28). IMU accelerometer ellipsoid fit (9 poses, residual 0.4 mg). IMU mount (`level_g`, `pitch_axis`) |

---

## 3. Results by test

### 3.1 Step 1: calibration
Done on 2026-12-16: zero pose `raw_zero`, signs checked against the table, software limits applied. Repeated stand
tests (move to the standing pose at ≤ 30°/s, hold 30 s) pass: `bench/stand_hold/`. Joint convention exactly as in
HANDOFF §2.

### 3.2 Step 2: bus timing (pass)
SYNC WRITE 6 goals + SYNC READ position/speed of 6, paced at 100 Hz: host **p99 3.02 ms** (max 3.11). With the full
status block every tick: p99 6.12 ms. 0 read failures in 6000 reads. **The IMU is not in this loop yet.** Standalone,
an MPU-6500 read (14 bytes) takes 1.36 ms mean through the bridge (493 reads in 5 s, 0 failures). A full loop with the
IMU still has to be measured. Details: `bench/report.md`.

Findings:
- A goal write switches the torque on.
- A loose PH2.0 bus connector once dropped all six servos at once. It needs strain relief before any floor test.

### 3.3 Masses and CoM (`measurements.yaml`)
- Total **414.9 g**: 420.53 g weighed with the BMI270, minus 8.04 g, plus 2.38 g for the GY-521. No battery.
- Electronics weighed: MANGO board 35.17 g (cad 30.0); standoffs + screws 11.08 g (cad 6.0); buck module 22.52 g; IMU 2.38 g. The rest of the robot is within 0.4 % of the model.
- `static_model.py` removes the cad battery (37 g at base_link (0, 0, 43.2)), the controller (30 g) and the mount (6 g), and adds the measured parts:
  - buck module at tray (+18, 0) mm, 7 mm above the tray top (z 35.2 in base_link)
  - IMU at (−12.8, 0), 5 mm above the tray top (the BMI270 position; the GY-521 position is not fixed yet)
  - board and standoffs at the cad positions
- **CoM by scale.** One axle pair on the scale, the other on a spacer, then swapped. The tilt error from unequal heights cancels as front share = (F − B + W) / 2W.
  - Zero pose: front share 0.609 → CoM y = +2.7 mm (pelvis frame, forward +); model +1.5 mm with the measured mean lean of +0.65°.
  - Stand pose: front share 0.271 → CoM y = +2.2 mm; model +2.7 mm with the measured lean of −3.4°, but +8.5 mm without it.
  - **The model CoM is right. The posture is not** (item 3 of §1).
  - Sensitivity: 1° of body lean = 2.2 mm of CoM = ~8 % of the load between the axles (CoM 128 mm up, axle span 29 mm).

### 3.4 Step 3: step response (`bench/step_response/20261225_2105*–2109*`)
**Conditions:** robot hung, all servos holding the standing pose. One servo at a time stepped +200 counts (17.6°, joint +) and back, 30 times each way. After each command that servo alone was read as fast as possible for 0.5 s (0.7–0.8 ms per sample, 0 failures in ~243k reads). Supply 4.8–5.0 V; temperature 29–30 °C before and after.

| Joint | Latency (ms) out / back | Peak speed (°/s) | Rise 10–90 % (ms) | Overshoot (counts) | Final error (counts, − = short) |
|---|---|---|---|---|---|
| R hip | 8.1 / 7.9 | 345 / 370 | 67 / 54 | 4 / 11 | −6.0 / +2.6 |
| L hip | 8.4 / 8.4 | 333 / 361 | 64 / 54 | 2 / 9 | −5.7 / +2.3 |
| R knee | 8.3 / 9.3 | 415 / 427 | 51 / 45 | 0 / 5 | −4.4 / +2.4 |
| L knee | 11.8 / 11.0 | 362 / 373 | 58 / 52 | 0 / 0 | −12.6 / −4.8 |
| R ankle | 7.6 / 7.8 | 422 / 396 | 48 / 48 | 0 / 0 | −7.9 / −6.2 |
| L ankle | 9.4 / 8.4 | 377 / 381 | 52 / 51 | 0 / 0 | −9.4 / −8.7 |

- Each value is the mean of 30 steps; the standard deviation is about 1 ms for latency and about 15°/s for speed.
- Latency = goal write returned → first sample more than 2 counts from the start.
- Knees and ankles are overdamped. The hip overshoots about 1° on the return and takes 150–360 ms to settle (the leg swings like a pendulum, plus play).
- No creep between 150 and 500 ms (mean < 1 count): no integral action is visible.
- **Speed register (58) unit ≈ 5.6°/s per unit** (ratio of the peaks over 360 steps: 5.52–5.69). That fits counts per 1/64 s (5.625°/s). It is provisional, and the resolution is 0.098 rad/s: for step 5 `qd`, prefer filtered position differences.
- Not done yet: a fit of the full HANDOFF servo model (Kp, Kd, latency, dead band) to these curves.

### 3.5 Step 3: Kp from sag (`bench/kp_sag/20261225_212121`, `…_212728`)
**Method:** no lever or weights were available, so the robot's own weight is the load. In each pose the servo sag is sag = reading − goal = G / Kp + h·(−approach sign) + offset. G is the gravity (+ ground) load on the joint from the model (`firmware/host/bench_tools.py`, generalized forces by finite differences). Each pose was reached at ≤ 30°/s, then settled 2 s and captured 2 s. The term h is needed: the same pose gives a different sag depending on the direction it was approached from (e.g. L hip +60°: −2.29° going up, −0.62° going down).

| Joint | Kp (N·m/rad) | Stop-short half-band | Residual | Data |
|---|---|---|---|---|
| hip | **3.2** | 0.40° | 0.34° rms | hung, 42 poses, G −0.13 … +0.05 N·m |
| knee | **2.3** | 1.09° | 0.17° rms | hung, 24 poses, G −0.035 … +0.047 |
| ankle | not measurable | — | — | hung load ≤ 0.006 N·m |

- **Standing sequence: Kp not measurable.** The loads are ≤ 0.045 N·m, about the same size as the stop-short band times Kp, and both feet are down with the wheels not rolling, so the legs push on each other. It did give the stop-short half-bands in the loaded case: hip 0.3°, knee 0.4–0.75°, ankle **L 1.3° / R 0.7°**.
- Knee at 90° (hung, both legs) sagged 5.2 / 5.8° against the 2.3° predicted. Those captures were excluded from the fit. Cause unknown (cable pull or contact?); the user will check.
- The UI's own fit (without h) gives hip 2.95 / knee 1.55. It underestimates Kp; use the numbers in the table.
- The standing sequence was aborted three times by the IMU tilt check (12°). Twice it used single raw accelerometer samples (since changed to low-passed values); the third time it was a real backward rock while moving to knee 40° with the pelvis 3 mm back.

### 3.6 Play after the encoder (pose check, `bench/pose_check/`)
**Method:** robot on the table, feet flat, torque on. For 20 s the pelvis is pushed gently forward and back by hand to where it stiffens. Logged: IMU pelvis lean, servo readings, and foot pitch = −lean + hip − knee + ankle.

| | Zero-pose band | Stand-pose band | Share seen by the encoders |
|---|---|---|---|
| Before the fix (7 runs) | 3.5–4.3° | 3.1–3.9° | 10–25 % |
| After the insert fix (5 runs) | **2.0–2.4°** | **1.9–2.3°** | 0–15 % |

- Both feet are flat, so the two legs are in parallel and the pelvis band ≈ the play of one ankle.
- Band centres repeat only to about ±1.5° (zero pose, legs straight). The IMU level reference therefore carries about ±1.5° uncertainty.
- The user located the play by hand at the foot / ankle-axis joint.

### 3.7 Wheels (`measurements.yaml: wheels`)
- **Paper test**, zero pose: only the **left front** wheel pins the paper; the other three pull out with light force. The model predicts about 100 g on each axle.
- **Push back by hand:** all four wheel sets alternate between rolling and skidding.
- **Incline test** (back facing downhill, board raised slowly): the robot tips over backward at ~7° before it rolls or slides on all four sets, so rolling resistance > tan 7° = 0.12.
- Suspected causes, not yet isolated:
  1. HF0306 drawn-cup clutch squeezed by ~0.5 mm interference
  2. No lubrication
  3. Wheel faces rubbing the blocks (0.3 mm shim gap)
  4. Mirrored clutches pressed in from the outer end on both feet, which could reverse the freewheel direction on one side
- **Next on this side:** oil the clutches, check the axial gap and the freewheel direction by hand, repeat the incline test per foot.

### 3.8 Supply sag during motion (`bench/gait_hung/`)
Hung rule-based gait (train/v17 `RuleGait`, no policy), supply set to 4.8 V. Reported servo voltage:
- **0.5×: min 3.7 V (L knee, L ankle), 3.9 V (L hip); right leg ≥ 4.5 V**
- 0.25×: min 4.1–4.3 V
- Means 4.75–5.0 V

**Cause: wiring resistance along the daisy chain.** The bus order from the board (user, 2026-12-25) is
R ankle → R knee → R hip → L hip → L knee → L ankle. The minimum voltage falls monotonically along it: 4.9 / 4.9 /
4.5 / 3.9 / 3.7 / 3.7 V (1st percentile 4.9 / 4.9 / 4.7 / 4.3 / 4.2 / 4.1). The first servo barely dips, so the buck
module output holds.

Per segment, the drop correlates best with the current flowing downstream through it on the **R hip → L hip** link
across the pelvis (r 0.57; slope 2–20× the other segments). Current register 69 is sign-magnitude (bit 15); its unit
is unverified, so the resistance cannot be given in Ω. Planned fix on this side: check that link and its connectors,
then give the left leg its own power feed or a separate bus branch. Raising the supply does not remove the drop.

### 3.9 Hung rule-based gait tracking (`bench/gait_hung/`)
Same controller, robot hung, steady part (gait time ≥ 8 s). Error = measured − target written the loop before.
- 0.25×: p99 1.6–2.8° per joint
- 0.5×: hip 2.2–2.6°, knee 3.3–4.0°, ankle 3.1–3.7°, temperature ≤ 32 °C
- 1× was tried once (2026-12-21) and stopped by the user after 4.5 s, still in the start-up. **No 1× steady-state data yet.**

This is not the HANDOFF step-4 playback of `targets_100hz.csv`; that is §3.12.

### 3.10 Slow quasi-static moonwalk on the table (beyond HANDOFF, `bench/slow_gait/`, `bench/ready_pose/`)
The user wanted a statically stable slow moonwalk before steps 3–5, so one was planned offline from the cad/v7 r1 static model (`analysis/slow_gait_feasibility.md`, `host/slow_gait.py`, `host/ready_pose.py`).

**Plan:**
- Step 35 mm, toe 12°, hip height 172 mm, 20 s per stage, 6 stages per cycle (L down, R up, L slide, R down, L up, R slide)
- Planned backward travel 70 mm per cycle (not measured)
- Peak joint speed ≤ 3°/s; max static torque 0.092 N·m
- Min planned CoM margin 7.5 mm

**Toe support:** with the cad toe-pad support the robot **fell forward in the L-slide** (2026-12-22): the toe foot slid forward as if it stood on its front wheel. The plan therefore uses the worse of "toe pad bears" and "front axle bears".

**Results:**
- Every stage runs stage by stage without falling.
- The continuous version (12 stages, 240 s, joins at 0.5 of the mean speed) completed once on 2026-12-23 (`20261223_123943`), max IMU tilt change 10.5°.
- Other continuous runs were stopped by the IMU tilt abort (10°, later raised to 20° by the user) or by the user.
- The moonwalk-ready pose (toe on one foot, 30 s) also runs: `bench/ready_pose/`.

All of these ran with the wheels in the state of §3.7, so the "sliding" foot was mostly dragged.

### 3.12 Step 4, hung: open-loop playback of `targets_100hz.csv` (`bench/playback_hung/`)
**Conditions:** robot hung, feet free. The whole 70 s table was played row by row at 100 Hz (loop 98.8–98.9 Hz, period
p99 10.2–10.3 ms), clamped to the soft limits, after a ≤ 30°/s move to row 0. Supply 4.8 V set. Factory servo
registers. Error = measured − target written one loop earlier; steady = gait time ≥ 8 s. "sim" = the simulated run's
own error on the same ticks (sim q one tick later − target, from `reference_log.npz`).

| Joint | 0.25× p99 | 0.5× p99 | **1× p99** | 1× sim p99 | 1× max | Effective lag real / sim (ms) | rms at that lag (°) |
|---|---|---|---|---|---|---|---|
| L hip | 1.5 | 2.3 | **3.8** | 2.7 | 4.8 | 41 / 32 | 0.42 |
| L knee | 2.6 | 3.7 | **5.1** | 3.0 | 6.5 | 42 / 25 | 0.72 |
| L ankle | 2.7 | 3.7 | **5.8** | 2.8 | 6.8 | 50 / 28 | 1.40 |
| R hip | 1.6 | 2.2 | **4.1** | 3.4 | 5.5 | 39 / 32 | 0.37 |
| R knee | 2.6 | 4.0 | **5.9** | 3.1 | 7.4 | 39 / 22 | 0.42 |
| R ankle | 1.9 | 3.2 | **5.9** | 3.1 | 7.7 | 40 / 28 | 0.59 |

- **Result: 1× FAIL** (pass = every joint steady p99 < 5° and no servo ≥ 60 °C). Hips pass; knees and ankles are 0.1–0.9° over.
- **Effective lag** = the shift of the target that best fits the measured angle (rms minimised over whole 10 ms loops, refined with a parabola). It lumps together the servo dead time (7.6–11.8 ms, §3.4), the slower response from the lower Kp, and the host loop (read at the start of a loop, write at its end).
- After that shift the residual is small (0.4–1.4° rms), so the real joints follow the shape of the motion and are simply later. The L ankle is the exception: its 1.4° matches its larger stop-short band (§3.5).
- **Real angle − simulated angle** on the same tick: mean −1.0 … +0.1°, p99 1.4–4.0°. Note the sim ran on the floor and the robot was hung, so the loads differ.
- Temperature ≤ 35 °C (L ankle at 0.5×), ≤ 27 °C in the 70 s 1× run.
- Voltage minimum 4.2–4.3 V (L ankle / L knee), right leg ≥ 4.6 V. This is milder than the rule-based gait's 3.7 V (§3.8).
- Ankle clamped loops: at 1×, L 647 and R 292 out of ~7000 (item 10 in §1).
- Floor part of step 4 not run. It is waiting for the wheel fix and train/v18 (§5).

### 3.11 IMU
- Calibration: accelerometer ellipsoid fit (offset up to 0.05 g, scale 0.998–1.018) and mount vectors in `calibration.yaml`. Gyro bias is zeroed at runtime (about −0.7 / +1.8 / 0.0°/s).
- **Not done:** the HANDOFF step-5 check of `g_body` / `w_body` against known poses (level → (0, 0, −1); nose up → g_y < 0, w_x > 0). The mapping from chip axes to the pelvis frame is not verified; do not assume it.

---

## 4. Suggested changes

### 4.1 cad/v8 (mechanical; the user decides)
1. **Wheel clutch seat:** give the HF0306 its own fit instead of `bearing_press −0.55`, e.g. ~0.05 mm interference or a slip fit plus glue. Print a test coupon with 4–5 bore sizes first. State the clutch orientation per foot in the assembly notes so both feet freewheel backward.
2. **Tyre:** PETG on the table (μ ≈ 0.4) leaves little margin before a wheel skids instead of rolling. Consider a TPU or O-ring tread again (μ ≈ 0.9).
3. **Ankle lever ear:** replace the M2 heat-set insert with a through-bolt and nylock nut, or a thicker ear with a longer insert. Check the crank-end insert and the bearing seats for the remaining ~2°.
4. **Tray:** fix a mount for the GY-521 (two screws; the BMI270 tray holes no longer apply). Update the electronics block (§3.3): no battery, buck module 22.5 g.
5. Check what the knee meets at 90° (§3.5).

### 4.2 train/v18 (simulation parameters, from the numbers above)

| Parameter | train/v17 | Suggested | Source |
|---|---|---|---|
| `servo.latency_ms` | 5–10 | **9–15** (robustness up to 20) | §3.4 + host loop |
| End-to-end check | sim effective lag 22–32 ms on the Q1 run | real **39–50 ms**: the v18 servo model should reproduce this on the same playback (hung) | §3.12 |
| Ankle target range | up to +30° used | keep ≤ +28° (soft limit), or revisit the 2° margin | §3.12 |
| `servo.kp_servo` | 4.0 | **2.3–3.2**, randomise 2.0–4.0 | §3.5 |
| `servo.kd_servo` | 0.04 | not fitted yet (overdamped knee / ankle) | §3.4 |
| Encoder-visible dead band (new) | — | half-band hip 0.4°, knee 0.6–1.1°, ankle 0.7–1.3°, applied on `e` before Kp | §3.4–3.5 |
| `backlash_deg`, ankle after the encoder | 0.5 + 0.2 | **~2°** (after the encoder; the servo cannot see it) | §3.6 |
| Posture / IMU pitch offset | — | randomise the pelvis pitch reference ±2° and bias standing ~3° back | §3.3, §3.6 |
| Supply | 4.8 V ratings | 4.8 V, but expect dips to 3.7–4.5 V in motion: consider a speed / torque derating of 15–20 % in robustness | §3.8 |
| Masses | cad (37 g battery) | measured electronics, no battery, total 414.9 g | §3.3 |
| `friction.wheel_rolling_resistance` | 0.02 | **unknown until the wheels are fixed**: do not train on the current > 0.12 | §3.7 |
| Toe pad μ, wheel μ, floor | 0.75 / 0.4 / — | not measured yet | — |

---

## 5. Not measured yet (planned on this side)
1. Wheels repaired, then the incline test per foot (rolls backward, locks forward) and the paper test again.
2. Toe-pad μ and wheel μ on the chosen floor, and the floor type.
3. Assembled play of the hips and knees (hung, hand push).
4. Step 2 full loop including the IMU read.
5. `g_body` / `w_body` sign check (step 5 prerequisite) and the `qd` unit check with a constant-speed move.
6. Full servo-model fit to the step-response curves (Kd, latency, dead band); comparison with the Kp from sag.
7. Supply sag: wiring / buck module under load.
8. Step 4 on the floor (safety line, 1× only) and step 5, after the wheel fix and train/v18.

Numbers marked provisional above can change once items 1, 6 and 7 are done. The wheel problem in particular makes
every floor result so far unrepresentative of the design.
