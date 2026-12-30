# Hand-off addendum: walking with stiff one-way bearings (train/v18, 2026-12-27)

For the Claude Code session on the robot computer. Read `firmware/handoff/HANDOFF.md` (v18) first. This addendum
keeps its conventions, controller interface and steps. It adds a **second target set** for the case the user
reported on 2026-12-26: the wheels roll on the sandpaper floor, but stiffly, and a new HF0306 one-way bearing
turned by hand feels about as stiff as a wheel. The bearing itself causes the drag; it cannot be measured yet.

Constraints from the user: **no change to the foot design**. Wheels and tyres may change. The floor is sandpaper.

## 0. Summary

- The v18 toe-raise gait in `firmware/handoff/data/` tolerates only **≈ 0.25 mN·m** of bearing drag per axle in
  simulation; it fails at 0.5. The user's earlier push test (> 0.12 equivalent coefficient) implies **≥ ≈ 0.7 mN·m**.
  That gait will very likely not walk on the real robot.
- A modified gait passes the full v18 acceptance at bearing drag up to **1.25 mN·m per axle**, with tyres of
  friction 0.8 (simulation). With the stock PETG tyres (0.4) it passes up to 0.5 mN·m:
  - **flat support:** the support foot stays flat on its wheels and is never raised onto its toe;
  - **stronger hip/knee dead-band integrator:** `k_enc` 6 /s and limit 5°, instead of 3 /s and 2.5°.

  It is in **`firmware/handoff/drag_flat8/data/`**: same file set and same controller code as v18.
- Cost: the heel-toe look is gone. The robot glides backward with both soles flat. The slide is the same
  (65 mm per 8 s cycle).
- Hardware: none required for the first trial. If the slide falls short or the support foot creeps forward, fit
  higher-grip tyres (§5). All four one-way bearings stay.

## 1. Why the toe gait fails with bearing drag (measured in simulation)

- In the 8 s static plans the CoM must stay 1 cm inside the support polygon. The toe-raised support foot stands on
  an 8 mm toe pad, so the CoM sits over the slider's wheels:
  - the **slider carries ~75 % of the weight** (3 of 4.07 N);
  - the support carries ~25 % on average, **down to ~10 %** as the slider passes under the CoM.
- Ankle play (~2° in sim, 3.5–4° measured) drops the support foot from its toe pad onto its **front wheels** early
  in every slide. Those wheels are locked forward by their clutch, so its grip is tyre μ (0.4) × a load of
  0.6–1 N. Toe-pad friction barely matters: raising it to 1.0 changed nothing.
- The bearing drag is a constant torque that does not depend on the load. To roll the slider back, the support
  foot must supply `(clutch axles on the floor) × T / r` (r = 6 mm) through friction. With T ≥ 0.5 mN·m that
  exceeds the support's grip, so **the support foot is pushed forward instead of the slider rolling back**:
  - the slide shortens and the gait loses symmetry;
  - at some drag levels the robot falls backward at the first role swap (t ≈ 5.5 s).
- With the support foot flat, it carries ~50 % on average (≥ 30 % p5) on both of its locked axles, which roughly
  doubles the friction available.

## 2. What was tried

The bearing drag is unknown, so each method was scored by the **largest bearing drag T per axle (mN·m) at which
the gait still walks**.

"Walks" = stands 60 s, slide ≥ 58.5 mm (90 % of 65), left/right difference < 10 %, support-foot forward slip
< 6.5 mm. Static margin and pelvis pitch are given separately.

All runs used the same conditions:
- Isaac Sim PhysX, dt 1 ms, 1 env, 60 s, no harness, no viewer;
- the v18 servo model, latency 10 ms fixed;
- tyre rolling 0.02 plus T per axle (see §7 for the wheel model);
- s3h controller settings unless the method changes them.

| # | Method (hardware / software) | Passes up to T | Fails at | Notes |
|---|---|---|---|---|
| 0 | v18 toe gait as handed off (`data/`), 4 clutches | 0.25 | 0.5 (falls 5.6 s) | static margin 2–5 mm (already failing at T = 0) |
| 1 | Rear axles plain MR63ZZ (front clutch only) | 0.5 | 0.75 (slip 13.7 mm, sym 10.4 %) | wheel-only change; with the flat gait it is no better than 4 clutches (pelvis pitch +4.6°) |
| 2 | Tyre μ 0.8 (TPU / O-ring), toe gait, rear plain | 0.75 | 1.0 (falls 5.7 s) | |
| 3 | Toe pad μ 1.0 on sandpaper, toe gait | — | 0.75 (slip 16 mm) | no gain: the support stands on its wheels, not the pad |
| 4 | Plan with the CoM pushed toward the support in the slide (bias 1.0) | — | 0.75 (slide 50.6 mm) | |
| 5 | Same, allowing 3 mm less margin; + tyre 0.8 | 1.0 | 1.5 (slip 20 mm) | **static margin −17.5 mm**: survives on dynamics, not acceptable as a static gait |
| 6 | Support-ankle preload (sag ff −2° / −3°) | — | 0.75 (slip 14 mm) | no gain |
| 7 | Stronger hip/knee integrator alone (k_enc 6, 5°), toe gait | — | 0.75 (slip 12 mm) | |
| 8 | Slower 12 s cycle (toe and flat plans) | — | 1.0 / 1.5 | no gain: the drag does not depend on speed |
| 9 | **Flat support (plan `flat8`)**, stock tyre 0.4 | 0.5 | 1.0 (slide 26.6 mm) | static margin 14 mm |
| 10 | Flat support + tyre 0.8 | 1.0 (marginal: slip 6.17 mm) | 1.5 | tyre 1.0 does not help at 2.0 |
| 11 | **Flat support + tyre 0.8 + k_enc 6 / 5°** (candidate) | **1.25** | 2.0 (slide 34 mm); 1.5 borderline (slide 55 mm, slip 7.7 mm) | **full v18 acceptance passes**, see §3 |
| 12 | Same, k_enc 10 / 8° | — | 1.5 (slip 10 mm) | stronger is not better |
| 13 | Same, rear plain bearings | 1.0 | 1.5 (slip 8.2 mm) | pelvis pitch +4.6° |
| 14 | Flat support + CoM bias | — | 1.0 (slide 40 mm) | |
| — | No wheels: axles locked, μ 0.4 / μ 0.1 skids | — | — | μ 0.4 walks **forward** 334 mm; μ 0.1 falls at 5.6 s |

All runs (65) are listed in `train/v18/README.md`, section "Bearing-drag method study", together with the commands.

### Ideas not tested in simulation (not modeled)

- **Re-lubricating the clutches:** wash out the factory grease and use a drop of light oil. This is the cheapest
  way to lower T. The sim cannot predict it; the floor trial in §5 measures the effect indirectly.
- **Dither:** vibration to break the static friction of the clutch. Not modeled.
- **Closed-loop gait clock:** slow the plan when the slider stalls. A stall cannot be seen from the encoders: the
  joints track while the whole robot moves. It would need foot force sensing or servo current.
- Larger wheels: the equivalent coefficient scales with 1/r, but they need a foot change.

## 3. The candidate: what passes in simulation

Conditions: bearing drag 1.0 mN·m per axle on all four clutches, tyre 0.8, floor 1.0, plan `flat8`, `k_enc` 6 /s,
limit 5°, latency 10 ms, 60 s, 1 env, no harness. Run `train/v18/runs/gait/wheel_20261227-000042_cand_export`,
which also produced the files here:

| Metric | Measured | Criterion |
|---|---|---|
| Standing | 60 s, no fall | 60 s |
| Slide per step | 66.9 mm (66.1–67.6) over 12 slides; 504 mm in 60 s | > 58.5 mm |
| Left/right | 67.4 / 66.4 mm (1.5 %) | < 10 % |
| Support-foot slip | forward 0.24, backward 0.17 mm | < 6.5 mm |
| Static margin (contacts) | min 12.5 mm fore-aft (front edge, at 1.83 s and 5.83 s), 41.1 lateral; never < 10 mm | ≥ 10 mm |
| Sole plate | lowest 1.74 mm, never touches | — |
| Sliding sole | pitch p99 0.10°, both axles down 100 % | — |
| Pelvis pitch | −1.45 … +1.33°; mean lean −2.9° | ±3°, ≤ 4° |
| Tracking | p99 1.40°, max 2.25° | < 5° |
| Torque | p99 ≤ 0.09 N·m (hips), RMS ≤ 0.05 | p99 ≤ 0.62, RMS ≤ 0.216 |
| Joint speed | p99 ≤ 21°/s | < 307°/s |
| Weight-transfer roll-back | ≤ 0.88 mm | reported |
| Trajectory | lateral +6.7 mm over 504 mm (13 mm/m), heading +0.8° | reported |

The same settings at other bearing drags all pass the walking criteria, with static margin ≥ 12.5 mm and pelvis
pitch within ±3°:

| Tyre | T (mN·m) | Slide (mm) | Support slip (mm) |
|---|---|---|---|
| 0.8 | 0.25 | 67.1 | 0.03 |
| 0.8 | 0.5 | 66.5 | 0.03 |
| 0.8 | 1.25 | 63.2 | 2.79 |
| stock 0.4 | 0.5 | 66.2 | 0.15 |

Robustness: **64/64 envs stand 60 s**. Conditions: 64 envs, randomized friction ±30 %, mass ±15 %, electronics
±50 % / ±1 cm, latency 9–20 ms, Kp ×0.4–1.2, dead band ×0.5–1.5, ankle play 1.5–2.5°, derating ×0.8–1.0, rolling
resistance and **bearing drag ×0.5–1.5 around 1.0 mN·m**. Backward 103–509 mm in 60 s, mean 450 mm (plan 488).
Only standing is scored in this test, so the spread in distance means some envs slide short.

Plots: `cycle_margin.png`, `cycle_angle.png`, `cycle_torque.png` and `trajectory.png` in the run folder.
Video: `train/v18/runs/gait/wheel_20261227-001222_cand_mp4/walk_wheel.mp4` (20 s, 1920×1080, 50 fps).

## 4. Files (`firmware/handoff/drag_flat8/`)

| File | What changed vs `firmware/handoff/data/` |
|---|---|
| `data/targets_100hz.csv` | 62 s, 100 Hz, the commands of the simulated closed-loop run. Starts in the same standing pose (hip 17.15 / knee 32.12 / ankle 14.97°, both legs). Ranges: hip 10.8–22.7°, knee 24.5–33.7°, ankle 2.7–20.9° (the ankle never plantarflexes past flat) |
| `data/params.json` | `k_enc` **6.0** (was 3.0), `enc_limit_rad` **0.0873 = 5°** (was 2.5°); everything else as v18 (`mode: shankloop`, `k_shank` 1, `shank_limit` 2°, `ankle_enc` true, `cycle_s` 8, `t_startup` 2, `k_periodic` 1000) |
| `data/ref_table.npz` | the `flat8` plan: both feet stay at θ = 0, so the flat-foot weight `w` is 1 for both feet all the time and the toe/switch branch of the controller is never used |
| `data/reference_log.npz` | the encoder q, IMU pitch / gravity / rates the controller saw before each step, and the targets it produced |
| `data/actor.npz` | zeros (no policy), v17 shapes |
| `reference/moonwalk_ref.py` | identical to `firmware/handoff/reference/moonwalk_ref.py`; its default `DATA` is `../data`, i.e. this folder's data |

Replay check: `python reference/moonwalk_ref.py` agrees with the simulation within 1.46e-7 rad (8.4e-6°) on all
6200 ticks. Run it once on the robot computer before using the files.

The controller interface is unchanged (HANDOFF.md §2 conventions, §3 equations, `Moonwalk.step`), so the firmware
does not change; it only loads another data folder.

## 5. Steps on the real robot

Do HANDOFF.md step 5.0 first: verify the IMU mapping and loop timing. Then:

1. **Hung playback** (as step 4b) of `drag_flat8/data/targets_100hz.csv` at 1×. Log encoder vs target as before and
   compare with the toe-gait playback (same tool, same lag metric).
2. **Hung closed loop** with `drag_flat8/data`, as step 5. With `enc_limit` 5° the hip/knee integrators may wind
   further in the air than on the floor: report their peaks.
3. **Floor, sandpaper, stock tyres, safety line**, 3 cycles (24 s), closed loop. Film from the side (+X, robot's
   right) and from above, with a ruler on the floor. Measure from the video:
   - slide per step (target 65 mm);
   - support-foot forward creep per step;
   - net backward travel;
   - left/right difference.

   Then decide:

| Floor result | Meaning (from the simulation table) | Next |
|---|---|---|
| slide ≥ 60 mm, creep < 5 mm | T ≲ 0.5 mN·m | keep stock tyres; run 60 s |
| slide 40–60 mm or creep 5–25 mm | T about 0.75–1.5 mN·m | fit tyres with μ ≥ 0.8 and repeat |
| slide < 35 mm, support foot pushed forward ~ the step | T ≳ 2 mN·m: beyond every method tried | re-lubricate the clutches (§2), then repeat; report to the user |
| falls backward at the first role swap | slider stalled | stop; report the video |

4. **High-grip tyres**, if needed:
   - keep the **outer diameter 12.0 mm** and the width; the sole clearance (1.75 mm) depends on it;
   - e.g. a thinner PETG hub with a TPU tread, or a groove with an O-ring;
   - before fitting, measure the tyre friction on the sandpaper with a tilt test: lock the wheels, put the foot on
     a sandpaper-covered board and raise it until the foot slides; μ = tan(angle). The simulation assumed 0.8 for
     the tyre and 1.0 for the floor.
5. Optional A/B: re-lubricated clutches vs factory grease, same floor test. The slide per step is the indirect
   drag measure: 67 mm at T ≤ 1.25, 55 at 1.5, 34 at 2.0 with tyre 0.8.

Stop conditions as in HANDOFF.md, plus: the support foot visibly pushed forward by more than 20 mm in one slide.

## 6. What to send back

- Logs of steps 1–3, as listed in HANDOFF.md §6: targets, encoders, IMU pitch, integrator states `Ie` and `S`,
  servo load/current.
- The floor videos and the measured slide / creep per step, plus which tyre and lubrication were used.
- The tilt-test angles for the tyre, and for the toe pad if convenient.
- Anything that disagrees with §3, with conditions (floor, tyre, cable routing, supply voltage 4.8 V).

## 7. Caveats

- **Bearing drag is modeled as a constant torque per axle** in the free direction (Coulomb, load independent),
  plus a rolling coefficient of 0.02 × load. The real clutch may have stiction or be speed dependent. The
  one-way lock is the same ratchet model as before.
- **Friction values:** tyre 0.8 and floor 1.0 for the candidate are **assumptions**, not measurements. The stock
  0.4 tyre on the default 0.9 floor was also run (passes at 0.5 mN·m).
- All single-env numbers use a fixed 10 ms latency. Only the 64-env robustness test randomizes latency, Kp, dead
  band and ankle play.
- The flat gait satisfies the static criterion (≥ 1 cm) only because neither foot ever leaves its wheels.
  **Raising a heel brings back the toe-gait weakness of §1.**
- This hand-off does not replace `firmware/handoff/data/` (toe gait). The toe gait is still the one to use if the
  bearings are fixed (T ≤ 0.25 mN·m).

Simulation code (train/v18, uncommitted at the time of writing):
- `lib/env.py` / `lib/env_cfg.py`: options `wheel_crr`, `wheel_drag_nm`, `rear_free`, `wheel_lock`, `floor_mu`,
  `set_wheel_friction`, `set_toe_friction`;
- `tools/run_gait.py`: `--wheel-crr --wheel-drag --rear-free --wheel-lock --wheel-mu --toe-mu --floor-mu --enc-limit`;
- `tools/plan_slow.py --bias`;
- `tools/robustness.py`: the same wheel options;
- plans `plan/flat8.json` and `plan/flat8_report.md`.
