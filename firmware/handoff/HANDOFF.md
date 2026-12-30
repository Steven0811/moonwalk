# Hand-off: moonwalk robot, train/v18 — the 8 s moonwalk (0.25×), real-robot steps 4–5

Written 2026-12-26 on the training computer (Isaac Sim / Isaac Lab) for **Claude Code on the computer that is wired
to the servos**. It replaces the 2026-12-15 hand-off (train/v17, 2.0 s cycle, Q1 policy). It answers
`firmware/HANDBACK.md` (bring-up 2026-12-15 … 12-25, branch `motor-test` 1ab98e9). Read it in full, then the root
`CLAUDE.md`. `train/v18/README.md` has every simulation number with its conditions.

> **Addendum 2026-12-27 — stiff one-way bearings.** In simulation the toe gait in `data/` tolerates only about
> 0.25 mN·m of bearing drag per axle; the real bearings are likely well above that. Before any floor trial, read
> `drag_flat8/HANDOFF_DRAG.md`. It provides a flat-support gait (`drag_flat8/data/`, same controller interface)
> that passes acceptance in simulation up to 1.25 mN·m.

## 0. Working with this user

- **Reply in Chinese (Traditional)**. Figures / chart text in English.
- **Commit only when the user asks.** End commit messages with the trailer
  `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`. Never commit `example.mp4`.
- **Never modify frozen versions**: `cad/v1`–`cad/v7`, `train/v1`–`train/v17` are frozen; `train/v18` is open on the
  training computer, do not edit it from your side. Your work goes under `firmware/`.
- **No `pip install` and no new dependencies without asking.** End processes by PID only. Do not run long jobs
  without asking.
- Root `CLAUDE.md` "General rules" apply: measure units, **calibrate every sign against a known case**, look one
  layer down when nothing responds, **report every number with its conditions** (supply voltage, hung or on the
  floor, safety line or not, duration, joint, floor surface).
- Safety: anything new first hung; a key that disables torque on all servos at once; watch temperature, current and
  the supply voltage (HANDBACK §3.8: dips to 3.7–4.3 V).

## 1. What changed since the v17 hand-off (user decisions 2026-12-25)

| Item | v17 hand-off | v18 (this hand-off) |
| --- | --- | --- |
| Target gait | 2.0 s cycle, dynamically balanced (ZMP) | **8.0 s cycle (0.25×)**, same step geometry (~65 mm per cycle), quasi-static. The 2.0 s gait is **postponed, not dropped** |
| Gait plan | v17 table | **re-planned** for 8 s (not a slowed copy): rise 0.6 s → slide 2.5 s → lower 0.5 s → both flat 0.4 s, per half cycle |
| Controller | rule-based + PPO residual Q1 | **rule-based only** (`mode: shankloop`); the policy is off (`actor.npz` = zeros, residual gate never opens) |
| Joint feedback `q` | (sim used true joint angles) | **servo encoder positions**, exactly what your bus reads |
| Servo model in the sim | Kp 4, latency 5–10 ms, backlash 0.5° | fitted to your bench / playback logs: latency 9–15 ms, stop-short dead band 0.5–1.5°, Kp 6–10, ankle play 2° after the encoder |
| Mass | CAD 415.4 g with battery | **measured 414.9 g, no battery**, bench PSU → buck 4.8 V |
| Standing pose | hip 15.42 / knee 25.08 / ankle 9.65° | **hip 17.15 / knee 32.12 / ankle 14.97°** (both legs; pelvis 5 mm behind the feet midpoint, H 174 mm) |

**If a battery is fitted again**, the step-3 measurements and this controller must be redone (mass, CoM, servo
speed / torque all change).

## 2. Joint and IMU conventions (must match exactly)

Order everywhere: `L_hip_pitch, L_knee_pitch, L_ankle_pitch, R_hip_pitch, R_knee_pitch, R_ankle_pitch`; radians
unless a column says `_deg`; your `calibration.yaml` (raw zeros, signs, soft limits) stays valid.

| Joint | Range | Positive | Standing pose | Steady gait targets (v18) | Target speed p99 / max |
| --- | --- | --- | --- | --- | --- |
| hip | −30 … 90° | leg forward | 17.15° | 3.9 … 26.0° | 19 / 19 °/s |
| knee | 0 … 120° | flexion | 32.12° | 26.0 … 39.1° | 29 / 31 °/s |
| ankle | −35 … 30° | dorsiflexion (toe up) | 14.97° | −7.6 … 23.7° | 61 / 71 °/s |

**Pelvis pitch input of the controller** (`pelvis_pitch`, rad): rotation about **+X (robot's right)**, **nose up
positive**. HANDBACK reports the standing lean as −3.1 / −3.7° with "lean back < 0", i.e. **`pelvis_pitch = −lean`**
(robot leaning back = nose up = positive; consistent with `calibration.yaml` `pitch_axis`, "forward lean = positive",
and with HANDBACK §3.6 foot pitch = −lean + hip − knee + ankle). Check it before every closed-loop session: robot level → ≈ 0; tip it back by
hand → `pelvis_pitch` grows. **A wrong sign makes the ankle loop positive feedback** (train/v10: tipped over in 0.9 s).
HANDBACK §3.11: the GY-521 (MPU-6500) chip-to-pelvis mapping is not verified yet; do that first (step 5.0).

## 3. Files in `firmware/handoff/`

| File | Contents |
| --- | --- |
| `data/targets_100hz.csv` | `t_s` + six joint targets (deg), 100 Hz, 62 s: the commands of the simulated closed-loop run (starts in the standing pose; 2 s start-up to both feet flat; 8 s cycle from t = 2 s) |
| `data/reference_log.npz` | per 100 Hz step of that run: `tick`, `q` (**encoder**, rad), `qd`, `grav`, `angvel`, `pitch` (the `pelvis_pitch` the controller used), `base` = `targets` (sent to the servos), `act` / `act_raw` / `gate` (zeros), `root_z`, `backward_mm`, `fallen`. All inputs are the state the controller saw at that tick |
| `data/ref_table.npz` | gait reference per tick, 7000 ticks: `hk_plan` (planned hip, knee; L then R), `phi` (desired foot pitch), `theta` (desired plantarflexion), `tc`, `phase`, `support`, `startup`. Exactly periodic from tick 1000 with 800 ticks (8 s) |
| `data/params.json` | constants: `mode: shankloop`, `k_enc` 3 /s, `enc_limit_rad` (2.5°), `k_shank` 1 /s, `shank_limit_rad` (2°), `ankle_enc` true, `flat_on/off_rad` (1° / 4°), `sag_ff_rad` (−0.6°), `load_on/full_rad` (10° / 14°), `cycle_s` 8, `t_startup` 2, `k_periodic` 1000, `q_stand_rad`, joint limits, `gate_s` (never opens) |
| `data/actor.npz` | zeros of the v17 shapes (35 → 256 → 128 → 64 → 6), kept so the v17 calling code loads unchanged |
| `data/q1_model_14675.pt`, `q1_run_config.json` | **v17 leftovers, unused by v18** (the Q1 checkpoint) |
| `reference/moonwalk_ref.py` | pure-numpy v18 controller, **same `Moonwalk.step(tick, q, qd, grav, angvel, pelvis_pitch)` call as v17**. `python3 moonwalk_ref.py` replays the simulated run: max \|numpy − sim\| = **2.1e-5°** on the targets. Any port must pass the same replay test |

Export conditions: `train/v18/tools/run_gait.py --gait slow8z --ankle-mode shankloop --k-shank 1 --shank-limit 2
--ankle-enc --latency-ms 10 --seconds 60 --export …`, run `wheel_20261226-*_final2`; Isaac Sim 6.1 PhysX dt 1 ms,
control 100 Hz, 1 env, nominal parameters, v18 servo model, servo latency 10 ms fixed, no harness.

### What the controller does (`params.json` `mode: shankloop`)

```
hip, knee   target = plan + Ie,  Ie += dt·k_enc·(plan − q)            |Ie| ≤ 2.5°   (servo dead-band compensation)
flat ankle  target = φ − (hip_plan − knee_plan) + S,
            S += dt·k_shank·w·((pelvis_pitch + q_hip − q_knee) − (hip_plan − knee_plan))   |S| ≤ 2°
toe ankle   target = φ − (q_hip − q_knee) + wl·sag_ff, then + (1 − w)·Ie_ankle (same encoder integrator)
```

`w` = 1 while the foot is planned flat (θ < 1°), 0 above 4°. The HD-1910 stops 0.5–1.5° short of its target
(HANDBACK §3.4–3.6); the integrators push the encoder onto the plan. The flat-foot term drives the shank's world pitch
(IMU + hip / knee encoders) back to the plan, which also corrects the ~2° ankle play the encoder cannot see.

## 4. Simulation results you will compare against (train/v18 README, stages 3 and 5)

| Metric (60 s, 1 env, latency 10 ms, no harness) | Sim |
| --- | --- |
| Falls | none (60 s) |
| Backward per slide / per cycle | 68.3 mm per slide (67.6–69.2), 583 mm in 60 s (~9.7 mm/s) |
| L/R slide symmetry | 0.7 % |
| Support-foot slip per slide | ≤ 3.6 mm forward, ≤ 3.4 mm backward |
| Pelvis pitch (steady) | −2.2 … +3.2° (reference_log), up to +4.2° in the early slide |
| Encoder − target (1 tick later), p99 | hip 1.6–1.7°, knee 1.6–2.0°, ankle 1.8–2.8° |
| Torque | p99 ≤ 0.13 N·m, never saturated |
| Lateral drift | −32 mm per metre, heading −1.9° |
| Robustness | 64 / 64 envs stand 60 s with friction ±30 %, mass ±15 %, electronics ±50 % / ±1 cm, latency 9–20 ms, Kp ×0.4–1.2, dead band ×0.5–1.5, ankle play 1.5–2.5°, derating ×0.8–1.0, rolling ±50 % |

**Known weak point (sim): static margin only ~5 mm**, not the 10 mm target (min 4.5 mm, p5 7 mm), early in each slide
(cycle 0.8–1.5 s and 4.8–5.5 s): the toe-raised support foot (planned 11°, switch-over 10°) settles from its toe pad
onto its front wheels, the pelvis pitches back up to +4° and the CoM moves toward the rear foot's axle. The plan
itself only reaches 8.5–11 mm there. **Use the safety line on the floor.** If the real robot falls, it is most likely
backward in that window: report time mod 8 s and direction.

**Open item: the real wheels do not roll** (HANDBACK §3.7, rolling resistance > 0.12). The sim uses the design
value 0.02 (±50 % in robustness). Floor results with the current wheels are not comparable with the sim: the slide
needs the wheels to roll back. Fix / re-measure the wheels first, or state the measured rolling resistance with every
floor result.

## 5. Steps

Steps 1–3 are done (HANDBACK §3.1–3.6, `calibration.yaml`, `bench/`). Do these in order; report the measured reason
if one cannot pass instead of forcing it.

### Step 4b — hung open-loop playback of the 8 s targets

Play `data/targets_100hz.csv` at **1× (= the 8 s cycle; no slowing down)**, robot hung, feet in the air, same tool as
HANDBACK §3.12 (move slowly to row 0 first; clamp to the soft limits). Log targets, encoder, load / current,
temperature, supply voltage, IMU at every tick.

Pass: per joint, steady part (t ≥ 10 s), error = encoder − target written one tick earlier: **p99 < 5°**. Compare
with the sim's 1.6–2.8° (the sim walked on the floor, so loads differ) and with your v17 0.25× playback
(p99 1.5–2.7°). Open-loop playback lacks the integrators, so the dead band (0.5–1.5°) stays in the error.

### Step 5.0 — IMU and loop timing (before any closed loop)

1. Map the GY-521 axes to the pelvis frame (+X right, +Y forward, +Z up). Known poses: level → `g_body ≈ (0, 0, −1)`;
   tip nose up by hand → `g_y < 0`, `w_x > 0` while tipping, and `pelvis_pitch > 0`. Write the mapping into
   `calibration.yaml`.
2. Measure the full loop (sync write 6 + read 6 positions + IMU read) 1000×: **p99 < 10 ms** (HANDBACK §3.2 measured
   6.1 ms without the IMU; the IMU read was 1.4 ms standalone).
3. On the new computer run `python3 firmware/handoff/reference/moonwalk_ref.py` (replay test, must print ~1e-5°),
   and the same test for any port.

### Step 5 — closed loop with the v18 rule-based controller

Each 100 Hz tick (tick 0 = start, robot in the standing pose `q_stand_rad`):

```
q            = calibrated ENCODER angles (rad); the controller expects exactly these (sim feedback = encoder)
qd, g, w     = joint speeds, gravity in the pelvis frame, pelvis angular velocity (logged only; the policy is off)
pelvis_pitch = IMU pitch about +X, nose up > 0 (§2)
targets, _   = Moonwalk.step(tick, q, qd, g, w, pelvis_pitch)   → servos (after calibration / soft limits)
```

- `Moonwalk.reset()` before each run; the integrators start at zero and settle during the 2 s start-up.
- Order of trials: **hung** (compare the closed-loop targets with step 4b's; the integrators will wind to their
  limits in the air: expected, report it) → **on the floor with the safety line** → free.
- Abort rules: |pelvis_pitch| > 10° (or your IMU tilt abort), servo > 60 °C, supply < 4.0 V.

Pass (on the floor, no line): 60 s without falling; report backward distance per slide (sim 68 mm), pelvis pitch range
(sim −2.2 … +4.2°), encoder − target p99, the integrator values `S` and `Ie` (sim: within their limits), lateral drift
per metre, temperatures, supply minimum, and a side-view video. Compare each with `reference_log.npz` and state the
conditions (floor, wheel rolling resistance, supply voltage, line or not).

## 6. What to send back

Update `firmware/HANDBACK.md` and commit / push `firmware/` when the user agrees: step 4b and step 5 logs (small
ones; videos and large logs stay out of git, ask the user where), the IMU mapping, the loop timing, and the wheel
rolling resistance after any repair. The training computer then updates train/v18 (or a new version) and, when the
8 s gait works on the real robot, moves back toward the 2.0 s gait.
