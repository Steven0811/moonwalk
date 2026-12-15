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
