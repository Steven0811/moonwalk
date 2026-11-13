# cad/v5 — r1 toward the human moonwalk (35° toe pad, split heel lift)

- **Parent:** cad/v4 (frozen 2026-11-12 at 5a1e2bd). Copied without `out/`.
- **Why (user, 2026-11-12):** after train/v13, make r1 move like the human moonwalk in `example-video.mp4` with every
  feasible change. train/v13 measured against the video (README there): support heel lift 17° vs ≈ 35°, slide travel
  0.50 leg vs 1.22, and at 70 mm the measured ZMP margin 9.1–9.9 mm, 0.6–1.4 mm below the 10.5 mm the plan kept at
  slide_start.
- **Downstream:** train/v14. Only r1 is built (`build.py` VARIANTS, `phase1b.py` VARS); r2–r5 stay in robot.yaml for
  reference.

## What v5 changes

| Item | v4 | v5 | Why / evidence |
|---|---|---|---|
| Toe-pad face angle (r1) | 18° | **35°** | the support foot's heel lift = the face angle; human ≈ 35° |
| Ankle range (r1) | −35 … +30° | −35 … **+35°** | plans use at most −20 … +25°; train/v12 met +30° in simulation at 70 mm (policy residual on top of the plan) |
| Foot state `lift` (`analysis/gait.py`) | — | switch-over + 4° (on the pad's rear edge, front wheels clear) | see the split heel lift below |
| Timings S2TL, S3TL, H1TL, H2TL (`tempo.py`) | — | trapezoidal slide; the swap rotates the feet only between flat and `lift`; the new support foot rises from `lift` to the face during slide_start → slide_acc, the old one comes down during slide_dec → slide_end | with the whole lift in the swap, a 35° face plans knee peaks of 576–664 °/s (S2T); split, 248–352 °/s |
| Plan margin (`design.py` `dynamic.M_SMOOTH`) | 10.5 mm | **12 mm** | train/v13 lost up to 1.4 mm between plan and measurement at the swap |
| Gait (`gait.yaml` fast, half_cycle r1) | step 40, O4n | **step 80, S3TL**, 2.0 s | analysis/human.py: S3TL passes at 70–100 mm |

The leg, foot length, wheels and stance are unchanged (r1: thigh 80, shank 72, ankle 28, foot 62 mm = 0.34 leg, stance 56).

## Phase 1 — `analysis/human.py` → `out/human_report.md`; `analysis/phase1b.py` → `out/phase1b_report.md`

Sweep (r1, 2.0 s, plan margin 12 mm): face 18 / 24 / 30 / 35° × step 70–100 × S2T / S2TL / S3TL / H1TL / H2TL.
- face 18° fails the lateral ZMP margin (7.2–9.2 mm) at every step once the plan keeps 12 mm fore-aft; ≥ 24° passes.
- the ankle dorsiflexion limit never binds in the plans (first sweep, limits 30 / 35 / 40°: identical results).
- S2T (whole heel lift in the swap) at 35°: knee 576–664 °/s planned, not buildable with the servo (train/v13 calibration:
  planned 325 → measured p99 285 °/s, acceptance p99 < 307). S2TL / S3TL: 248–352 °/s.

Phase 1B, r1 at step 80 / 2.0 s / S3TL: hip height 174 mm; **planned ZMP 12.0 / 18.4 mm** (binding at transfer);
m* 12.4 mm; knee at the back 16.5°; ankle −17.7 … +23.6°; lean +0.2° (max 15 mm); CoM speed CoV 0.47 (human pelvis
0.49, v4 r1 0.08); τ p99 0.118 / 0.078 / 0.071 N·m; battery region ±60 mm; standing flat 14.5 / 48.0 mm; pass.

`analysis/tempo.py` (default mode now the v5 sweep): steps 70 / 80 / 90 / 100 × cycles 1.8 / 1.9 / 2.0 × S2T, S2TL,
S3TL, H1TL → `out/analysis/tempo.json`, `out/tempo_report.md`. Every S2TL / S3TL case passes.

## Phase 2 — `build.py` → `out/model_report.md`

All checks pass (servo STEP, joint directions, zero pose, switch-over 10° with the 35° pad, symmetry, build volume,
electronics, mass / CoM vs phase 1 +1.0 % / 0.0 %, hard stops incl. ankle +35°, interference sweep over 108 poses;
hip roll pending as in v4). **r1 419.8 g**, standing CoM 125.6 mm. Views checked (`out/views/`): the 35° wedge at the
toe, keyframe poses as planned.

train/assets: `import_urdf.py --cad v5 --variant r1`, `postprocess_usd.py`, `check_model.py` ALL PASS
(`build/20261112-171314_r1_419.8g`).

## Used by train/v14

Final r1 policy (80 mm, 2.0 s, S3TL, 60 s, 1 env, PhysX): measured ZMP margin 10.6 mm (plan 12.0), slide 81.3 mm,
support heel lift 33° (the 35° face), drift 8.2 mm/m; robustness 64 envs 100 %. The plan's 12 mm margin left 1.4 mm
to the measurement, as v13's 10.5 lost 0.6–1.4. Slide travel 0.54 leg (human 1.22) is still the reach limit.

## Frozen (2026-11-13)

Frozen by the user together with train/v14, when cad/v6 (from cad/v4 r1, new battery tray) was started.
