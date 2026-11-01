# cad/v4 — five robots with flat whole-sole wheel feet, support on the toe

- **Parent:** cad/v3 (frozen 2026-11-01 at d211aa2). Copied from cad/v3 without `out/`, `README.md`, `VERSION.yaml`.
- **Why (user, 2026-11-01):** after train/v9 the user judged none of cad/v3's feet acceptable: the sliding foot still
  looks heel-down, fwf14 / fwf19 feet are too long for the robot, and the body leans forward while sliding. Request:
  redesign the robot and the gait (only the control loop is carried over); **the support foot stands on its toe; the
  sliding foot keeps its whole sole parallel to the floor and as close to it as possible**; build five different
  robots, the shape needs no prior approval as long as each is stable and the gait meets the requirements.
- **User decision (2026-11-01):** rolling elements under the rear half of the sole may touch the floor; the sole plate
  never does.
- **Downstream:** train/v10.

## What the user saw in v3, measured

| v3 complaint | Cause (measured) | v4 |
|---|---|---|
| sliding heel looks down | wheels only under the forefoot: the sole pivots on them, heel 1.4–2 mm up but the sole tilted | wheels under the front **and** the rear of the sole: the sole sits on four wheels, parallel, 1.75 mm above the floor |
| feet too long | forefoot-only contact needs the CoM over the forefoot: toe 62–70 mm (foot 88–96 mm = 0.53 × leg) | foot 62–68 mm (0.34–0.36 × leg; v1 was 68 mm) |
| body leans forward | pelvis 45–64 mm ahead of the support foot (train/v9 pitch was only 0–2°: the lean was the pelvis position, the shins tilted forward) | pelvis over the midpoint of the ankles: mean lean +0.5 … +3.1° (1.6–9.9 mm) |

## Foot concept `fsw` (robot.yaml `concepts`)

- One-way wheels Ø 12 × 4 on a **front** and a **rear** axle (each a 3 mm hardened pin with an HF0306 needle clutch and
  two MR63ZZ in its own block). The sole plate lies flat 1.75 mm above the floor (the clutch seat with a 1 mm wall under
  it is the lowest body point; Ø 12 wheels are the smallest the clutch allows). Ahead of the front axle the underside
  rises toward the toe pad (clear of the switch posture).
- The foot pivots about the **front axle** onto the TPU toe pad at the tip (switch-over 10.0° measured on the solids; the
  rear wheels lift 3.5 mm by then). Toe pad 8 or 12 mm.
- Collisions: four wheel spheres (`{side}_wheel_in/out`, `{side}_rear_wheel_in/out`, new link `{side}_rear_wheel`,
  joint `{side}_rear_wheel_axle`), the toe pad, the flat sole box (`{side}_foot_sole`, printed PETG μ 0.4: a touch is
  visible in train/'s contact statistics) and the foot body.
- **Wheel set mass:** two clutched axles = 6.3 g of wheel links + 2.4 g of clutches / bearings per foot, above the 6 g
  guideline of cad/CLAUDE.md (one-way at both axles so neither end can roll forward; a free rear axle would save ~1 g).

## Phase 1 — `analysis/design.py` → `out/design_report.md`

Fast gait 2.0 s, step 40 mm, O4n timing; planned ZMP (LIPM, `dynamic.plan`) ≥ 10 mm inside the support polygon,
reachable, knee 15–30° at the back of the slide, torque p99 ≤ 0.216 N·m, standing static ≥ 10 mm, buildable
switch-over, **mean body lean ≤ 4°**, **foot ≤ 0.38 × leg**. Grid: thigh 80 / 88 × shank 72 / 80 × stance 56 / 66 / 74 ×
toe 40 / 43 / 46 × heel 18 / 22 × toe pad 8 / 12 × front axle at the buildable limit or 4 mm behind (288 designs).

Findings:
1. **The role swap binds.** With v3's swap (both feet at the switch angle: front wheels + pad edges) the support
   polygon shrinks to 11 mm and no design exceeded 6.8 mm. **v4 swap: the support comes down flat first ('transfer':
   both soles flat on all eight wheels, the longest support), then the old slider rises onto its toe** (`gait.yaml`
   half_cycle `fsw`). 70 of 288 designs then pass.
2. With no slack the even-speed LP reaches its margin by making the ZMP oscillate (as fwf19 did in v3); the plan now
   keeps 10.5 mm and spends the rest on an even CoM speed (`dynamic.M_SMOOTH = 10.5` in design.py).
3. Front axle position is set by buildability: the pad's rear edge must be ≥ 17.2 mm ahead of it (≤ 1° switch-angle
   change per 0.3 mm print error), so short toes leave a short flat support; toe 34 never passes.

## Phase 1B — `analysis/phase1b.py` → `out/phase1b_report.md` (link masses from the phase-2 solids)

| | r1 | r2 | r3 | r4 | r5 |
|---|---|---|---|---|---|
| Character | compact: v1–v3 legs, shortest foot | long thigh | long shank | wide stance | long thigh, mid stance, short heel |
| Thigh / shank / stance | 80 / 72 / 56 | 88 / 72 / 56 | 80 / 80 / 56 | 80 / 72 / 74 | 88 / 72 / 66 |
| Toe / heel / pad | 40 / 22 / 8 | 43 / 22 / 12 | 46 / 22 / 12 | 43 / 22 / 8 | 46 / 18 / 8 |
| Front / rear axle | +14 / −15 | +13 / −15 | +16 / −15 | +17 / −15 | +20 / −11 |
| Foot length / leg | 62 / 0.34 | 65 / 0.35 | 68 / 0.36 | 65 / 0.36 | 64 / 0.34 |
| Hip height (fast gait) | 176 | 184 | 182 | 174 | 182 mm |
| Planned ZMP margin fa / lat | 10.5 / 20.8 | 10.5 / 21.3 | 10.5 / 19.9 | 10.5 / 23.3 | 10.5 / 22.4 mm |
| Body lean mean (max) | +1.1° (12.1 mm) | +0.7° (10.5) | +0.5° (10.4) | +1.9° (13.5) | +3.1° (18.9) |
| Knee at the back of the slide | 20.3° | 20.9° | 27.9° | 26.5° | 23.7° |
| CoM speed CoV / peak acc. | 0.08 / 0.15 | 0.12 / 0.20 | 0.02 / 0.06 | 0.18 / 0.25 | 0.13 / 0.21 m/s² |
| τ p99 worst h / k / a | 0.09 / 0.05 / 0.06 | 0.10 / 0.05 / 0.06 | 0.10 / 0.06 / 0.07 | 0.08 / 0.06 / 0.06 | 0.09 / 0.05 / 0.07 N·m |
| Standing (feet flat, knees 25°) static fa / lat | 14.5 / 47.7 | 14.0 / 47.7 | 15.5 / 47.7 | 16.0 / 56.7 | 15.5 / 52.7 mm |
| Battery region | ±60 | ±60 | ±60 | ±60 | ±60 mm |
| Phase 1 | pass | pass | pass | pass | pass |

Standing is now **flat** (all eight wheels on the floor): the long flat support gives 14–16 mm, more than the switch
posture (8.5 mm).

## Phase 2 — `build.py` → `out/model_report.md`

All checks pass for r1 … r5 (interference sweep, hard stops, build volume, symmetry, zero pose, switch-over 10.0°,
electronics, mass / CoM vs phase 1, joint directions); URDF written. Mass 392.5 / 397.0 / 399.6 / 396.1 / 397.2 g.
train/assets: imported (`--cad v4 --variant all`), post-processed, `check_model` ALL PASS for all five.

## What v4 changes in code

| File | Change |
|---|---|
| `config/robot.yaml` | concept `fsw` + r1 … r5; `variant_overrides` with thigh / shank / ankle height / stance / ankle range; `mass_estimate` per robot from the solids; collision name `rear_wheel`; thigh taper relative to the knee |
| `config/gait.yaml` | half cycle `fsw` (flat-first role swap) and r1 … r5 (planned pelvis keyframes), hip heights, flat standing |
| `params.py` | `activate` overrides the leg geometry too; `is_wheel2`, `axles`; `foot_cfg` for `wheel2` |
| `parts/foot.py`, `parts/hardware.py` | a wheel block, clutch and bearings per axle; flat sole underside |
| `parts/leg.py` | geometry read at call time (thigh / shank vary); shank cache keyed by its length |
| `links.py`, `assembly.py`, `urdf.py`, `checks.py`, `build.py` | rear wheel link / joint / collisions; switch-over check with the rear wheels; one part set per robot |
| `analysis/kinematics.py`, `model.py` | `wheel2` foot; per-robot leg geometry and measured link masses |
| `analysis/design.py`, `phase1b.py`, `write_gait.py` | v4 phase 1 (sweep, body lean, proportion), phase 1B per robot, gait.yaml writer |
