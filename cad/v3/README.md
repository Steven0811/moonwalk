# cad/v3 — forefoot wheels, heel never touching, dynamic stability criterion

- **Parent:** cad/v2 (frozen 2026-10-31 at ae4cac5). Copied from cad/v2 without `out/`, `README.md`, `VERSION.yaml`.
- **Why (user, 2026-10-31):** after train/v8 compared cad/v2's fw4 / fw9 / fw14, the user judged none acceptable:
  their PTFE heel skid touches the floor while the foot slides. In a real moonwalk the heel stays off the floor, the
  sliding foot is flat or tilted forward, and **both the support foot and the sliding foot touch only with the
  forefoot / toes**. A statically stable 4-s slow gait allows that only with the wheels at most about +9 mm ahead of
  the ankle (v2 README "Frozen").
- **User decisions (2026-10-31):**
  1. **Wheels only** (no PTFE-pad sliders).
  2. **The heel never touches**: heel 2 mm above the ground with the foot flat; the sliding foot rolls on its wheels
     only, the support foot stands on its toe pad.
  3. **Stability criterion = dynamic stability of the fast gait** (replaces the statically stable slow gait):
     2.0 s cycle, the planned ZMP (linear inverted pendulum) ≥ 10 mm inside the support polygon, fore-aft and
     lateral, over the whole cycle. Standing still (reset pose) must still be statically stable.
- **Downstream:** a new train version once phase 2 passes and the user approves the shape.

## Status

| Phase | State |
|---|---|
| 1 — dynamic analysis of forefoot-wheel feet (`analysis/dynamic.py` → `out/dynamic_report.md`) | done 2026-10-31: passes up to +14 mm with the ankle dorsiflexion limit raised to 40° (below) |
| 1 — step B (`analysis/phase1b.py` → `out/phase1b_report.md`) | done 2026-10-31: fwf9 / fwf14 / fwf19 all pass |
| 2 — build123d model | built 2026-10-31 (user: build all three and compare): all checks pass, URDF written; awaiting the user's review of the shape |

## What v3 changes (so far)

| File | Change |
|---|---|
| `config/robot.yaml` | concept `fwf` (forefoot wheels, `heel_clearance: 2.0`; analysis sweeps `axle_y`, `toe_length`, `toe_pad.length`); `mass_estimate.foot_fwf` |
| `config/gait.yaml` | `fast` (cycle 2.0 s, step 40 mm; the stability criterion); `fwf` half cycle with the O4n timing of train/v7–v8; `hip_height.fwf` start value |
| `analysis/gait.py` | `GaitModel.pose(..., py=)`: an explicit pelvis y instead of the keyframe interpolation |
| `analysis/statics.py` | `joint_torques(..., cop=, acc_g=)`: ZMP as the centre of pressure and the CoM inertia force on the support leg |
| `analysis/dynamic.py` | new: LIPM plan of a periodic CoM path (LP: max ZMP margin, then the most even speed), reachability bounds per sample, hip-height sweep, standing check, report |

## Phase 1 — findings (2026-10-31, `out/dynamic_report.md`)

Fast gait 2.0 s, step 40 mm, O4n timing; heel 2 mm clear; grid axle +9…+29 mm × toe 62 / 70 × toe pad 18 / 24 × ankle
dorsiflexion limit 30 / 35 / 40 / 45° × stance 56 / 66 mm × hip height 140–178 mm (320 geometries).

- **The binding constraint is the ankle, not the ZMP.** With both feet on the forefoot the CoM must sit over the
  forefoot; in a periodic gait the CoM's mean acceleration is zero, so its mean position cannot leave the support
  however dynamic the gait is. The shins must lean forward and the flat foot's ankle dorsiflexes beyond v1/v2's 30°
  limit: **no wheel position is reachable with ankle ≤ 30°**, even at +9 mm. The dynamic criterion therefore gains
  little over the static one (+9 mm with ankle 30° passed statically only at step 24, v2 README).
- Passing at step 40 (ZMP ≥ 10 mm fore-aft and lateral, knee 15–30° at the back, standing static ≥ 10 mm):

  | axle | needs | ZMP margin | knee@back | ankle used | CoM speed CoV | standing | τ p99 worst h / k / a |
  |---|---|---|---|---|---|---|---|
  | +9 | ankle ≤ 35°, toe 62, pad 24, H 168 | 12.0 / 13.4 mm | 18.0° | 33.6° | 0.31 | 12.6–14.3 mm | 0.04 / 0.06 / 0.12 N·m |
  | +14 | ankle ≤ 40°, toe 70, pad 24, H 164 | 12.0 / 12.6 mm | 18.7° | 38.9° | 0.26 | 12.6–15.7 mm | 0.04 / 0.06 / 0.13 N·m |
  | +19 | ankle ≤ 45°, stance 66, toe 70, pad 18, H 160 | 11.7 / 12.5 mm | 18.6° | 43.8° | 0.51 | 9.4–16.2 mm | 0.04 / 0.05 / 0.14 N·m |

  +19 passes only by making the ZMP oscillate at about 7 Hz (`out/analysis/dyn_best.png`): a numerical plan, not a
  trustworthy design. +24 and beyond: at most 8.8 mm.
- The narrowest instant is the weight transfer (both feet at the switch angle: wheels + toe-pad edges), as in train/v8.
- Torques are far below the rated 0.216 N·m everywhere; balance and the ankle range bind, not torque.
- Open for phase 2: an ankle hard stop at +40° must clear the shank against the foot (interference sweep).

## Phase 1B and phase 2 — fwf9 / fwf14 / fwf19 (2026-10-31)

User (2026-10-31): build all three passing wheel positions and compare. Robot-level differences per variant are in
`robot.yaml` `variant_overrides` (applied by `params.activate` / `analysis/model.apply_variant`).

| | fwf9 | fwf14 | fwf19 |
|---|---|---|---|
| Wheel axle ahead of the ankle | +9 mm | +14 mm | +19 mm |
| Toe / toe pad | 62 / 24 mm | 70 / 24 mm | 70 / 18 mm |
| Ankle dorsiflexion limit (hard stop) | 35° | 40° | 45° |
| Stance width | 56 mm | 56 mm | 66 mm (wider pelvis plate, tray, hip modules) |
| Hip height, fast gait | 169 mm | 165 mm | 159 mm |
| Planned ZMP margin fa / lat (phase 1B) | 12.0 / 13.4 mm | 12.0 / 12.6 mm | 11.7 / 11.8 mm |
| Max achievable ZMP margin m* | 12.6 mm | 13.9 mm | 11.7 mm |
| Knee at the back of the slide / ankle used | 16.8° / 18.6–32.1° | 18.3° / 26.3–37.7° | 23.4° / 35.0–44.9° |
| Peak CoM acceleration (plan) | 0.29 m/s² | 0.29 m/s² | 0.81 m/s² |
| τ p99 worst h / k / a | 0.04 / 0.06 / 0.12 N·m | 0.04 / 0.06 / 0.13 N·m | 0.04 / 0.05 / 0.14 N·m |
| Battery region (mass × 0.5–1.5) | ±60 mm | ±60 mm | −60 … +40 mm |
| Standing (switch, knees 25°) static margin fa / lat | 14.2 / 48.7 mm | 15.7 / 48.7 mm | 16.2 / 53.7 mm |
| Total mass (model) | 389.2 g | 393.5 g | 394.4 g |
| checks.py | all pass | all pass | all pass |

Fixed on the way:
- `checks._sweep_poses` called `joints()` without the variant, so with per-variant ranges the sweep used the default
  variant's ankle range (and switched `P` to it): now `joints(variant)`.
- Dorsiflexion beyond v1/v2's 30° swings the ankle crank lobe into the underside of the shank cap (3.3 mm³ at 35°,
  28 mm³ at 45°): the crank sweep over the ankle range is carved from the shank in the crank band (strip to the lobe's
  far edge). The shank therefore depends on the ankle range: `_shank_split(ankle_range)`, STL `shank_*_a35/a40/a45`,
  URDF mesh per variant.
- Printed parts that differ per variant get suffixes: `toe_pad18` / `toe_pad24`, `*_s66` (fwf19 pelvis plate, tray,
  hip modules), `shank` / `ankle_cover` `_a35` / `_a40` / `_a45`.

Note: with the foot flat the heel is 2 mm above the floor (collision box) and the printed sole plate 1 mm; tilting the
flat foot back by about 2° would let the heel touch, so the controller must keep the sliding foot flat or tilted forward.

## Frozen (2026-11-01)

train/v9 trained all three feet with the v7 control architecture (fwf14 best: measured ZMP margin 7.7 mm, no heel
contact by the 0.5 mm metric). The user judged none acceptable: the sliding foot still looks heel-down (the wheels under
the forefoot tilt the sole), fwf14 / fwf19 feet are too long for the robot's proportions, and the pelvis leans
forward while sliding. cad/v4 redesigns the robots and the gait: the support foot stands on its toe, the sliding foot
keeps its whole sole parallel to the floor and as close to it as possible (wheels under the front and the rear of the
sole; user 2026-11-01: rolling elements may touch, the sole plate never).
