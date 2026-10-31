# cad/v2 — redesigned foot and gait: flat sliding foot that slides on the forefoot

- **Parent:** cad/v1 (frozen 2026-10-25 at 0336e87). Copied from cad/v1 without `out/`, `README.md`, `VERSION.yaml`.
- **Why (user, 2026-10-25):** after train/v7 the user found that the gait does not look like a moonwalk because of
  the design itself: in a real moonwalk the sliding foot is **flat** and slides **mainly on the forefoot (toe
  side)**, not on the heel. cad/v1 slides on one-way wheels under the midfoot–heel. v2 redesigns the foot structure
  and the gait **from phase 1**.
- **Plan (user choice):** analyse both foot concepts and compare which is better (cad/CLAUDE.md "Foot design"):
  - **F (forefoot slider)**: sliding element (one-way wheels, or a low-friction pad) under the ball of the foot,
    gripping pad at the very tip of the toe, heel just clear of the floor or lightly touching.
  - **S (whole flat sole)**: the whole flat sole slides; the gripping toe tip touches only when plantarflexed.
- **Downstream:** train/v8 is created from cad/v2 once its phase 2 passes and the user approves the shape.

## Status

| Phase | State |
|---|---|
| 1 — step A: foot concept comparison | done 2026-10-25 (`out/concept_report.md`) |
| Direction (user, 2026-10-30) | only the wheeled directions of the report §7: model all of them → `fw4`, `fw9`, `fw14` |
| 1 — step B: full sizing report (battery region, standing pose, constant-speed pelvis) | done 2026-10-30 (`analysis/phase1b.py` → `out/phase1b_report.md`): all three pass, also with a constant-speed pelvis (fw4 12.0, fw9 11.4, fw14 10.1 mm); fw14's battery region is only Δy ∈ [−10, 0] mm → its rail travel shortened to that |
| 2 — build123d model | `fw4` / `fw9` / `fw14` built 2026-10-30: STL, STEP, URDF, views, `out/model_report.md`; all checks pass (hip roll not modelled, as v1) |

## What v2 changes (so far)

| File | Change |
|---|---|
| `analysis/kinematics.py` | `FootGeom` slider generalised: wheels or a flat patch anywhere along the foot (`slider`, `sole_rear`, `patch_rear`, `slide_extent`); v1 `wheel` / `ptfe` unchanged; `foot_geom` reads `geometry.foot.concepts` for `fwheel` / `fpad` / `sole` |
| `analysis/sizing_report.py` | side-view figure draws any slider (wheel or patch) |
| `analysis/concepts.py` | new: concept comparison → `out/concept_report.md` (+ figures in `out/analysis/`) |
| `analysis/animate_concepts.py` | new: kinematic animation of the analysed gait (best geometry per concept + v1) → `out/analysis/v2_concepts_gait.gif` (not in git) |
| `config/robot.yaml` | `geometry.foot.concepts` (common foot + the three sliders); `mass_estimate.foot_fwheel/fpad/sole` (estimates from the v1 feet) |
| `config/gait.yaml` | hip height and keyframes for `fwheel` / `fpad` (v1 wheel sequence) and `sole` (v1 PTFE sequence); `step_length_by_variant` and derived hip height / pelvis keyframes for `fw4` / `fw9` / `fw14` |
| `config/robot.yaml` (2026-10-30) | concepts `fw4` / `fw9` / `fw14` (axle +4 / +9 / +14 mm, toe 62, toe pad 18, heel touching), `foot_variant: fw14`; `structure.foot.wheel_block`, `heel_skid`; `mass_estimate.foot_fw*` |
| `analysis/kinematics.py` (2026-10-30) | `foot_concept`: a concept may override `toe_length`, `heel_length`, `heel_clearance`, `toe_pad` of `common` (never `width`: the wheel's own key) |
| `analysis/gait.py` | step per variant (`step_length_by_variant`) |
| `params.py` | `foot_cfg(variant)` (foot dimensions per variant in v1's layout), `is_wheel(variant)` |
| `parts/foot.py`, `parts/hardware.py` | dimensions from `foot_cfg`; bearing / clutch block centred on the axle wherever it is (was the v1 heel block); keel sweep carved from it; new part `heel_skid` (PTFE-taped, 10 × 42 × 2 mm) when the heel touches |
| `links.py`, `assembly.py`, `urdf.py`, `checks.py`, `build.py` | wheel feet by `is_wheel` instead of the name `wheel`; heel skid collision = `{side}_foot_sole` (PTFE zone); switch-over check counts the skid as support; phase-1-dependent checks PENDING when phase 1B is missing; `VARIANTS = fw4, fw9, fw14` |

## Phase 1 step A — findings (quasi-static 4-s gait, `out/concept_report.md`, 2026-10-25)

Leg, stance, foot width, step 40 mm, toe-pad face 18°, switch-over 10° as v1; grid over toe length, toe-pad length,
slider position and heel (touching / 1.5 mm clear). Pass = v1's phase-1 criteria and a buildable switch-over (≤ 1°
for a 0.3 mm print error, recess ≥ 2 × the 1° tilt edge lift, slider ≥ 2 mm clear when toe-raised).

- **The further forward the sliding contact, the shorter the support polygon**: the toe-raised foot stands on its
  toe tip and the flat foot on its ball, both at the front, so the CoM must sit far ahead of the ankles.
  - `fwheel` (wheels under the ball): passes only with the axle at +4 mm (under the ankle) and the heel touching
    (worst margin 12.0 mm; the heel can carry 0 % of the load). Axle +9 mm: 8.9 mm; +14 mm and beyond: the CoM
    cannot be inside the polygon at step 40.
  - `fpad` (PTFE pad under the ball): never passes (best 10.1 mm with the knee 36° at the back of the slide).
  - `sole` (whole flat sole): passes easily (worst margin 17–23 mm), but the sliding foot's heel must carry
    13–43 % of the body weight: it slides on the whole sole, not mainly on the forefoot.
- **Wheels at the ball (+14 mm) become possible** with a shorter step (24 mm: margin 11.6 mm, all criteria met,
  heel touching but unloadable) or with a larger ankle dorsiflexion limit (35° at step 40: margin 11.7 mm, but the
  back-of-slide knee is 38.7°, outside v1's 15–30°). +19 mm stays below 10 mm in every case tried.
- Torques are far from the limit in every case (worst-case p99 ≤ 0.14 N·m); the binding constraint is static
  balance, not torque.
- **With the pelvis gliding back at constant speed** (as train/v4+ and a real moonwalk; the margins above let the
  pelvis keyframes swing back and forth): fwheel best 12.0 → 5.4 mm, fpad 10.1 → 4.2 mm, sole 22.9 → 21.7 mm, v1
  wheel 14.1 → 12.9 mm. Wheels at the ball (+14 mm) then need a slow-gait step of about 16 mm (10.6 mm; step 24 mm:
  7.4 mm); the whole sole keeps 21.3 mm even at step 50 mm. (Pelvis start scanned in 1 mm steps; knee and torque
  not rechecked: indicative.)

Technical report (Claude Docs, 2026-10-25): https://claude.ai/artifact/JHhhF7LoNkivyCU3VHJmnD

## Phase 2 — wheeled forefoot feet (2026-10-30, `out/model_report.md`)

| | fw4 | fw9 | fw14 |
|---|---|---|---|
| Wheel axle (ahead of the ankle) | +4 mm | +9 mm | +14 mm |
| Slow-gait step (phase 1, static) | 24 mm | 16 mm | 16 mm |
| Phase-1 margin fa / lat (free pelvis, knee 27°) | 15.4 / 16.1 mm | 13.3 / 16.9 mm | 11.2 / 16.2 mm |
| Total mass (solids) | 388.5 g | 389.8 g | 392.0 g |

All three: foot 88 mm (toe 62, heel 26), wheels Ø 12 × 4 mm on a 3 mm axle (HF0306 clutch + 2 × MR63ZZ in the
block), TPU toe pad 18 mm at 18°, PTFE heel skid touching with the wheels; switch-over 10.00° measured on the solids.
Checks pass (servo, joint directions, zero pose, switch-over, symmetry, build volume, hard stops, full interference
sweep), and after phase 1B also the battery region and mass / CoM vs phase 1: URDF written.
Fixed on the way: the concept override first let the wheel width (4 mm) replace the foot width (44 mm), which made
every margin ≈ 0.5 mm; and the wheel block under the ankle (fw4, fw9) collided with the shank keel until the keel
sweep was carved from it.
| `analysis/phase1b.py`, `config/gait.yaml` standing, `robot.yaml` `battery_rail.travel_by_variant`, `checks.py` | phase 1B for fw* (2026-10-30) |

## Frozen (2026-10-31)

train/v8 (v7 control architecture, RL) compared the three feet: all stand in every test, stability fw4 > fw9 > fw14
(train/v8 README). The user then judged none acceptable: **the heel skid touches the floor while sliding**, whereas
in a real moonwalk the heel stays off the floor and both feet touch only with the forefoot / toes. A scratch sweep
(heel 1.5 mm clear, 4-s static criterion) found that forefoot-only contact passes only with the wheels at most about
+9 mm (strictly) or +14–19 mm (ankle range relaxed). The user chose (2026-10-31): open cad/v3, **wheels only**, heel
never touching, and replace the slow-gait static criterion by **dynamic stability of the fast gait**.
