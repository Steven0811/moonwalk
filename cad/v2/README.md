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
| 1 — step A: foot concept comparison | done 2026-10-25 (`out/concept_report.md`); **user to choose the direction** |
| 1 — step B: full sizing report for the chosen concept | not started |
| 2 — build123d model | not started (still v1's code; it builds the v1 feet) |

## What v2 changes (so far)

| File | Change |
|---|---|
| `analysis/kinematics.py` | `FootGeom` slider generalised: wheels or a flat patch anywhere along the foot (`slider`, `sole_rear`, `patch_rear`, `slide_extent`); v1 `wheel` / `ptfe` unchanged; `foot_geom` reads `geometry.foot.concepts` for `fwheel` / `fpad` / `sole` |
| `analysis/sizing_report.py` | side-view figure draws any slider (wheel or patch) |
| `analysis/concepts.py` | new: concept comparison → `out/concept_report.md` (+ figures in `out/analysis/`) |
| `analysis/animate_concepts.py` | new: kinematic animation of the analysed gait (best geometry per concept + v1) → `out/analysis/v2_concepts_gait.gif` (not in git) |
| `config/robot.yaml` | `geometry.foot.concepts` (common foot + the three sliders); `mass_estimate.foot_fwheel/fpad/sole` (estimates from the v1 feet) |
| `config/gait.yaml` | hip height and keyframes for `fwheel` / `fpad` (v1 wheel sequence) and `sole` (v1 PTFE sequence) |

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
