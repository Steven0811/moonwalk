# cad/v1 — first design: heel-side one-way wheels, toe-pad wedge (frozen)

- **Parent:** none. This is the whole `cad/` + `config/` tree as it was before cad/ was versioned (git c6abd0d
  "init commit"; config last changed in c6abd0d, cad/CLAUDE.md in 08c2087). Moved here unchanged on 2026-10-25,
  except the paths below.
- **Used by:** train/v1–v7 (all of them snapshot this robot.yaml / gait.yaml and the USD imported from
  `out/urdf/`; see each train version's VERSION.yaml `snapshot:`).
- **Why frozen (user, 2026-10-25):** after v7 the user found the gait does not look like a real moonwalk because
  of the foot and gait design itself: in a real moonwalk the sliding foot is **flat** and slides mainly on the
  **forefoot (toe side)**, while v1 slides on one-way wheels under the midfoot–heel. cad/v2 redesigns the foot and
  the gait from phase 1.

## Design (phase 1 + phase 2 passed 2026-10-01 / 2026-10-03)

| Item | Value |
|---|---|
| Leg | 180 mm (thigh 80, shank 72, ankle height 28) |
| Foot | toe 42 / heel 26 mm from the ankle, width 44 mm; stance width 56 mm |
| Toe pad | 15 mm, wedge face 18°, switch-over 10° plantarflexion; grips (TPU) |
| Sliding element | `wheel`: two one-way wheels Ø 12 mm on one axle at y = −18 mm (midfoot–heel), track 40 mm; `ptfe`: PTFE sole |
| Gait | 4-phase, step 40 mm, 4 s slow cycle; hip height 174.3 mm (wheel), knee 27° at the back of the slide |
| Mass | wheel 382.3 g, ptfe 374.4 g (`out/model_report.md`) |
| Static (phase 1, 4 s) | wheel: fore-aft / lateral margin 14.1 / 14.1 mm; ptfe 20.4 / 27.9 mm |

Full numbers: `out/sizing_report.md` (phase 1) and `out/model_report.md` (phase 2, all checks pass).

## Changes when moved into cad/v1 (2026-10-25)

Paths only; no behaviour change. Verified by rerunning both programs in the `cad` conda env: the sizing report and
the model report are identical except their timestamps and run times, the three URDFs and all link meshes are
byte-identical, `checks.py` passes, `tests/` 7 passed.

| File | Change |
|---|---|
| `params.py` | `CAD` = this folder, `OUT` = `CAD/out`, config read from `CAD/config/`; `ROOT` = repository root (vendor path in robot.yaml is relative to it) |
| `analysis/model.py`, `analysis/sizing_report.py` | config from `<version>/config/`, report to `<version>/out/` |
| `build.py` | analysis path from `CAD` |
| `config/` | moved from the top-level `config/` (unchanged) |

The vendor servo STEP stays shared and read-only at `cad/vendor/`.
