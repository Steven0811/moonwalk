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
| 1 — sizing / foot concept analysis | in progress |
| 2 — build123d model | not started (still v1's code) |

## What v2 changes (so far)

Nothing yet: the code and config are still identical to cad/v1.
