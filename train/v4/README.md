# train/v4 — pelvis that keeps moving backward (wheel foot)

- **Parent:** v3 (frozen 2026-10-09 at commit c5ec4da). Copied from v3 without `runs/`.
- **Purpose (user request 2026-10-09):** like a human moonwalk, the pelvis should keep moving backward without any
  phase where it stops (or moves forward). v3 still planned a non-monotone pelvis (the phase-1 keyframes, optimised
  for static margin only: 22.6 → 19.4 → 1.1 → −1.6 → (3.3) → 2.6 mm relative to the support foot).
- **Change:** a constant-speed pelvis — on the straight line `y = p0 − step_length · tc / cycle_time` in world
  coordinates, p0 = 16.0 mm relative to the support foot at `slide_start`, i.e. 10 mm/s backward at a 4 s cycle.
  Everything else = v3 default (timing O4, flat-foot pitch loop). Wheel foot only, rule-based.
- **gait.yaml not edited.** The constant-speed pelvis is a v4 controller option (`--pelvis constant
  --pelvis-start 16`, default); `--pelvis keyframes` reproduces v3. The phase-1 keyframes stay the source of truth
  in `config/`.

## Static feasibility (checked before simulating)

`cad/analysis` (`GaitModel`, used read-only, 2026-10-09) with the O4 keyframe times and the pelvis on the
constant-speed line, 120 samples per cycle:

| Pelvis | Min margin fore-aft / lateral | Worst static torque p99 hip / knee / ankle |
|---|---|---|
| phase-1 keyframes (v3) | 13.7 / 14.0 mm | 0.050 / 0.057 / 0.071 N·m |
| constant speed, p0 = 22.6 (same start) | 13.0 / 10.8 mm | 0.044 / 0.056 / 0.073 N·m |
| **constant speed, p0 = 16.0 (best of a 0.5 mm grid)** | **14.1 / 13.8 mm** | 0.050 / 0.065 / 0.061 N·m |

The overlap of O4 (slide lead, the new support's toe rise) is not in that model; simulation is its check.
Offline plan check (v4 FSM): pelvis world velocity −10.00 mm/s everywhere (v3 plan: −32.5 … +18.5 mm/s); joints in
range (hip 1.3–16.3°, knee 15.6–31.5°, ankle −4.5–22.6°); start-up hands over without a jump (≤ 1.2° per step).

## Results (2026-10-09)

All: Isaac Sim PhysX dt 1 ms, control 100 Hz, no harness, no viewer, servo model, zoned friction, wheel foot, 4 s
cycle, timing O4, 60 s, 1 env. "v3 pelvis" = v4 code with `--pelvis keyframes` (= v3).

### Smoothness, fixed latency 5 / 10 ms (`tools/smoothness.py`)

| Metric | v3 pelvis | **v4 constant pelvis** |
|---|---|---|
| Pelvis backward-speed CoV (lower = steadier) | 2.33 / 2.26 | **1.16 / 1.01** |
| Time pelvis moves forward (> 2 mm/s) | 28.7 / 29.1 % | **13.5 / 14.3 %** |
| Time pelvis not moving back ≥ 2 mm/s | 33.7 / 32.4 % | **16.6 / 17.1 %** |
| Slide pause ratio (1 = no pause) | 0.42 / 0.43 | **0.94 / 0.92** |
| Slide speed CoV | 0.33 / 0.34 | **0.19 / 0.19** |
| Pelvis pitch rate RMS | 9.8 / 9.3°/s | **7.8 / 7.2°/s** |
| Foot roll swing per half | 0.72 / 0.52° | 0.41 / 0.47° |
| Margin min fore-aft / lateral (steady) | 10.2 / 12.0, 11.0 / 13.4 mm | 5.8 / 15.3, 4.7 / 13.1 mm |
| Margin p5 fore-aft / lateral | 11.2 / 13.6, 12.0 / 13.8 mm | 12.4 / 16.0, 12.7 / 16.0 mm |
| Time with a margin < 10 mm | 0 / 0 % | 0.04 / 0.04 % |

Runs: `wheel_20261009-140027_kf_lat5`, `-140613_kf_lat10`, `-135735_const_lat5`, `-140320_const_lat10`.

**Why the measured pelvis still moves forward 14 % of the time although the plan never does** (folded acceptance
run): it happens only around the role swap (half-cycle time 1.4–1.6 s, 1.8–2.0 s and just after), when (1) the
body pitches forward about the new support's toe as the weight moves onto it (pitch rate −8 … −18°/s; 1° of pitch
moves the hip ~3 mm) and (2) the old support, going flat, rolls back fast (up to −116 mm/s) because the slide lead
lets it roll while it still carries weight. The CoM itself barely moves forward (≤ +6 mm/s, only at 1.9 s). The
same instant gives the rare fore-aft margin dips (worst cycles ~5 mm at 1.9 s / 3.9 s; median ≥ 12 mm).

### Acceptance (`wheel_20261009-140905_accept`, latency 5–10 ms random)

| Criterion | v3 | v4 | Pass (v4) |
|---|---|---|---|
| Stand 60 s | yes | yes | ✔ |
| Slide per cycle (target 40 mm) | 49.7 mm | 49.2 mm | ✔ (> 90 %; overshoot) |
| L/R slide asymmetry | 0.3 % | 0.2 % | ✔ |
| Support slip during the slide | 0.99 mm | 0.87 mm fwd / 0.19 back | ✔ |
| Tracking error max / p99 | 4.43 / 2.74° | 4.70 / 2.89° | ✔ |
| Torque p99 max | 0.115 N·m | 0.091 N·m (ankle) | ✔ |
| Speed p99 max | 180°/s | 173°/s | ✔ |
| Static margin, steady state: min / p1 / time < 10 mm | 10.9 mm / — / 0 % | 4.9 mm / 12.2 mm / 0.13 % | ✘ (min) |
| Robustness, 64 envs randomized, 60 s | 64/64 | **64/64**, 602–769 mm | ✔ |
| Vectorized vs single (4 nominal envs) | consistent | 661–696 vs 673 mm | consistent |
| Trajectory lateral end / per m | 7.3 mm / 10 mm/m | **3.7 mm / 5.5 mm/m** | — |

Cycle plots (version rule 7) in the run folder (`cycle_margin.png`, `cycle_angle.png`, `cycle_torque.png`,
`trajectory.png`). Video (rule 6): `runs/gait/wheel_20261009-141743_gif/walk_wheel.gif` (20 s, no fall).

## Open items

- Measured pelvis still not monotone (14 % forward) — swap-time body pitch and the fast roll-back of the old
  support. Candidates: start the slide only once the old support is unloaded (contact-force gate instead of a
  fixed 0.08 s lead), slower old-support drop, or a pitch-aware pelvis target.
- Static margin: rare fore-aft dips to ~5 mm at the swap end (0.13 % of the time) — same cause.
- Slide overshoot 49 mm per slide (target 40), as v3.
- Ankle loops use the IMU pelvis pitch (as v2/v3); PTFE foot not run.
