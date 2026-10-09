# train/v3 — longer slide, overlapped role swap (wheel foot)

- **Parent:** v2 (frozen 2026-10-09 at commit 1ec47d4). Copied from v2 without `runs/`.
- **Purpose (user request 2026-10-09):** the motion still looked jerky because half of every half cycle is spent on
  the role swap (`slide_end` → `transfer` → `raise` → `swap_end`, 1.0 s at a 4 s cycle). Asked: start the next
  slide right after the previous one — (1) overlap the swap with the slide, (2) give the slide more of the cycle.
  Not done here (needs the phase-1 static check in `cad/`): (3) a pelvis that moves monotonically backward.
- **Wheel foot only, rule-based, no RL.** Controller = v2's (PCHIP world-frame interpolation, flat-foot pitch loop).
- **Snapshot unchanged** (keyframe *positions* — foot positions, foot states, pelvis y — are the phase-1 values;
  v3 only changes *when* they are reached, plus the overlap below).

## How to run (conda deactivated)

As v2 (`tools/run_gait.py`, `validate.py`, `measure_torque.py`, `smoothness.py`, `cycle_profile.py`,
`robustness.py`, `./watch.sh`), plus `--timing <preset>` (default **O4**; `--timing v2` reproduces v2 exactly:
692.6 mm in both v2's and v3's 5 ms runs).

## What v3 changes

`lib/timing.py` presets (fractions of the half cycle), applied by `lib/gait_fsm.py`:

| Preset | slide_mid | slide_end | transfer | raise | lead | Swap time (4 s cycle) | Idea |
|---|---|---|---|---|---|---|---|
| v2 | .25 | .50 | .70 | .85 | 0 | 1.0 s | v2 |
| T1 | .35 | .70 | .82 | .91 | 0 | 0.6 s | item 2 only |
| T2 | .40 | .80 | .89 | .945 | 0 | 0.4 s | item 2 only |
| O1 | .375 | .75 | .87 | dropped | 0.10 s | 0.5 s | items 1 + 2 |
| O2 | .40 | .80 | .90 | dropped | 0.10 s | 0.4 s | items 1 + 2 |
| O3 | .375 | .75 | .85 | .93, pelvis interpolated | 0.08 s | 0.5 s | items 1 + 2 |
| **O4 (default)** | .36 | .72 | .83 | .915, pelvis interpolated | 0.08 s | 0.56 s | O3, gentler |

- **lead** (overlap, item 1): the next slider's position knots come early, so it starts rolling back while it
  finishes going flat (planned: it moves only below 5° plantarflexion, well under the 10° at which its pad would
  touch). The new support grips from the switch angle on (its pad edge touches at 10°).
- **raise dropped** (O1/O2): old support goes switch → flat while the new one goes switch → toe at the same time.
  Measured: one short deep margin dip at that instant (only 2 wheels + 2 pad-edge points), min −1.7/−4.0 mm.
- **raise kept for the feet, not for the pelvis** (O3/O4): the new support reaches its full toe (whole pad down)
  before the old support drops below 10°, so a full pad is always under the robot; the pelvis is not taken to the
  `raise` value (+3.3 mm forward), which with compressed timing (T1/T2) pitched and rocked the robot.
- Foot-state combinations of the overlap were never checked by the phase-1 static analysis; the simulated margin
  is their only check.
- Tools read the keyframe timing and lead from the trace (`kf_names`, `kf_t`, `slide_lead`); `smoothness.py` adds
  whole-body continuity: pelvis backward-speed coefficient of variation, time the pelvis moves forward.

## Results (2026-10-09)

All: Isaac Sim PhysX dt 1 ms, control 100 Hz, no harness, no viewer, servo model, zoned friction, wheel foot, 4 s
cycle, 60 s, 1 env. Run folders under `runs/` (not in git).

### Timing sweep, fixed servo latency 5 / 10 ms (`tools/smoothness.py`)

| Metric | v2 timing | T1 | T2 | O1 | O2 | O3 | **O4** (random 5–10 ms / 10 ms) |
|---|---|---|---|---|---|---|---|
| Pelvis backward-speed CoV (lower = steadier) | 2.83 / 2.79 | 2.54 / 2.48 | 2.10 / 2.00 | 1.84 / 1.88 | 1.80 / 1.87 | 2.19 / 2.16 | 2.30 / 2.26 |
| Time pelvis moves forward | 38 / 38 % | 33 / 33 % | 28 / 25 % | 26 / 27 % | 25 / 25 % | 27 / 28 % | 29 / 29 % |
| Pelvis pitch rate RMS | 9.3 / 9.6°/s | 12.0 / 11.5 | 12.3 / 12.4 | 5.8 / 6.1 | 7.0 / 7.4 | 9.5 / 9.0 | 9.6 / 9.3 |
| Foot roll swing per half | 0.90 / 1.09° | 1.69 / 1.58 | 1.93 / 1.48 | 0.90 / 1.05 | 0.95 / 1.20 | 0.36 / 0.41 | 0.53 / 0.52 |
| Margin min, steady state (fore-aft / lateral) | 2.8 / 4.8, 4.1 / 7.0 mm | 3.2 / 2.6, 3.2 / 5.9 | −0.9 / −1.7, −1.5 / −2.6 | 0.5 / 0.9, −1.7 / −4.0 | 1.3 / 2.3, −2.2 / −5.6 | 10.7 / 13.4, 1.3 / 2.5 | **10.9 / 12.9, 11.0 / 13.4** |
| Time with a margin < 10 mm | 2.7 / 4.8 % | 11.5 / 8.1 | 10.3 / 6.5 | 5.1 / 4.0 | 4.4 / 4.2 | 0 / 2.1 | **0 / 0 %** |
| Fewer than 4 contacts | 0.36 / 0.04 % | 6.0 / 4.5 | 6.7 / 2.4 | 0.37 / 2.4 | 0.69 / 2.4 | 0 / 0 | 0 / 0 % |
| Tracking ripple, knee | 0.08 / 0.07° | 0.12 / 0.14 | 0.26 / 0.30 | 0.08 / 0.09 | 0.11 / 0.13 | 0.16 / 0.18 | 0.14 / 0.15° |

(First O4 column = the acceptance run, random latency; O3 columns = 5 ms / 10 ms.) T1/T2 (only compressing the
swap) are worse than v2 on rocking, pitch and margin. O1 is the smoothest body motion (pitch rate −37 %) but has a
deep margin dip at the overlap. O3/O4 keep a full pad down and are the most stable; O4 adds gentler transitions.

### Acceptance, O4 (`wheel_20261009-125051_O4_rand`, latency 5–10 ms random)

| Criterion | v2 | v3 (O4) | Pass |
|---|---|---|---|
| Stand 60 s | yes | yes | ✔ |
| Slide per cycle (target 40 mm) | 39.6 mm | 49.7 mm | ✔ (> 90 %) — overshoot, see below |
| L/R slide asymmetry | 1.2 % | 0.3 % | ✔ |
| Support slip during the slide | 1.30 mm | 0.99 fwd / 0.32 back | ✔ |
| Tracking error max / p99 | 3.95 / 2.66° | 4.43 / 2.74° (5.12° at fixed 10 ms) | ✔ (marginal) |
| Torque RMS / p99 max | 0.042 / 0.107 N·m | 0.044 / 0.115 N·m, no saturation | ✔ |
| Speed p99 max | 128°/s | 180°/s (ankle) | ✔ |
| **Static margin, steady state (gait halves ≥ 2)** | min 3.0 / 5.2 mm | **min 10.9 / 12.9 mm, never < 10 mm** | **✔** |
| Static margin incl. the first gait half after start-up | — | min 8.7 / 8.8 mm, at t = 2.15–2.41 s only | ✘ (start-up) |
| Robustness, 64 envs randomized, 60 s | 64/64 | **64/64**, 625–787 mm backward | ✔ |
| Vectorized vs single (4 nominal envs) | consistent | 740–743 vs 742 mm (single env) | consistent |
| Trajectory: lateral end / per m backward | +27.0 mm / 38 mm/m | +7.3 mm / 10 mm/m (heading drift 0.56°) | — |

**First version whose steady-state gait meets the static-margin criterion.** The remaining < 10 mm values are in
the first half cycle after the start-up ramp (8.7 mm).

Cycle plots (version rule 7) in the run folder: `cycle_margin.png`, `cycle_angle.png`, `cycle_torque.png`,
`trajectory.png`. Video (rule 6): `runs/gait/wheel_20261009-130252_gif_O4/walk_wheel.gif` (20 s, headless side view, no fall).

## Open items

- **Slide overshoot:** 49.7 mm per slide (target 40). The newly flat foot starts rolling back while it still
  carries load (lead), and the loaded flat foot rolls back further (one-way wheel free backward). The robot moves
  25 % faster backward than planned; legs absorb it because targets are hip-relative. Measure with `cad/`-side
  rolling resistance once known.
- Tracking error 5.12° at a fixed 10 ms latency (limit 5°): the quicker toe rise drives the ankle harder.
- Start-up: margin 8.7 mm in the first half after the ramp.
- Pelvis still moves forward ~29 % of the time (was 38 %): the phase-1 pelvis keyframes are not monotone. Item (3)
  needs a phase-1 re-run with a monotone pelvis constraint (`cad/`).
- Pelvis pitch rate unchanged from v2 (9.3–9.6°/s); O1 pitches least (6°/s) but its margin dips below 0.
- Ankle loops use the IMU pelvis pitch (as v2); PTFE foot not run.
