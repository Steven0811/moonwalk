# train/v2 — smoother rule-based moonwalk (wheel foot)

- **Parent:** v1 (frozen 2026-10-08 at commit 08c2087). Copied from v1 without `runs/`.
- **Purpose (user request 2026-10-08):** on top of v1, make the wheel-foot motion smoother: less pause during the
  slide, less rocking at the role swap, less overall jitter. **Wheel foot only**; the PTFE foot was not re-run in v2.
- **Still rule-based, no reinforcement learning** (hard rule 7: v1 does not pass the static-margin criterion, so the
  structural causes were looked for first).
- **Snapshot:** unchanged from v1 (`snapshot/robot.yaml`, `snapshot/gait.yaml`, same USD). The keyframes are the
  phase-1 ones; v2 only changes how they are interpolated and how the ankles are commanded.

## Runtime

Isaac Lab 3.0.0 on Isaac Sim 6.1.0-rc.26, backend **Isaac Sim PhysX**, dt 1 ms, control 100 Hz (decimation 10),
`use_newton_actuators=False` (as v1). No extra packages installed into Isaac Sim's Python.

## How to run (conda deactivated)

```
I=~/Desktop/IsaacLab/isaaclab.sh; E="env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_SHLVL -u VIRTUAL_ENV -u PYTHONPATH"
P=~/Desktop/IsaacLab/_isaac_sim/python.sh
$E $I -p tools/run_gait.py --variant wheel --seconds 60 [--latency-ms 5] [--gif]   # v2 controller
$E $I -p tools/run_gait.py --variant wheel --seconds 60 --v1-baseline            # v1 behaviour, v2 code
$P tools/validate.py runs/gait/<run>          # acceptance table
$P tools/measure_torque.py runs/gait/<run>    # torque report
$P tools/smoothness.py runs/gait/<run> [<run> ...]   # smoothness metrics, side by side
$P tools/cycle_profile.py runs/gait/<run>     # version rule 7: cycle plots + trajectory (PNG, CSV, JSON in the run)
$E $I -p tools/robustness.py --variant wheel --envs 64 [--no-random]
./watch.sh run | gif | live [--v1-baseline]
```

## What v2 changes, and the measurement that motivated each

Diagnosis on v1's acceptance trace (`v1/runs/gait/wheel_20261004-031450_smooth`, 60 s, 1 env, random latency):

1. **Slide pause → world-frame PCHIP interpolation** (`lib/gait_fsm.py`). v1's smoothstep brings every channel to
   rest at every keyframe, including `slide_mid`: the planned slider speed is 0 halfway through each slide, and the
   measured slider speed there dropped to 40–52 % of its mean (slide pause ratio, table below). v2 expresses each channel per physical leg in world
   coordinates (flat position y_L, y_R, plantarflexion θ_L, θ_R, pelvis y) and interpolates through the keyframes of
   the neighbouring half cycles with a monotone cubic (PCHIP): velocity continuous, no overshoot, and a channel only
   stops where it has a plateau or turns around. Planned slider speed at `slide_mid`: 41.5 mm/s (v1: 0).
   - **Exception found while testing:** the foot's plantarflexion must still come to rest when it passes the switch
     angle (10°), where its rolling pivot jumps from the axle to the pad edge; without that the joint targets had a
     velocity jump of 109°/s in one control step (v1: 12°/s, v2 with the exception: 17°/s).
   - The keyframe values are hit exactly (checked offline: B_y and pelvis y at every keyframe equal gait.yaml).
   - **Start-up ramp:** the cycle clock eases in over 1 s after the start-up so the slider starts from rest (the cycle
     enters at `slide_mid`, where the PCHIP slider is moving). The trace logs the cycle clock `tc`; v2's tools fold on
     it.
2. **Role-swap rocking → flat-foot pitch loop** (`lib/controller.py`, ankle mode `flatloop`). In v1 the flat sliding
   foot drooped ~1.5° toe-down (it touches only on its axle line, so only the ankle servo holds its pitch: foot weight
   ahead of the axle, 0.7° ankle backlash, and the pelvis pitch that `hipknee` ignores). Its ankle sat 0.4 mm low, the
   sliding leg was effectively shorter, and the robot leaned 0.3–0.75° toward it: one wheel and one side of the toe pad
   lifted (only 3 contact points: polygon a triangle, margin < 0), and the lean flipped at every role swap. Measured:
   flat-foot pitch median −1.55°, ankle 27.57 mm vs 28.0 planned; foot roll swinging −1.55…+1.04°. The loop, active
   only while the desired plantarflexion is < 1° (faded out by 4°): ankle target = φ_des − ψ − (hip − knee) + I with
   the IMU pelvis pitch ψ and I integrating the measured foot-pitch error (k = 5/s, limit ±3°). The flat wheel foot
   pivots freely on its axle, so this does not close the ground-coupled positive feedback of v1's `full` mode. The
   integrators **hold** their value between stances (the droop repeats every stance; with decay instead, rocking
   was larger: < 4 contacts 1.36 % vs 0.36 %). Converged I ≈ 0.6°.
   - These loops use the IMU slowly to put the joints where the static plan wants them (servo sag / backlash
     compensation); they do not move the CoM away from the plan and are not a balance controller. The spec allows
     dynamic balance only for the sped-up gait — this is stated so the user can judge whether it counts.
3. **Jitter:** measured, not reduced (see results). High-frequency pelvis shake (> 5 Hz) is 0.1° roll / 0.2° pitch
   RMS in both v1 behaviour and v2; tracking-error ripple is 0.05–0.13°. The visible "shaking" is mostly the slow
   pelvis pitch swing at gait frequency (≈ −2.5…+1° per half cycle, pitch rate RMS 8.6–9.6°/s), which v2 did not fix.

Tried and rejected (all 60 s, 1 env, kept as options, off by default):
- **Toe-stance pelvis-pitch loop** (`--toe-loop`): integral of ψ into the toe-support ankle to cancel its sag
  (~−1.4° pelvis pitch during every slide). **Fell at 5.0 s** (run `wheel_20261008-165558_v2b`): the integral ran to
  its −3° limit, because the toe pad resists only one way — plantarflexing further rolls the foot onto the pad tip
  instead of pitching the pelvis back.
- **Low-pass on the measured feedback** (`--filt-s 0.03`, hip − knee and ψ): ankle target jerk −37 %, but the lag let
  hip/knee errors through and the rocking came back (< 4 contacts 7.4 % vs 0.36 %; run `wheel_20261008-170021_v2d`).
- **Low-pass on ψ only** (`--psi-filt-s 0.05`): pelvis pitch rate −7 %, but slide pause ratio 0.46–0.54 (vs 0.69–0.70)
  and foot roll swing 1.5° (vs 0.9–1.1°) (runs `*_v2psi_lat5`, `*_v2psi_lat10`).

## Results (2026-10-08)

All: Isaac Sim PhysX dt 1 ms, control 100 Hz, no harness, no viewer, servo model (backlash per robot.yaml, 0.088°
quantisation), zoned friction from robot.yaml, wheel foot, 4 s cycle, 60 s, 1 env, no randomization unless stated.
"v1 behaviour" = v2 code with `--v1-baseline` (smoothstep, hipknee, unfiltered): it reproduces v1 (691 mm backward
vs 700 mm in v1's own run). Run folders under `runs/` (not in git).

### Smoothness (`tools/smoothness.py`), fixed servo latency so the comparison is not run-to-run noise

| Metric | v1 behaviour, 5 ms | v1 behaviour, 10 ms | **v2, 5 ms** | **v2, 10 ms** |
|---|---|---|---|---|
| Slide pause ratio (min / mean slider speed, middle half of the slide; 1 = no pause) | 0.52 | 0.40 | **0.70** | **0.69** |
| Slide speed coefficient of variation | 0.48 | 0.50 | **0.28** | **0.26** |
| Foot roll RMS | 0.38° | 0.43° | **0.13°** | **0.15°** |
| Foot roll peak-to-peak per half cycle | 2.61° | 2.95° | **0.90°** | **1.09°** |
| Pelvis roll rate RMS | 4.1°/s | 4.6°/s | **2.2°/s** | **2.5°/s** |
| Pelvis pitch rate RMS | 8.5°/s | 8.8°/s | 9.3°/s | 9.6°/s |
| Pelvis shake RMS > 5 Hz, roll / pitch | 0.1° / 0.2° | 0.1° / 0.2° | 0.1° / 0.2° | 0.1° / 0.2° |
| Static margin min, fore-aft / lateral | −2.2 / −2.2 mm | −1.6 / −1.6 mm | **2.8 / 4.8 mm** | **4.1 / 7.0 mm** |
| Static margin p5, fore-aft / lateral | 2.2 / 4.3 mm | 1.1 / 2.0 mm | **11.0 / 13.2 mm** | **10.1 / 12.9 mm** |
| Time with a margin < 10 mm | 10.8 % | 14.8 % | **2.7 %** | **4.8 %** |
| Time with fewer than 4 contact points | 7.8 % | 11.1 % | **0.36 %** | **0.04 %** |
| Tracking ripple RMS hip / knee / ankle | 0.05 / 0.09 / 0.11° | 0.05 / 0.09 / 0.11° | 0.05 / 0.08 / 0.13° | 0.05 / 0.07 / 0.13° |
| Torque ripple RMS, ankle | 0.0055 N·m | 0.0055 N·m | 0.0062 N·m | 0.0063 N·m |

Runs: `wheel_20261008-170406_base_lat5`, `-170659_base_lat10`, `-170953_v2_lat5`, `-171248_v2_lat10`.

### Acceptance (`tools/validate.py`, `measure_torque.py`; run `wheel_20261008-172227_accept`, latency 5–10 ms random)

| Criterion | v1 (its own run) | v2 | Pass (v2) |
|---|---|---|---|
| Stand 60 s | yes | yes | ✔ |
| Slide per cycle (target 40 mm) | 40.7 mm | 39.6 mm | ✔ |
| L/R slide asymmetry | 2.1 % | 1.2 % | ✔ |
| Support slip during the slide | 0.99 mm | 1.30 mm back, 0 fwd | ✔ |
| Wrong foot-zone contact | 0.0 % | 0.0 % | ✔ |
| Tracking error max / p99 | 2.89° | 3.95° / 2.66° | ✔ (< 5°) |
| Torque RMS / p99 max | 0.041 / 0.117 N·m | 0.042 / 0.107 N·m, no saturation | ✔ |
| Speed p99 max | 94°/s | 128°/s (ankle) | ✔ (< 307°/s) |
| **Static margin min (p5), fore-aft / lateral** | −2.1 / −2.4 mm (1.7 / 3.0) | **3.0 / 5.2 mm (10.0 / 12.1)** | ✘ (≥ 10 mm) |
| Flat-foot roll-back at weight transfer | up to 13.7 mm | up to 14.6 mm (mean worst 9.2) | reported |
| Robustness, 64 envs randomized, 60 s | 64/64 | **64/64**, 624–734 mm backward | ✔ |
| Vectorized vs single (4 nominal envs) | 680–706 vs 700 mm | 688–704 vs 704 mm | consistent |

Version rule 7 plots of the acceptance run (in its run folder): `cycle_margin.png` (front / back / right / left),
`cycle_angle.png` and `cycle_torque.png` (all six motors), `trajectory.png`. Trajectory: 704 mm backward, the path
curves to the robot's right, ending 27.0 mm off the straight line (38 mm per m; constant yaw drift ≈ 2.1°). The
v1-behaviour run drifted the same way (24.2 mm over 691 mm), so it is not caused by v2's changes; not investigated.

Video (version rule 6): `runs/gait/wheel_20261008-173151_gif/walk_wheel.gif` (20 s, side view, headless).

## Open items

- Static margin still < 10 mm for 2.7–5 % of the time: a dip right after the start of the left-support half
  (front ≈ 4.6 mm at t ≈ 0.2 s) and at the end of the half (t ≈ 1.95 s). Only in the left-support half — the
  asymmetry is not explained yet (base_link CoM is 0.75 mm off-centre in x; not checked).
- Pelvis pitch swing at gait frequency (the remaining visible "shaking") is unchanged; a fix through the toe ankle
  does not work (see rejected). Candidates: re-time the pelvis keyframes (`transfer` −1.6 → `raise` +3.3 mm is a
  forward-and-back move), which changes gait.yaml and therefore needs the phase-1 static check (`cad/`).
- Yaw drift ≈ 2° over 60 s (both v1 behaviour and v2).
- Ankle loops use the IMU pelvis pitch; whether that is allowed for the slow version is the user's call.
- PTFE foot not re-run in v2.

## Bugs found in v1 (not fixed there; v1 is frozen)

- In `v1/tools/robustness.py` the ankle law was a separate copy of the one in
  `run_gait.py` (both hipknee, so v1's numbers are consistent). v2 uses one controller class for both.
- `v1/lib/gait_fsm.py` comment says linear interpolation rocked the robot onto foot edges; v1's own README (decision 9)
  measured the same margins for linear and smoothstep. The rocking is the lateral lean described above. Does not
  affect v1's results.
