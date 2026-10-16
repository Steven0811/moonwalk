# train/v5 — RL residual policy on the rule-based moonwalk: pelvis never stops (wheel foot)

- **Parent:** v4 (frozen 2026-10-09 at commit 479fcaa). Copied from v4 without `runs/`.
- **History of this version.** First developed as a rule-based controller (2026-10-09: timing O4n + toe-support
  ankle sag feedforward −0.6°, section "Rule-based base controller" below). The user then asked (2026-10-10) to
  **redo v5 with reinforcement learning**, like `~/Desktop/bipedal`, with the goal that the pelvis keeps moving
  backward and the time it stops tends to 0. Per train/CLAUDE.md RL normally goes into a new version; here the
  user explicitly asked for v5 to be redone, so v5 = the RL version, and the rule-based v5 controller is its base
  (zero action = rule-based gait, reproduced bit-for-bit).
- **Result (60 s, 1 env, nominal, latency 5–10 ms):** pelvis stop time (< 2 mm/s) 8.1 % → **0 %**, moving forward
  6.5 % → **0 %**, slowest 1 % of the time still **+7.5 mm/s backward**, speed CoV 0.68 → **0.10**, pitch rate
  4.95 → 1.61°/s; every acceptance item passes. 64 randomized envs: 64/64 standing, stop time 17.3 % → 0.003 %.
- **Report:** separate Claude Docs report "Moonwalk Mini v5：強化學習讓骨盆持續後退"
  (https://claude.ai/code/artifact/67a2e455-3caa-4703-949a-2b442fb19903). The original technical report is unchanged.
- **Snapshot unchanged** (v1–v4). `gait.yaml` not edited. No packages installed (rsl-rl-lib 5.5.1 and TensorBoard
  were already in Isaac Sim's Python).

## How to run (conda deactivated)

```
E="env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_SHLVL -u VIRTUAL_ENV -u PYTHONPATH"; I=~/Desktop/IsaacLab/isaaclab.sh
$E $I -p tools/train_rl.py --reward-check --envs 1024          # hard rule 10: per-term means, zero vs random policy
$E $I -p tools/train_rl.py --envs 4096 --iterations 1500       # -> runs/rl/<stamp>/ (model_*.pt, TensorBoard, config.json)
$E $I -p tools/train_rl.py --resume <ckpt> --iterations 200 --w-margin 5 --reset-std 0.05 [--gate 3.9 4.9]
$E $I -p tools/play_rl.py --checkpoint <ckpt> [--latency-ms 10] [--gif]   # 60 s trace in run_gait.py format
$E $I -p tools/play_rl.py --zero-policy                         # the rule-based v5 through the same env
$E $I -p tools/play_rl.py --checkpoint <ckpt> --envs 64 --random  # robustness (standing, stop %, margins)
python tools/validate.py | measure_torque.py | smoothness.py | cycle_profile.py <run>   # unchanged tools
python tools/rl_report_data.py OUT --run rl=<run> --run rule=<run> --events runs/rl/<train run>
```

`play_rl.py` reads the residual gate from the checkpoint's `config.json`. Final policy:
`runs/rl/20261010-040257_r3_ft_gate/model_1598.pt` (runs/ is not in git).

## RL design

| Item | Choice |
|---|---|
| Action | 6 joint-target residuals in [−1, 1] × 4°, added to the v5 rule-based targets, clipped to joint limits; gate ramps the residual in (final: 3.9–4.9 s of gait time, i.e. after the first role swap) |
| Clock | `lib/ref_table.py`: GaitFSM reference precomputed per 10 ms tick; each env has its own tick and a random standing hold of 0–4 s per reset (envs spread over the cycle) |
| Base controller | `lib/vec_controller.py` (vectorized v5 rule-based); zero policy = `run_gait.py` v5 (targets differ < 2e-6°, base identical, 726.3 mm both) |
| Actor obs (35) | clock sin/cos + start-up progress, joint pos (noise 0.05°), joint vel ×0.1 (noise 1°/s), rule-based targets, previous action, projected gravity, gyro, flat-loop integrators |
| Critic obs (51) | actor obs + pelvis world velocity, filtered backward speed, lateral offset, yaw, foot / wheel normal forces, 4 static margins, servo latency, backlash |
| Reward | track exp(−((v−10)/8)²) ×1; stall −3·max(0, 4−v)/10; pitch rate −0.3·min((ω/10°/s)², 5); margin −1·max(0, 12−m)/5 (final fine-tune ×5); toe-pad slip −0.5; action −0.1; rate −0.5; torque −0.05; lateral −0.3; alive +0.5; fall −50. v = pelvis backward speed mm/s, EMA 0.05 s; speed/margin/slip terms only from 0.5 s after start-up |
| Static margin | `lib/margin_vec.py`, hull-free vectorized version of lib/contact.py (≤ 0.0002 mm from validate.py's numpy version) |
| PPO | rsl-rl-lib 5.5.1, 4096 envs × 32 steps, 5 epochs × 4 minibatches, lr 3e-4 adaptive (KL 0.01), γ 0.99, λ 0.95, clip 0.2, entropy 0.002; actor 256-128-64 ELU (output layer zeroed at start), critic 512-256-128, obs normalization, init std 0.25 |
| Randomization (training) | friction ±30 %, mass ±15 %, electronics ±50 % / ±1 cm, latency 0–15 ms, backlash 0–1°, rolling resistance ±50 %, observation noise |

Training: `runs/rl/20261010-010315_r1` 1500 iterations (98.6 min, RTX 5080). Stop time in training fell from ~33 %
to 0.01 % by iteration 150. Checkpoints compared on 64 randomized envs + nominal runs; model_1200 had the lowest
CoV (0.099). It dipped to a 6.3 mm margin (once, ~0.07 s on one foot) at the **first** role swap after start-up, so
two fine-tunes followed: `r2_ft_margin` (200 it., margin weight ×5, std reset 0.05: first-cycle margin 3.7 / 8.4 mm,
not enough) and `r3_ft_gate` (200 it., residual gate moved to 3.9–4.9 s so the first swap is rule-based: 12.7 /
12.5 mm). Final = r3 model_1598, 1600 iterations in total.

## Acceptance (`wheel_20261010-042311_final_accept`)

1 env, 60 s, no harness, no viewer, Isaac Sim PhysX dt 1 ms, control 100 Hz, servo model, zoned friction, wheel foot,
4 s cycle, nominal parameters, latency 5–10 ms random per reset (drew 10 ms: bit-identical to the fixed-10 ms run).
Rule-based comparison = `wheel_20261010-031548_zero_accept` (same env, zero action).

| Criterion | Rule-based v5 | RL v5 | Pass |
|---|---|---|---|
| Stand 60 s | yes | yes | ✔ |
| Slide per cycle (target 40) | 44.2 mm | 38.9 mm | ✔ |
| L/R slide asymmetry | 0.2 % | 1.2 % | ✔ |
| Static margin min incl. first cycle (fa / lat) | 12.3 / 15.3 mm | 12.7 / 12.2 mm | ✔ |
| Tracking error max / p99 | — | 3.79 / 3.09° | ✔ |
| Torque RMS / p99 max, saturated | — | 0.043 / 0.077 N·m, 0 % | ✔ |
| Speed p99 max | — | 142°/s | ✔ |
| Support slip fwd / back | 0.19 / 0.67 mm | 0.19 / 0.15 mm | ✔ |
| Pelvis stop (< 2 mm/s) / forward (< −2 mm/s) | 8.1 / 6.5 % | **0 / 0 %** | ✔ (goal) |
| Pelvis speed CoV, p1 | 0.68, −14.0 mm/s | **0.10, +7.5 mm/s** | |
| Pitch / roll rate RMS | 4.95 / 2.26°/s | 1.61 / 1.29°/s | |
| Quasi-static torque p99 hip / knee / ankle | 0.068 / 0.070 / 0.066 N·m | 0.047 / 0.049 / 0.069 N·m | |
| Trajectory lateral end / per m | 7.4 mm / 10.1 mm/m | 10.5 mm / 17.4 mm/m | — (worse) |

Latency fixed 5 ms: RL CoV 0.116, stop 0 %, forward 0 %, p1 +8.1 mm/s (rule-based 0.84 / 12.2 % / 7.9 %).

Robustness, 64 envs randomized (seed 0), 60 s: RL 64/64 standing, backward 580–642 mm, stop 0.003 % mean
(worst env 0.13 %), forward 0 %, steady margin min median 11.7 / worst 6.1 mm, first cycle 11.2 / 4.2 mm.
Rule-based in the same envs: 64/64, stop 17.3 % (27.5 %), forward 12.3 % (20.3 %), margin 9.8 / 3.5 mm.
Vectorized vs single (4 nominal envs): 604–607 mm, margin 12.2 mm vs single 606 mm, 12.2 mm — consistent.

Cycle plots (version rule 7) in the run folder and in the report (margins 4 directions, quasi-static torque and
angle of the 6 motors, trajectory, pelvis V-t). Video (rule 6): `runs/gait/wheel_20261010-043957_final_gif/walk_wheel.gif`.

## Open items (RL)

- Simulation only; the residual compensates the simulated servo (Kp 4 N·m/rad estimate, not randomized). Re-train
  after bench identification of Kp / backlash.
- Lateral drift 17.4 mm/m (rule-based 10.1); no hip roll / yaw to correct it.
- First half cycle after start-up is rule-based (gate), so the pelvis can still pause there.
- Randomized worst-case margin 4–6 mm in a few envs (rule-based 3.5 mm).
- Mean speed still 10 mm/s; PTFE foot not trained.

---

# Rule-based base controller (v5 rule-based, 2026-10-09)


- **Parent:** v4 (frozen 2026-10-09 at commit 479fcaa). Copied from v4 without `runs/`.
- **Purpose (user request 2026-10-09):** the moonwalk of `~/Desktop/bipedal` (`./watch.sh`) looks smoother — its
  pelvis practically never stops while moving back. Analyse that gait, combine what transfers with this robot's CAD
  and part parameters, and get a smoother gait; explain the main causes of the difference.
- **Result:** v5 default = v4 + **timing O4n** (O4 without the 0.08 s slide lead) + **−0.6° sag feedforward on the
  ankle of the toe-raised support foot**. At the same conditions as v4 (10 ms latency): time the pelvis moves
  forward 14.3 → **6.4 %**, backward-speed CoV 1.01 → **0.64**, pelvis pitch rate RMS 7.2 → **4.4°/s**, static margin
  min 4.7 → **12.2 mm** (first version that passes the margin criterion with no exception), slide 49 → 44 mm.
- **Snapshot unchanged** (v1–v4). `gait.yaml` not edited: everything is a v5 controller / tool option.

## How to run (conda deactivated)

As v4 (`tools/run_gait.py`, `validate.py`, `measure_torque.py`, `smoothness.py`, `cycle_profile.py`,
`robustness.py`, `./watch.sh`). New options (defaults = v5):

| Option | Default | Meaning |
|---|---|---|
| `--timing` | **O4n** | O4 keyframe times without the slide lead (`O4` = v3/v4; `v2p` = v2 times, no raise pelvis) |
| `--step-mm` | **40** | step length per cycle; pelvis start from `lib/stepping.py` (40 → 16.0, 50 → 20.0, 60 → 23.5 mm) |
| `--sag-ff-deg` | **−0.6** | offset on the toe-support ankle target, weight ramps over plantarflexion `--load-deg 10 14` |
| `--pitch-kd` | 0 | toe-support ankle += kd · pelvis pitch rate (failed, see below) |
| `--preview-ms` | 0 | command the plan this far ahead (no effect, see below) |
| `--ilc-gain` | 0 | iterative learning compensation of the tracking error per cycle bin (worse, see below) |

`--timing O4 --sag-ff-deg 0` reproduces v4 exactly (same step 40, pelvis start 16).

## 1. The bipedal gait (`~/Desktop/bipedal`, read-only)

`./watch.sh` there plays the PPO v2 policy (`ppo/runs/ppo_v2/best.pt`, env `ppo/versions/v2`). Traced headless for
30 s (no render) with its own code:

| Quantity | bipedal PPO v2 | moonwalk v4 (acceptance) |
|---|---|---|
| Robot | 15 kg, legs 0.55 m, hip roll, ideal torque / impedance joints | 0.38 kg, legs 0.18 m, no hip roll, HD-1910 position servos (Kp 4 N·m/rad, 5–10 ms latency, 0.5–0.7° backlash) |
| Cycle / step | 1.6 s / 12 cm | 4 s / 4 cm |
| Pelvis backward speed mean | 139.3 mm/s | 11.45 mm/s |
| Pelvis speed std | 14.0 mm/s | 12.3 mm/s |
| CoV (std / mean) | 0.10 | 1.08 |
| Time pelvis moves forward | 0 % (p1 speed +115 mm/s) | 14.4 % |
| Pelvis pitch / roll rate RMS | 9.2 / 9.3°/s | 7.5 / 2.1°/s |
| Joint speed p99 | ~30°/s (smoothness penalties) | 173°/s (ankle, at the swap) |
| Feet sliding > 20 mm/s | 92–97 % of the time, **both feet, the toe "support" also slides 25–75 mm/s** | support slip < 1 mm per slide |
| Speed / leg length | 0.25 /s | 0.064 /s |
| Cycle / pendulum time constant √(h/g) | ~6.8 | ~36 |

**Main causes of the smoothness difference** (in order of weight):

1. **Speed ratio, not a smaller disturbance.** The absolute fluctuation is the same (std 14 vs 12 mm/s); bipedal's
   mean is 12× higher, so a ±14 mm/s disturbance never reverses the motion. Ours plans 10 mm/s — the same size as
   the disturbance — so every disturbance shows as a stop or a step forward.
2. **Body pitch at the role swap (the direct cause here).** Pelvis velocity decomposition (v5 O4n, 10 ms, while the
   pelvis moves forward): whole-robot pitch −30 mm/s, joints +18, support foot +3.7. When the weight lands on the new
   toe-support foot its ankle sags ~1.5° (holding torque / Kp ≈ 0.045 / 4 rad ≈ 0.65° plus up to 0.7° backlash),
   the foot is held by the ground, so the whole robot pitches forward 1.5–2° within 0.2 s; at a ~170 mm lever that is
   5 mm forward. Staying monotone at 10 mm/s needs a pitch rate below ~3.4°/s.
3. **Actuators.** Bipedal's joints are ideal torque sources with impedance control and no backlash; ours are compliant
   position servos with latency and backlash, so load changes become angle errors (item 2).
4. **Momentum.** 15 kg at 139 mm/s and a cycle of ~7 pendulum time constants carry through the swap; our robot is
   quasi-static (cycle ~36 time constants), nothing carries it.
5. **Rules it does not follow.** Its toe foot slides too (both feet move most of the time) and joint speed is limited
   to ~30°/s; ours keeps the support foot still (moonwalk illusion, hard rule) and swaps in 0.5 s at up to ~170°/s.
   Copying its speed is not possible with this robot: the static check limits the step (below) and faster cycles
   tipped the robot.

## 2. What was tried (60 s, 1 env, no harness, no viewer, PhysX dt 1 ms, control 100 Hz, wheel foot, latency 10 ms fixed)

Static check first (`cad/analysis` `GaitModel`, read-only, O4 times, constant pelvis, 0.5 mm grid, 120 samples):
step 40 → p0 16.0, margin 14.1 / 13.8 mm; 50 → 20.0, 13.3 / 13.2 mm (knee min 12.8°); 60 → 23.5, 11.9 / 12.9 mm
(knee min 6.9°; out of reach in the v5 FSM: 151.4 mm needed); 70 infeasible.

| Config | Back mean mm/s | CoV | Fwd % | Not back % | Pitch rate °/s | Margin min fa / lat mm | Note |
|---|---|---|---|---|---|---|---|
| v4 equivalent (O4, step 40, cycle 4) | 11.7 | 1.01 | 14.3 | 17.1 | 7.2 | 4.7 / 13.1 | slide 49.9 mm |
| step 50, cycle 4 | 14.7 | 1.15 | 19.6 | 24.5 | 8.9 | 11.2 / 13.6 | faster = larger swap disturbance |
| step 50, cycle 3 | 19.3 | 1.22 | 14.5 | — | 14.2 | 0.4 / 1.2 | rocking 1.8°, < 4 contacts 6 % |
| step 40, cycle 3 | 16.0 | 1.05 | 14.4 | — | 11.0 | −2.7 / −4.8 | ✘ |
| O4n (no slide lead) | 11.7 | 1.03 | 13.1 | 16.3 | 7.5 | 4.9 / 13.4 | slide 43.8 mm (closer to 40) |
| v2p (v2 times, p0 13.5) | 11.1 | 1.16 | 13.3 | 22.4 | 6.0 | 8.9 / 4.5 | |
| O4n + preview 15 / 30 ms | — | — | 13.2 / 13.1 | — | — | 12.1 / 15.2 (15 ms) | no effect on the forward motion |
| O4n + ILC 0.05 / 0.15 | — | 1.40 / 1.69 | 13.1 / 17 | — | — | −5.6 / −9.8 (fa) | worse |
| O4n + pitch kd 0.2 / 0.5 s | 9.0 / 7.3 | 1.93 / 2.68 | 25 / 31 | 35 / 42 | 22 / 24 | < 0 | ankle oscillation (jerk ×20) |
| O4n + pitch kd 0.01 s | 11.8 | 0.84 | 11.6 | 15.3 | 6.7 | 4.7 / 13.2 | small gain: small effect |
| O4n + sag ff −1.2° | 12.4 | 1.16 | 18.1 | 22.2 | 5.2 | 10.6 / 15.2 | over-compensates: body tilts back 2.4° then returns |
| O4n + sag ff −0.8° | 12.3 | 0.76 | 6.8 | 11.7 | 4.3 | 12.2 / 15.2 | |
| **O4n + sag ff −0.6° (v5)** | **12.3** | **0.64** | **6.4** | **7.8** | **4.4** | **12.2 / 15.2** | |
| O4n + sag ff −0.4° | 12.4 | 0.68 | 6.1 | 7.5 | 5.3 | 12.2 / 15.2 | |
| O4n + sag −0.6° + kd 0.03 s | 12.2 | 0.64 | 7.2 | 8.7 | 3.9 | 12.4 / 15.3 | no gain over sag alone |
| O4 (with lead) + sag −0.6° | 12.3 | 0.65 | 7.1 | 8.8 | 4.3 | 12.3 / 15.2 | |
| step 50 + sag −0.6° | 15.0 | 1.17 | 18.1 | 24.6 | 8.4 | 7.3 / 13.1 | ✘ margin |
| sag −0.6°, load window 10–18° / 12–16° | 12.4 | 0.70 / 0.67 | 6.0 / 6.5 | 7.2 / 7.7 | 5.3 / 4.9 | 11.9 / 12.3 (fa) | window barely matters |

At 5 ms latency: O4n 13.9 % forward, CoV 1.22 → with sag −0.6°: 7.9 %, 0.84, pitch rate 8.0 → 5.6°/s, margin min
10.3 / 15.3 mm. The −0.4 … −0.8° range works at both latencies; −0.6° is in the middle.

**Why the sag feedforward works and the others do not.** The forward motion is a body pitch caused by the support
ankle's compliance at a known instant, the same every swap. Preview shifts the command in time but the sag is a
load-dependent *offset*, not a lag. ILC learns from the tracking error of all joints including the ones the flat-foot
loop already corrects, and its per-bin corrections fought the ankle loops. Pitch-rate damping through the toe ankle
closes a loop through the ground contact with 10 ms latency + servo lag; any gain large enough to matter made the
ankle oscillate. The feedforward is open loop and bounded (−0.6° only while that foot is past the switch angle), so
it cannot wind up like v2's toe integrator. **It is a compensation of the simulated servo stiffness (Kp 4 N·m/rad)
and backlash: on the real robot it must be re-tuned after the bench identification of Kp and backlash.**

**Where the remaining 6 % forward is:** at half-cycle time 1.5 s (just after `slide_end`, the old support starts to
lower its heel and the robot pitches forward ~0.6° in 0.1 s; −13 mm/s median) and briefly at 1.9–0.0 s.

## 3. Acceptance (`wheel_20261009-231228_accept`)

Conditions: 1 env, no harness, no viewer, Isaac Sim PhysX dt 1 ms, control 100 Hz, servo model, zoned friction, wheel
foot, 4 s cycle, 60 s, v5 defaults. Latency "5–10 ms random per reset": with the fixed seed the draw was 10 ms — the
trace is bit-identical to the fixed-10 ms run `wheel_20261009-223512_sag06`.

| Criterion | v4 | v5 | Pass (v5) |
|---|---|---|---|
| Stand 60 s | yes | yes | ✔ |
| Slide per cycle (target 40 mm) | 49.2 mm | **44.2 mm** (43.7–44.5) | ✔ |
| L/R slide asymmetry | 0.2 % | 0.1 % | ✔ |
| Support slip per slide | 0.87 fwd / 0.19 back mm | 0.41 / 0.35 mm | ✔ |
| Tracking error max / p99 | 4.70 / 2.89° | 4.67 / 3.09° | ✔ |
| Torque p99 max / RMS max | 0.091 / — N·m | 0.075 (hip) / 0.036 N·m (ankle), 0 % saturated | ✔ |
| Toe-support ankle mean holding torque | — | −0.045 N·m (21 % of rated) | ✔ |
| Speed p99 max | 173°/s | 164°/s | ✔ |
| **Static margin, steady state** | min 4.9 / 13.6 mm ✘ | **min 12.2 / 15.2 mm, never < 10 mm** | **✔** |
| Robustness, 64 envs randomized, 60 s | 64/64 | **64/64**, 661–782 mm | ✔ |
| Vectorized vs single (4 nominal envs) | consistent | 725–733 vs 726 mm | consistent |
| Trajectory: lateral end / per m | 3.7 mm / 5.5 mm/m | 9.8 mm / 13.5 mm/m (heading 0.76°) | — (worse) |

Smoothness (same run; v4 acceptance in brackets): pelvis backward mean 12.3 (11.5) mm/s, CoV 0.64 (1.08), forward
6.4 (14.4) %, not moving back 7.8 (16.6) %, slide pause ratio 0.98 (0.94), pitch rate RMS 4.4 (7.5)°/s, foot roll
p2p 0.64 (0.45)°, roll rate RMS 2.6 (2.1)°/s.

Cycle plots (version rule 7) in the run folder (`cycle_margin.png`, `cycle_angle.png`, `cycle_torque.png`,
`trajectory.png`). Video (rule 6): `runs/gait/wheel_20261009-232114_gif/walk_wheel.gif` (20 s, no fall).

## Open items

- Pelvis still moves forward 6 % of the time (half-cycle 1.5 s: old support's heel drop). Candidates: the mirror
  feedforward on the old support while it unloads, or a slower heel drop.
- Lateral drift 13.5 mm/m (v4 5.5): the sag offset adds a little roll (foot roll p2p 0.45 → 0.64°).
- Sag feedforward value depends on the simulated servo Kp and backlash; re-tune after bench identification.
- Step 50 mm / 3 s cycle not usable (margin); bipedal-like speed is out of reach with these servos without hip roll.
- PTFE foot not run.

## Fixes of older versions' tools (rule 2)

- `tools/robustness.py` (v2–v4): the result's `conditions` string said "v2 controller" and omitted timing and pelvis
  (the separate `timing` / `pelvis` fields were correct). Fixed in v5; earlier results unaffected.
