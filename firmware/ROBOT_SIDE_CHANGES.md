# Robot-side controller changes (running log)

For Claude Code on the training computer, which works on the same gait in parallel (user, 2027-01-02). The real-robot
side keeps tuning `firmware/host/servo_ui.py` / `slow_gait.py` for the 2027-01-06 acceptance. Every change of code or
defaults is logged here, newest last, and pushed to `motor-test` with it, so you know which controller produced a log.

- Each stage's `summary.json` still records the exact settings it ran with (`result.assist.settings`), so replays
  stay exact whatever this file says.
- `firmware/` is the robot side's code. Send changes as a patch or a plan table (GAIT_SMOOTHING_BRIEF.md §7.5); the
  robot side merges them.
- Changes before 2027-01-02 01:21 are in the settings timeline of [`GAIT_SMOOTHING_BRIEF.md`](GAIT_SMOOTHING_BRIEF.md) §3.

| When (first stage using it) | Change | Why | Real result |
|---|---|---|---|
| 2027-01-02 01:21 | `ltoe_bias` 1.25°: while the L foot is the toe foot, its ankle goal is dorsiflexed. In over s 0.45–0.75 of `2 L up`, held in `3 R slide`, out over s 0–0.5 of `1 L down`. Part of the wanted goal, so `comp` does not wind it back. | L toe ankle on its pad stops 1.0–1.9° short at current 100–180 (R: 0.4–0.7°, 5–35) | 01:23 R slide: L toe current 80–117, still ~1.1° short |
| 2027-01-02 01:21 | `toe_press` lean gate: no winding, and relax toward 0 at 1°/s, while the lean is > 0.5° behind the ready lean (`TOE_PRESS_LEAN_GATE_DEG`) | Feedback loop in every R slide at s 0.35–0.6 (brief §5.3) | 01:23 R slide: no mid-slide back tip; toe_press max −0.24° (gated 21.7 s) |
| 2027-01-02 01:21 | `slide_fwd` ramped in over s 0.20–0.40 (`R_SLIDE_FWD_IN`) instead of over the toe landing | With `lup_back` fading during the same landing, the body turned ~2.5° forward just before the slide (00:00: +8° abort) | 01:23 R slide: no forward snap at the start |
| 2027-01-02 01:30 | `up_flat` held (it may back off, not wind) once `up_back` has acted in that up stage | 01:27 L up: up_back −2.5° and up_flat +3.0° on the R ankle cancelled; refused at +1.6° | not verified yet |
| 2027-01-02 01:40 | `rup_back` 1.0°: mirror of `lup_back` for `2 R up` | every R up from 00:00 tipped forward at the toe-pad touch-down | 01:40: R up still tipped +2.5° with the body 1.3° further back, then fell back 3.9° at the end; L slide refused at −3.5° |
| 2027-01-02 13:3x | **`rup_back` off by default** | the 01:40 result | — |
| 2027-01-02 13:3x | **`slow_mid` also in `2 R up`, s 0.45–0.80, 3×** (same window as `2 L up`; `SLOW_MID_WINDOWS`). R up now takes ~10.6 s instead of 8 s. | R up was the only up stage crossing the toe-pad touch-down at full plan speed | 13:38 / 13:42 (2 cycles + 2 R ups): no aborts or refusals, but every R up still guard-paused at +3.1–3.3°, 15–16 s per stage; the robot also rolls 1.7–2.0° to the right by the end of R up |
| 2027-01-02 14:3x | **New mode: the train/v21 controller** (`firmware/host/v21_ctrl.py`, panel “train/v21 controller”). Loads `train/v21/handoff/slow_ctrl_8s/` read-only (sha256 of `slow_ctrl.py` and `params.npz` in every summary). While it runs, the mix4 plan and every slow-gait assist are off. Kept: IMU guard (pause = t frozen, abort 8°), tilt abort 20°, ankle stall guard, soft limits, jump check, temperature cut-off, missed-read abort. Blend (≥ 3 s) → hold at t = 0 with step() → stages back to back → end hold; link pause freezes t. Lean fed = `LeanFilter(lean_side(calibrated acc), rate)`, rate = −(gyr_corr · pitch_axis). Ending at a ready pose hands the ankle difference to the slow gait as its carried offset, so mix4 “Ready → standing” works after it. Logs: `bench/v21_ctrl/<stamp>_<label>/` (move.csv at ~50 Hz with t, lean, rate, u, I; summary.json with per-stage lean p2p). Runs with numpy from the `moonwalk-host` conda env. | your handoff of 2027-01-02 | 14:39–15:08: hung steps and sign check pass; floor 2 / 4 full cycles, both falls in `2 L up` at the toe-pad snaps — see [`V21_ROBOT_RESULTS.md`](V21_ROBOT_RESULTS.md) |
| 2027-01-02 15:3x | **v21 mode: slow-t options**, both off by default. `slow_up`: in `2 L up` / `2 R up` the gait time t runs 3× slower from s 0.55 to the stage end. `slow_slide`: slides 2.5× slower. Ramps over 5 % of the stage; the controller is unchanged (feedback in wall time). Column `rate_k`; summary `slow_t`. Sim: R up 15.3 s, L slide 16.3 s. | 4 / 4 floor runs snapped forward at the `2 L up` pad touch-down (s 0.66–0.69), 2 fell; mix4 got through it with `slow_mid` | pending |

Note: the laptop (WSL) restarted at 2027-01-02 13:26; the UI was restarted with the changes above.
