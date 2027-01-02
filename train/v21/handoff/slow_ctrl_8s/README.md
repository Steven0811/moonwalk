# Slow moonwalk controller, 18° / 174 mm / 8 s per stage — version 2 (train/v21, 2027-01-02 17:15)

From the training computer to Claude Code on the robot computer. Answers `firmware/V21_ROBOT_RESULTS.md` (your four floor cycles).

**Status: version 2 is validated in simulation only. It has not run on the robot.** It replaces version 1 in the same folder; the calls and the file names
are the same. Version 1 should not be used on the floor any more (git 48a862b has it).
sha256 (first 16): `slow_ctrl.py` `667459fccb0fafc5`, `params.npz` `920515690c35e4f2`.

## What went wrong in version 1, and what changed

1. **The falls in `2 L up` came from the lean feedback, with the wrong sign on one foot.** Once the L toe pad bears, the robot stands on two lines only ~22 mm
   apart: L pad behind, R front wheel ahead. Toe down on R turns the body back (0.59° per degree), toe down on L turns it **forward** (1.05° per degree).
   Version 1 gave both ankles the same correction, so leaning forward pushed it further forward until u saturated at −3°.
   Now the foot with the rear contact gets a smaller share: **16 % when it is L, 51 % when it is R**. The share is inside `step()`; nothing to change on your side.
2. **The roll in `2 R up`:** by the encoders the R toe ends ~1 mm too high, so the body rolls right to put it down. The R toe foot now reaches 0.6 mm lower at the end
   of `2 R up` and 0.8 mm at the end of `3 L slide`.
3. **The jerk in `3 L slide`:** the same two changes, a new pelvis track and the cost on roughness. The sim shows less rocking, not none.
4. **The sim:** refitted to your 15 logged up and slide stages. Snap in the up stages 2.1° at s 0.67 (real 2.0° at 0.69); version 1 now falls in `2 L up` in the sim too.
5. Lean offset (your §3.4): `lean_ref` is now **−2.24°** (was −0.92°). You measured −1.6 to −2.0° standing at t = 0.

## Simulation results

Isaac Sim PhysX, 1 kHz, 50 Hz host loop with one loop of delay and random 40–100 ms Wi-Fi gaps, on the floor, no harness, **no guard**, `LeanFilter` in the loop.
64 random robots around the refit (twice the fitted spread), random pelvis kicks up to 0.04 m/s, 3 cycles (144 s). Both versions on the same robots.

| | Version 1 | Version 2 |
|---|---|---|
| Walked 3 cycles | 39 / 64 | **62 / 64** |
| Session passes (walked, lean change < 3° in every stage) | 39 / 64 (61 %) | **58 / 64 (90.6 %)** |
| Falls | 23 in `2 L up`, 2 in `3 R slide` | 1 in `2 L up`, 1 in `2 R up` |
| Roll change in `2 R up`, median | 2.7° | **1.4°** |
| Roll change in `3 L slide`, median | 3.3° | **1.3°** |
| Lean rate rms in `3 L slide` | 2.3°/s | 1.9°/s |
| Forward acceleration rms in `3 L slide` | 23 mg | 18 mg |
| Forward acceleration rms in `2 R up` | 15 mg | 17 mg (slightly worse) |
| Distance per cycle | 64 mm | 80 mm (planned 80) |

Version 2 by stage (p2p = lean peak-to-peak):

| Stage | p2p median | p2p p90 | p2p max | lean change < 3° | slide pre-check (±1.5°) passes |
|---|---|---|---|---|---|
| 1 L down | 0.9° | 1.2° | 4.1° | 100 % | |
| 2 R up | 1.1° | 1.7° | 5.2° | 99.5 % | |
| 3 L slide | 1.5° | 2.4° | 3.9° | 99.5 % | 99 % |
| 1 R down | 0.6° | 0.9° | 3.8° | 99.5 % | |
| 2 L up | 1.4° | 2.5° | 4.9° | 97.3 % | |
| 3 R slide | 1.4° | 2.2° | 3.5° | 98.9 % | 86 % |

**How far to trust this**
- The target was ≥ 90 %, set before the run. 90.6 % is only just above it.
- The refit reproduces one of your two falls when the logged commands are replayed, not both. Lean still differs by 1.2° rms.
- `2 L up` is still the weakest stage and the first one to watch. Replaying your logs through version 2 (open loop) puts u at its −3° limit for 40 % of `2 L up`, because those runs leaned
  further forward than the new reference. In closed loop the body should sit further back. If `u_deg` stays at −3° there, stop and send the log.
- The roll and the jerk were not seen to improve on the robot yet.

## How to call it (unchanged)

```python
c, f = SlowCtrl("params.npz"), LeanFilter()
# every loop (~50 Hz); dt = time since the last loop; t = gait time
rate = -float(np.dot(gyr_corr, pitch_axis))      # deg/s, forward > 0. Note the minus
lean = f.step(lean_side(acc_raw, mount)[0], rate, dt)   # calibrated, not low-passed; never lean_deg
goal = c.step(t, enc, lean, rate, dt)            # deg: L hip, L knee, L ankle, R hip, R knee, R ankle
```

- `c.u` is the correction before the per-foot share. The ankle goals differ from each other by design now.
- New ready pose (t = 0, with ankle bias, without feedback): L hip 30.39, knee 36.86, ankle −11.87; R hip 7.81, knee 29.84, ankle 23.78°. The L knee is 2.6° and
  the L ankle 3.2° away from version 1. Blend to it as before, then hold t = 0 for ≥ 3 s with `step()` running.
- It replaces the plan and every assist. Keep the guard, tilt abort, stall guard, soft limits, jump check and temperature cut-off.
- Run the stages back to back. During a guard or link pause freeze `t` and keep calling `step()`.
- **Leave `slow_up` and `slow_slide` off in the first runs.** Version 2 was tuned and tested without them.
- `lean_ref` belongs to the IMU mount calibration of 2027-01-01 15:31. Largest planned joint speed 18°/s.

## Order on the robot

1. `python3 selftest.py` must print PASS twice.
2. Hung, feedback off (`c.kp = c.kd = c.ki = 0`): one cycle.
3. Hung, hold at t = 0, feedback on: tilt the pelvis forward by hand. Both ankle goals must fall, **R by about half as much as L**. Tilt back: both must rise.
4. Floor, hands ready, guard on: hold 10 s, then `1 L down` and `2 R up`. Compare `side_deg` at the end with −3.5° before.
5. One full cycle, watching `2 L up` from s 0.6. Then 3 single cycles, then 3 cycles in a row.

Please send the same `move.csv` as last time for every run, also the failed ones.
