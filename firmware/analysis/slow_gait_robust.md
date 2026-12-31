# Slow moonwalk: plans robust to the ankle play (offline, 2026-12-26)

Why: on 2026-12-26 "2 R up" of the default plan (D 35 mm, toe 12 deg, hip 172 mm) failed four times on the real
robot (logs `bench/slow_gait/20261226_0023*`–`0058*`). The body rotated back over the L rear axle; IMU lean change
reached -8 deg. The robot already stands ~2-3 deg back of its joint readings (play after the ankle encoders,
`measurements.yaml`), and in R up the lean drifted another ~1.4 deg before the R heel was due to lift.

Model: `host/static_model.py` `static_robust()`. Cad/v7 r1 URDF, measured electronics, toe model "both" (worse of the
toe pad and the front axle bearing). Play d is modelled as the CoM moved back by (CoM height) x tan d, with the
contacts unchanged (123 mm CoM height: 1 deg = 2.1 mm). The planner picks the pelvis fore-aft position at every
sample to maximise the worst margin over `PLAY_DEG`. Margin = CoM depth inside the support polygon (mm).

## Worst margin over all six stages, by play (mm; + = body back)

| plan | planned for play | -1 deg | 0 | 1.5 | 3 | 5 | max torque N·m | ankle range | back per cycle |
|---|---|---|---|---|---|---|---|---|---|
| current: D 35, toe 12, hip 172 (n 30) | 0 | 9.5 | 7.5 | 4.4 | **1.3** | **-2.8** | 0.092 | -0.5…26.0 | 70 mm |
| **D 40, toe 10, hip 174 (n 20)** | 0, 3 | 9.6 | 11.4 | 10.4 | **7.2** | **2.9** | 0.086 | -1.2…23.5 | 80 mm |
| D 20, toe 10, hip 174 (n 20) | 0, 5 | 4.0 | 6.2 | 9.4 | 7.3 | 3.0 | 0.096 | 4.8…22.1 | 40 mm |
| D 25, toe 10, hip 174 (n 20) | 0, 4 | 4.9 | 7.0 | 8.7 | 5.5 | 1.2 | 0.094 | 3.0…22.5 | 50 mm |

In the current plan the weakest stages are "2 R up" / "2 L up" (1.3 / 2.3 mm at 3 deg of play).

Sweep (D 20–40, toe 10/12/14, hip 166–176, n 20):
- Planned for play (0, 3): 45 of 90 geometries are feasible. The best is D 40 / toe 10 / hip 174 at 7.2 mm. Toe 10 wins at every D.
- Planned for play (0, 5): the best is 3.0 mm.
- The infeasible geometries fail the 10 mm pelvis-jump check: the robust optimum switches branch between samples.
- With n 30, D 40 / toe 10 and D 35 / toe 12 also fail that check, by exactly the 10 mm limit.

Caveats:
- Toe 10 deg is only 0.3 deg above the toe-pad first-touch angle (9.69 deg), so the toe foot bears mostly under its front axle. The "both" toe model already covers this case.
- The play model is a pure CoM shift. It does not include the rocker effect of a toe pushed into the floor, or the encoder stop-short.
- The wheels still do not roll (resistance > 0.12), so the slides drag.
