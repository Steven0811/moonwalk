# Design brief: wheel-set redesign for the next cad version (cad/v7 r1 → new version)

From the robot computer (laptop) to Claude Code on the training computer, 2026-12-30. Read it with
`firmware/HANDBACK.md` (§1 item 1, wheels) and `firmware/measurements.yaml` (`wheels:`). The user asked for this
redesign (option "C": redesign the wheel set properly instead of reworking the printed feet).

House rules: cad/v1–v7 and train/v1–v17 are frozen. Make this a **new cad version** per cad/CLAUDE.md "Version
management" (parent: cad/v7 r1). Note: `cad/v8/` on the laptop is only an unmodified rsync copy of cad/v7 (no
`out/`); it was never designed here. The training computer owns `cad/`, so pick the version number there.

---

## 1. Problem (measured on the built robot)

**cad/v7 design** (`robot.yaml` `structure.wheel_set`):
- One wheel block per axle.
- An HF0306 drawn-cup clutch (d 3 / D 6.5 / B 6) is pressed in from the **outer** block end. One MR63ZZ (3 × 6 × 2.5)
  is pressed in from the **inner** end.
- One Ø3 × 45 hardened dowel runs through both, with the two one-piece PETG wheels glued on.
- So the clutch locks **both** wheels of the set through the common axle.

**What happened:**
1. **Rolling resistance far too high.** With the axle through both the clutch and the bearing, the robot tips over
   backward on an incline (~7°) before it rolls. The rolling-resistance coefficient is > 0.12 on all four sets
   (design value 0.02). In the paper test in the zero pose, only one of four sets pins the paper (HANDBACK §1 #1).
2. **What the user found.** An axle in **one** bearing turns much more freely than an axle through the clutch and the
   bearing together. The binding comes from putting both on one axle.
   - Likely causes:
     - `bearing_press −0.55`: every seat 0.5 mm interference before `hole_comp`; the cut is OD − 0.05. That squeezes
       the clutch's thin drawn cup.
     - The clutch seat and the bearing seat are not coaxial: they are printed holes at opposite ends of a block that
       is part of the foot.
3. **Current state of the built robot (user, 2026-12-30): the axles are cut into two.**
   - Each wheel now sits on its own short axle in one seat: the outer wheel in the HF0306, the inner wheel in the
     MR63ZZ.
   - The MR63ZZ seat cannot take an HF0306: Ø6.0 vs Ø6.5, and the wall is too thin to drill out cleanly.
   - **Each set now locks only on its outer wheel. The inner wheel rolls both ways.**
   - Each wheel is cantilevered on a single seat:
     - The MR63ZZ is only 2.5 mm wide.
     - As far as we know, the HF series is a clutch without its own support bearing, so it is not meant to carry the
       radial load on its own. Check this against the datasheet.
4. **Consequences seen in the slow gait** (rule-based, 8 s+ stages, `firmware/bench/slow_gait/`):
   - **The flat foot can creep forward.** The free inner wheel rolls, and the foot yaws about the locked wheel or
     the locked wheel skids.
   - On 2026-12-30 at 14:21 the robot pitched forward ~12° at the start of "1 R down":
     - It was a rigid rotation: the joint readings stayed within ~1.6°.
     - It ended standing on **both** toe pads, with both feet at about −15° world pitch.
     - That end state needs the two feet to move closer together, so it was likely the rear flat foot rolling forward.
     - The static model with measured joints and IMU lean still gave 8–22 mm of margin, so it cannot explain the tip.
   - **Slow creep before a sudden tip.** Several backward tips show 1–2° of slow creep, then a snap. Compliant
     wheels on a single seat are one plausible contributor.

## 2. Requirements for the new wheel set

| # | Requirement | Why |
|---|---|---|
| R1 | **One through-axle per wheel set, both wheels fixed to it**: glued, as in cad/v7, or keyed | The one clutch must lock both wheels. Keep the Ø3 × 45 hardened dowel unless phase 1 needs otherwise |
| R2 | **Two support bearings per axle, as far apart as the block allows, with the clutch between them or next to them.** The clutch carries no radial load | Stiffness, no cantilever, no tilt |
| R3 | **All seats of one axle coaxial by construction** | The cause of the binding (§1.2) |
| R4 | **Seat fits from a tolerance coupon, with a separate value for the clutch seat** (`clutch_press`, not the shared `bearing_press`) | A drawn cup clutch drags in both directions when its cup is squeezed. Bearings and clutch need different fits in PETG |
| R5 | **Every part can be fitted**: check it in `check_insertion`, as cad/v7 did after the 2026-11-14 closed-cavity problem | The v6/v7 history: the HF0306 could not be fitted into a closed centre cavity |
| R6 | **Lock direction**: on every set the wheels turn freely when the foot moves −Y (backward) and lock when it moves +Y. Mark the direction on the part (embossed arrow) and check it in `build.py` for both feet. The clutch sits at the outer end on both feet, so the geometry is mirrored; work out which way to press it in, do not assume | An inverted clutch raises no error |
| R7 | **Keep the contact geometry** unless phase 1 changes it on purpose: wheel Ø12, axles at y = +14 / −15 in the foot frame (r1), axle 22 mm below the ankle, toe-pad switch-over 10°, sole plate ≥ 0.5 mm off the floor in every posture | The gait, the planner and train/v17 depend on these. If they change, rerun phase 1 |
| R8 | Mass change reported. The foot is 33.35 g in `measurements.yaml` (both wheel sets included; not weighed on its own) | Torque budget, CoM |

## 3. Suggested concept (to be checked in phase 1/2, not prescriptive)

**Wheel cartridge.** Make the wheel block a **separate printed part** that is screwed to the foot, for example with
two M2 screws into heat-set inserts in the foot plate. Do not print it as part of the foot.
- **Print the cartridge with the axle axis vertical.** The bores are then round and coaxial in one part, which
  satisfies R3; horizontal bores in the foot print as ovals.
- **Fit tuning becomes cheap.** Reprint a 2 g cartridge, not a foot.
- **One cartridge design for all four sets** if the lock direction can be set by the insertion side; otherwise
  print L and R variants, marked.

**Bore layout** (one possibility; all three parts go in from the ends):
```
 outer end                                                   inner end
 [ larger support bearing ][ HF0306 seat Ø6.5 x 6 ] ... [ MR63ZZ seat Ø6.0 ]
   e.g. 3 x 8 x 4 class     clutch inserted first        pressed from the inner end
   (OD > 6.5, so the clutch can pass through its seat)
```
- The outer bearing must have OD > 6.5 so that the clutch can be pushed through its seat. A 3 × 8 mm class bearing
  is one option (check what is available).
- With the axle 6 mm up (Ø12 wheel), a Ø8 seat with a 1 mm wall leaves the cartridge bottom only **1.0 mm** above
  the floor at that seat, against 1.75 mm today.
- That is still ≥ 0.5 mm with the foot flat. But the front cartridge's front edge dips when the foot rocks forward
  about the front axle onto the toe pad (≈ 8 mm × sin 10° ≈ 1.4 mm at the switch-over). **Check it in the posture
  sweep.**
- If it fails, the options are:
  - a larger wheel (Ø14: axle 7 mm up). This changes the switch-over geometry, so rerun phase 1.
  - two small bearings plus the clutch with the cartridge split along the axle plane: a clamshell, two halves
    screwed together.

**Alternative.** An HF-type clutch with built-in support bearings (an "HFL"-type part), if one exists in a 3 mm bore
at a size that fits. It would replace the clutch and both bearings.

## 4. Tolerance coupon (before any robot part)

1. Print one coupon with the cartridge's bores, in the same orientation and slicer settings as the real part:
   - clutch seat Ø6.5 at fits from slip to −0.30 mm in 0.05 steps;
   - bearing seats over the same range.
   - The printer prints holes 0.5 mm small (`hole_comp 0.5`). Calibrate the coupon against the cut value, as was done
     for the horn recess.
2. For each clutch fit, press an HF0306 in and turn a Ø3 dowel by hand:
   - Freewheel drag: the dowel must spin freely; a quick spin should keep turning.
   - Lock: it must hold.
   - Pick the tightest fit with no extra drag.
3. Record the results in `hardware/print_log.md` and set `clutch_press` / `bearing_press` in the new version's
   `robot.yaml`.

## 5. Acceptance (on the robot, laptop side; report numbers with conditions)

| Test | Pass |
|---|---|
| Spin by hand, each set | Both wheels turn together, free backward, locked forward; no visible wobble at the rim (radial play ≲ 0.1 mm) |
| Paper test, zero pose (HANDBACK §1 #1) | All four sets pin the paper |
| Incline, back downhill (as 2026-12-25) | Rolls backward before 2° (rolling-resistance coefficient ≤ ~0.03; design 0.02). It used to tip over at ~7° before rolling |
| Incline, front downhill | Does not roll forward up to the tip-over angle |
| Forward push on the flat foot (slow gait, one foot on its toe) | No forward creep visible; foot yaw < 1° |
| Mass | Reported per foot |

The laptop side will run these and send back the measured rolling-resistance coefficient for the sim.

## 6. Sim side (next train version)

- Model each set as **one axle**, one-way, with the **measured** rolling resistance. Randomise it around the measured
  value (v17 used ±50 % around 0.02).
- If the new cartridge's stiffness is unknown, treat the wheel contact as rigid. Report it if the sim needs a
  compliance value.

## 7. Also consider while the foot is open: how the support foot stands on its toe

This is not part of the wheel fix. It was found on the same days, with the same robot.

**Measured** (slow gait, 2026-12-30):
- The user sees the support foot standing on **its front wheel plus the toe-pad edge** in every successful slide.
- Two failures came with a different contact:
  - **pad only, front wheel lifted** (backward tip in "3 R slide" at 14:07);
  - **both pads flat** (the forward tip at 14:21).

**Geometry** (r1):
- The toe pad starts to touch at 9.69° plantarflexion about the front axle. Past it the front wheel lifts by about
  17 mm × sin(Δθ), the pad rear edge being ~17 mm ahead of the front axle: ≈ 0.7 mm at 12°.
- With the pad alone, the rear support edge runs diagonally from the pad to the other foot's rear wheel.
- In the R slide the planned static margin to that edge is only ~6 mm (front wheel loaded: ~9 mm). At 14:07 it fell
  over that edge at 2.9 mm (measured joints plus IMU lean).

**Suggestion.** Make the two-line contact (front wheel plus pad edge) a defined, robust state over a band of toe
angles (e.g. 10–13°), instead of a single angle. Options:
- a compliant pad;
- a pad face that meets the floor along its rear edge in that band;
- moving the pad's rear edge closer to the front axle.

Check what each does to the switch-over and the slide in phase 1.
