# cad/v8 — cad/v7 r1 with the train/v18 toe-gait foot

- **Parent:** cad/v7 (frozen 2026-12-15 at a9a5b6b), r1 only. Copied from cad/v7 without `out/`.
- **Why (user, 2026-12-30):** train/v18 searched foot shapes as what-if collision variants on cad/v7 r1. The best one,
  `H4a20r22f15`, passed the full acceptance table for the toe gait at every fixed servo latency 0–15 ms with a bearing
  drag of 0.75 mN·m per axle, and stood 64/64 in both robustness runs (train/v18 README, "Toe-gait optimisation across
  servo latency"). The user asked for a cad version of that foot, and a new train version (train/v19) to train its gait.
- **Downstream:** train/v19.

## What v8 changes

Only the foot (`geometry.foot.concepts.r1`) and the code that builds it. Legs, pelvis, servos, linkage, electronics,
print parameters and `gait.yaml` are cad/v7's.

| Item | cad/v7 r1 | cad/v8 r1 | Why |
|---|---|---|---|
| Wheels | Ø12 one-piece PETG | **Ø20** one-piece PETG, same Ø3 × 45 pin, HF0306 + MR63ZZ, same bore | train/v18: larger wheels roll over the sandpaper floor with the bearing drag |
| Front axle | +14 mm | **+20 mm** | train/v18 optimisation: margin and the wheel lift in the toe stance |
| Rear axle | −15 mm | **−22 mm** (at the heel end) | train/v18: the longer axle base raised the planned margin 10.3 → 11.5 mm |
| Toe | 40 mm | **46 mm** | train/v18 comboC/comboH4 line |
| Toe pad | 8 mm, face 18° | **12 mm, face 15°** | 15° lies close to the 14° toe angle of the gait |
| Sole offset | on the leg plane | **4 mm outboard** (sole, toe wedge / pad, wheel blocks, wheels) | train/v18 comboH4: the inner wheels at ±12 mm from the centre line (cad/v7: ±8) raised the lateral margin |
| Sole plate clearance | 1.75 mm | **5.75 mm** (axle height 10 − 4.25: clutch seat Ø6.5 / 2 + 1 mm wall) | same rule as cad/v7, larger wheel |
| Switch-over | 10° | 10° (measured 10.00°) | unchanged |
| Heel | 22 mm | 22 mm; the rear wheel block (8 mm) and tyre (10 mm) stand behind it | see "Known rule violations" |

### Code changes

- `params.py`: `foot_cfg()` carries `outboard`; new `foot_xo(variant)` (−outboard in the left foot frame).
- `analysis/kinematics.py`: `FootGeom.outboard`; `contacts()` shifts the contact points away from the robot centre.
- `parts/foot.py`: the sole plate, wheel-block notches, axle bore, clutch / bearing seats, friction-pad tabs, pad seat,
  toe wedge and toe pad are built at `x + foot_xo`; the fork arms, ankle lever and stop blocks stay on the leg plane.
  The wheel strip notch now covers the axle ± (r + 1) (the Ø20 wheel is longer than the 16 mm block), and a final cut
  clears a cylinder of r + 1 around each axle in the wheel strips (the pad seat reached 9.6 mm from the front axle).
  `wheel_block_y()` no longer clips a block at the heel (the rear axle sits at the heel).
- `parts/hardware.py` (clutch / bearing positions), `assembly.py` (wheel joint origins at x = ∓outboard),
  `urdf.py` (every foot collision primitive shifted with the sole), `checks.py` (switch-over and insertion checks).
- `analysis/design.py`: `ENFORCE_BUILD`; `analysis/phase1b.py` sets it False and reports the buildability rules in a
  row of its own instead of stopping.

## Known rule violations (reported, not fixed: the foot is the user's choice from train/v18)

`analysis/design.py buildable()` (the cad/v4 phase-1 foot rules) fails on three counts:

| Rule | cad/v8 r1 | Limit | Consequence |
|---|---|---|---|
| Switch-over sensitivity to 0.3 mm print error | 1.08° | ≤ 1.0° | the pad rear edge sits 16 mm from the front axle; print the toe wedge carefully, check the switch-over angle on the part |
| Front-wheel clearance with the pad face flat (15° toe pose) | 1.05 mm | ≥ 2.0 mm | the gait uses a 14° toe angle: the pad rear edge carries the load and the front wheels are barely clear. train/v18's start-up dip came from exactly this (0.28 mm at the first left support); the start-up toe boost there fixes it |
| Rear tyre inside the heel | 10 mm behind the heel (block 8 mm) | 0 | overall length with tyres: −32 … +46 = 78 mm (foot body 68 mm = 0.38 × leg) |

## Phase 1

`analysis/phase1b.py` → `out/phase1b_report.md` (the 2.0 s fast gait of `gait.yaml`, mass budget 415.5 g):
- hip height 177 mm, every pose reachable, knee at the back of the slide 18.5°;
- planned ZMP margin **10.5 / 20.1 mm** (cad/v7: 10.5 / 21.2), m* 16.6 mm (cad/v7: 11.9);
- body lean +0.1°, τ p99 worst 0.082 / 0.065 / 0.066 N·m;
- battery region Δy −60 … +60 mm; standing (flat, H 176.1, pelvis −9.4 mm) static margin 21.0 / 52.0 mm;
- buildability ✘ as above.

The gait this foot is meant for is train/v18's 8 s toe gait, planned on the train side (train/v18 `tools/plan_slow.py`,
plan `footsweep/H4a20r22f15_toe14_br08_lsw1`: planned bottleneck 11.5 mm); `gait.yaml` stays cad/v7's.

## Phase 2 — `build.py`

**2026-12-30:** all checks pass:
- servo STEP, joint directions, zero pose;
- switch-over 10.00° (flat: front and rear wheels on the floor, the PETG toe wedge 3.28 mm and the toe pad 2.31 mm
  above it; the sole plate 5.75 mm; at the switch-over the rear wheels are 7.29 mm clear);
- symmetry, build volume, electronics in the phase-1 battery region, hard stops at all six limits;
- interference sweep: 107 poses, nothing > 0.05 mm³, 16 designed press fits;
- wheel-block parts insertable from a block end (clutch from −x, bearing from +x, both axles).

Mass: r1 **430.8 g** (cad/v7: 415.4 g); CoM height at the standing pose 122.3 mm (phase 1: 125.5 mm, −2.6 %).

| Link | cad/v7 | cad/v8 |
|---|---|---|
| L_foot | 26.87 g, CoM (−1.3, +4.2, −16.0) mm | 31.94 g, CoM (−4.0, +3.7, −13.3) mm |
| L_wheel / L_rear_wheel | 3.24 g each | 4.56 g each |

New parts to print: `foot_L_r1.stl`, `foot_R_r1.stl`, `wheel.stl` × 8. Every other part is cad/v7's.

## Assembling a wheel axle (as cad/v7; the wheels are now Ø20)

1. Press the HF0306 into the **outer** end of the block (the seat is open outward; it bottoms on the Ø3.5 bore's shoulder)
   and one MR63ZZ into the **inner** end.
2. **Clutch direction:** the right foot is the mirror of the left, so each clutch faces the opposite way in the world.
   All four clutches must lock the **same** world rotation (the wheel must not roll toward +Y, the sliding foot rolls
   toward −Y). Check each one by hand before gluing: with the marked face outward on one foot, it goes marked face
   inward on the other.
3. Push the Ø3 × 45 pin through, a 3 × 4.5 × 0.3 shim on each end, then the two PETG wheels. Glue them to the pin
   (CA or epoxy; rough and degrease the pin) with the shims just touching the block ends: the glued wheels set the axial
   location. Once glued, the axle, clutch and bearing come out only together.
4. The wheel bore is Ø3.2 in the model. FDM shrinks small holes (a Ø3.0 hole printed ≈ Ø2.3 here): ream to a slip fit
   with a 3.1–3.2 mm drill before gluing.
- On the clutch end the shim turns against the clutch cup's face when the wheel free-wheels (light axial contact).
- The clutch carries one end of the axle radially (HF clutches are meant to sit next to bearings; judged acceptable at
  0.42 kg, not calculated).

## Placing the battery (no guide any more)

- **Centre it on x = 0** (the centre hole row of the grid). There is no hip roll, so a lateral offset cannot be
  corrected; train/v13 was randomised over a CoM shift of ±4.2 mm per axis, keep the pack's centre within about 4 mm.
- **Fore-aft:** centred (y = 0) as in train/v13; `battery_rail.travel` ±10 mm is the analysed range.
- **Mass / size:** train/v13 was trained and accepted with the 37 g pack (electronics randomised ±36.5 g). Packs close to
  37 g and ≤ 15 mm thick keep its results; heavier or thicker packs raise the CoM (on cad/v6, a 60 g pack with the board
  5 mm higher cost the v13 policy 0.5 mm of ZMP margin, 9.9 mm).
- Height under the controller board: floor z 35.2 → PCB bottom z 60.2 = 25 mm, less the pad and the parts under the board.

