# cad/v7 — cad/v4 r1 without the battery strap bars

- **Parent:** cad/v4 (frozen 2026-11-12 at 5a1e2bd), r1 only. Copied from cad/v4 without `out/`. cad/v5 (35° toe pad)
  and cad/v6 (tray for 20–100 g packs, still open) are **not** the parent.
- **Why (user, 2026-11-13):** train/v15 on cad/v6 did not reach the ZMP margin of 10 mm (best 9.2–9.9 mm in six
  fine-tunes, the dip at the role swap). train/v13's policy passed on cad/v4 r1 (ZMP min 10.4 mm). The user keeps the
  cad/v4 r1 mechanism and only removes the two strap bars on the tray; the battery is stuck to the bare floor with
  hook-and-loop or foam tape.
- **Downstream:** train/v16 (snapshot 2026-11-14), the train/v13 policy unchanged.

## What v7 changes

| Item | cad/v4 r1 | cad/v7 | Why |
|---|---|---|---|
| Battery hold | 2 strap bars along Y at x = ±10.5 (3 × 2 mm bars on 3 mm posts, y −20 … +20), also the lateral guide of the 16 mm pack | **none**: bare floor, hook-and-loop or foam tape | user 2026-11-13 |
| Tray hole grid | holes under the bars left out | the full grid (except around the controller standoffs) | the bars are gone |
| Variants | r1 … r5 | r1 | development focus |
| Wheel-block seats (2026-11-14) | HF0306 in a **closed cavity** in the middle of the block (Ø6.45 seat, reachable only through the Ø3.5 bore and the Ø5.95 bearing seats: **could not be fitted**), MR63ZZ at both ends | **HF0306 pressed in from the outer block end** (seat open outward), **one** MR63ZZ from the inner end | user found the clutch could not go in; a new check (`check_insertion`) verifies that every pressed part has a path from a block end |
| Wheels (2026-11-14) | PETG hub + NBR O-ring 8 × 2 + M2 grub screw | **one-piece PETG wheel Ø12 × 4.1, glued to the axle** (bore Ø3.2 = 0.1 mm radial glue gap, `wheel_set.wheel.glue_clear`) | user 2026-11-14; the hub bore was Ø3.0 with no clearance (printed ≈ Ø2.3) |
| Servo cable openings (2026-11-14) | slots in the front/back pocket walls: the sockets were read as openings on the servo's ±X faces | sockets on the **bottom (idle-horn) face**, plug in along the shaft, flush; per socket a **channel 1.8 mm deep** (case face → side-plate outer face, short of the horn-mounted arm band at 13.5 mm) and 8.8 mm wide, from the socket out through the front / back wall, so the cable turns 90° against the case face (hip module, thigh, shank); plus a **plug access window** over each socket (socket + 1 mm per side, 12 mm straight out along the shaft) |  user 2026-11-14 on the real servo: the plug goes in from the side (left/right), does not protrude, the cable can turn 90° |
| Toe pad (2026-11-15) | separate 3 mm TPU 85A wedge with two Ø3 nubs glued into a seat cut by the pad itself (no clearance) | **toe wedge printed with the PETG foot**; a **1 mm anti-slip layer** (rubber / silicone sheet or anti-slip tape, `structure.foot.toe_grip`) stuck on its face; the PETG wedge is 1 mm thinner, so the layer's face is the old pad face | user 2026-11-15: only PETG available, and the printed pad could not be joined to the foot |
| Hole compensation (2026-11-15) | holes cut at their design size | **every round hole in a printed part +0.5 mm in diameter** (`print.hole_comp`, helper `parts/common.hr`): bearing / clutch seats, pin and axle bores, insert and screw holes, horn clearances and screw centre holes, countersinks, tray holes, wheel bores, tolerance piece; **except the horn locating recesses** (calibrated as printed, below) | user 2026-11-15, measured: this printer prints round holes 0.5 mm small |
| Print tolerances (2026-11-15, tolerance piece) | `servo_pocket_clearance` 0.20, `horn_recess_clearance` 0.15 | **servo pocket 0.10 per side** (the 0.1 collar fits); horn recess **0.15 kept** (the Ø16.3 recess fits) and cut without `hole_comp` | user's tolerance-piece results; a Ø16.3 STL hole fitting the Ø16.0 horn means large holes shrink less than 0.5 mm |
| Servo pocket along the shaft (2026-11-15) | one clearance for all sides | **`servo_pocket_clearance_axial` 0.30 per side** along the shaft (23 mm thickness; pocket 23.6 mm), the other sides keep 0.10 (pocket 20.2 mm wide); hip module, thigh, shank, cable channels, ankle cover face | user: the hip-module pocket was too small. The parts print with the shaft vertical, so the pocket ceiling is a sagging bridge; the flat collar of the tolerance piece never tested this direction (0.30 is an estimate) |
| `friction.wheel_tyre` | 0.9 (TPU / O-ring tyre) | **0.4** (PETG on the floor, estimate = `structure`; measure) | the wheels are now hard PETG |
| `config/gait.yaml` | — | **cad/v4's file unchanged** | train/v13 trained on it. `analysis/write_gait.py` would move the r1 key frames by ≤ 0.6 mm, because cad/v4's gait.yaml (2026-11-01) predates the electronics (2026-11-04); it is kept as is so v7 equals what train/v13 saw |

Everything else (legs, feet, 18° toe pad, ankle range −35 … +30°, electronics: TATTU 2S 450 mAh 37 g at z 43.2 mm,
MANGO X4 on M3 × 25 standoffs, `mass_uncertainty` 0.5) is cad/v4 r1's.

## Assembling a wheel axle (cad/v7)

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

## Phase 1

- `analysis/phase1b.py` → `out/phase1b_report.md`: identical to cad/v4 r1 (415.5 g budget, H 176.0, planned ZMP
  10.5 / 21.2 mm, m* 11.9 mm, standing CoM 125.6 mm). Phase 1 works from the mass budget, in which the bars never were.
- `analysis/tempo.py --v13` with `TEMPO_V13_ONLY=S2T:2.0:65` (on a `[]` seed of `out/analysis/tempo.json`) →
  `out/tempo_report.md`: S2Th4 H 171, ZMP 10.5 / 18.1 mm, m* 12.1, lean +3.4°, τ p99 max 0.092 N·m: identical to cad/v4.

## Phase 2 — `build.py`

**2026-11-15 (servo pocket 0.30 along the shaft):** all checks pass; r1 **415.8 g**; probed: hip-module and thigh
pockets 20.2 mm wide, 23.6 mm along the shaft. USD `build/20261115-141007_r1_415.8g`, check_model ALL PASS.

**2026-11-15 (hole compensation +0.5 mm, servo pocket 0.10, horn recess as printed):** all checks pass; r1
**416.5 g**. Probed (before the pocket change): wheel bore Ø3.70, clutch seat Ø6.94, axle bore Ø3.98, bearing seat Ø6.44
(each design + 0.5). Design sizes (`bearing_press`, `shaft_clear`, …) are unchanged: they are what the printed part
should measure. The horn result suggests the shrink depends on the hole size (≤ 0.3 mm at Ø16); the press fits
(bearings, clutch) are the ones to check on the first printed foot. USD `build/20261115-015512_r1_416.5g`, check_model ALL PASS.

**2026-11-15 (PETG toe + anti-slip layer):** all checks pass; switch-over still 10.00° (the layer's face = the old pad
face), r1 **417.8 g**; the section at x = 0 shows the wedge joined to the foot and the 1 mm layer under it. No toe-pad STL
any more. `friction.toe_pad` stays 0.75 **only with the anti-slip layer** (bare PETG ≈ 0.4); measure it with the incline
method. USD `build/20261115-004606_r1_417.8g`, check_model ALL PASS.

**2026-11-14 (plug access windows):** the user could plug only the ankle servo (its pocket is open on the inner side);
the hip module's and the thigh's outer walls covered the hip and knee sockets. A window over each socket, 12 mm straight
out along the shaft. All checks pass (hard stops still engage at every limit); r1 **417.7 g**. Probed: the plug path
(5.2 × 9.4 mm, 12 mm out) is clear for all six sockets. USD `build/20261114-234420_r1_417.7g`, check_model ALL PASS.

**Cable order:** plug the servo before the next link goes on its horns (knee: before the shank; ankle: before the foot;
hip: before the thigh goes on the hip servo's horns and before the hip module is screwed to the pelvis plate). The
hip sockets lie 7.0–15.4 mm from the hip axis, so the thigh's inner hub (r 9 mm, on the idle horn) always covers their
inner 2 mm, and at +90° the thigh strip covers half of the front socket's path (measured on the solids): the hip servo
cannot be plugged or unplugged with the thigh mounted. Lay the cable
flat in its channel and out through the front / back wall.

**2026-11-14 (servo cable channels):** all checks pass (servo STEP check with the new socket positions); r1 **418.4 g**,
standing CoM 125.9 mm. Probed on the solids: all six channels (hip module, thigh, shank × 2 sockets) open from the socket
to outside the part. The cable must fit the 1.8 mm channel depth (flat against the case face). USD build/20261114-231616_r1_418.4g, check_model ALL PASS.

**2026-11-14 (clutch seat + PETG wheels):** all checks pass, including the new insertion check (clutch from the outer
end, bearing from the inner end, front and rear axles). r1 **417.8 g** (−1.2 g: two MR63ZZ fewer, PETG wheel 0.34 g
each instead of hub + O-ring + grub screw), standing CoM 126.0 mm. Wheel STL: Ø12.0 × 4.1 mm, bore Ø3.2.
train/assets: `build/20261114-220234_r1_417.8g`, wheel friction 0.4, check_model **ALL PASS**.

2026-11-13 (strap bars removed): all checks pass (interference sweep 107 poses, hard stops at the robot.yaml limits, symmetry, switch-over angle 10.0°,
battery over the rail ±10 mm without overlap). r1 **419.0 g** (cad/v4 r1 419.5 g: −0.5 g printed tray mass), standing
CoM 125.6 mm. Tray STL: flat plate 90 × 64 × 2.0 mm (cad/v4: 7.0 mm high with the bars), 10.27 cm³ (cad/v4 11.02 cm³).

train/assets: `import_urdf.py --cad v7 --variant r1` → `postprocess_usd.py` → `check_model.py --variant r1 --usd
build/20261113-210745_r1_419.0g`: **ALL PASS**.
