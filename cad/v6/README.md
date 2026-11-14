# cad/v6 — cad/v4 r1 with a battery tray for most 2S packs

- **Parent:** cad/v4 (frozen 2026-11-12 at 5a1e2bd), r1 only. Copied from cad/v4 without `out/`. cad/v5 (35° toe pad,
  frozen 2026-11-13 at 607e292 with train/v14) is **not** the parent: legs, feet, toe pad (18°), ankle range
  (−35 … +30°) and gait are cad/v4 r1's.
- **Why (user, 2026-11-13):** the battery is not chosen yet (2S LiPo of various sizes, or 2 × 18650). Design a tray that
  takes most usable packs; no holder: the pack is held with hook-and-loop straps (or foam tape).
- **Downstream:** none yet (a new train version would take its snapshot from here).

## What v6 changes

| Item | cad/v4 r1 | cad/v6 | Why |
|---|---|---|---|
| Battery placeholder | TATTU 2S 450 mAh, 16 × 61 × 15 mm, 37 g, long side fore-aft | **envelope 74 × 40 × 23 mm, long side across (X)**, 60 g (range 20–100 g) | packs up to 2S 1500 mAh LiPo or a 2S1P 18650 pack (~70 × 38 × 20 mm, ~100 g) fit; the 64 mm tray depth (fixed by the controller holes) cannot take a 65–75 mm pack fore-aft |
| Battery hold | 2 strap bars along Y at x = ±10.5 (also the lateral guide of the 16 mm pack) | **4 strap bridges along X** at y = ±29 (x 12–30 each side): two straps go fore-aft over the pack | any pack width up to 40 mm; the hook-and-loop pad on the floor + straps, no holder |
| Placement aids | — | engraved **centre line** along Y + **fore-aft ticks** every 5 mm (±15 mm) at the tray's sides | no hip roll: a lateral offset of the pack cannot be corrected, it must sit centred; the ticks set the fore-aft ballast position |
| Rail travel | ±10 mm | ±7 mm for the widest pack (narrower packs slide further) | the pack's edge stays 0.5 mm clear of the bridges |
| Controller standoffs | M3 × 25 (board bottom z 60.2) | **M3 × 30** (board bottom z 65.2) | 23 mm pack + 1 mm pad + 1.5 mm strap = z 60.7, 4.5 mm under the board |
| `mass_uncertainty` | 0.5 (±36.5 g of 73 g) | 0.42 (±40 g of 96 g = battery 20–100 g) | train/ randomization range for an unchosen pack |
| analysis | phase1b electronics × 0.5 / 1 / 1.5 | phase1b battery 20 / 60 / 100 g; new `analysis/battery.py` (train/v13 gait) | the pack's own mass range |
| Variants | r1 … r5 | r1 | development focus (user 2026-11-02, 2026-11-11) |

## Phase 1 — `analysis/phase1b.py` → `out/phase1b_report.md`; `analysis/battery.py` → `out/battery_report.md`

- **phase1b** (nominal fast gait 40 mm, 2.0 s, O4n; battery 20 / 60 / 100 g): pass. Planned ZMP 10.5 / 21.2 mm (m* 11.9),
  lean +1.3°, τ p99 hip / knee / ankle 0.099 / 0.059 / 0.066 N·m; battery region Δy −50 … +60 mm with m* 11.9 mm at
  every mass (the planner re-centres the pelvis path); standing static margin 14.5 / 48.0 mm at every mass; standing
  CoM height 122.3 / 131.6 / 139.3 mm; total 399 / 439 / 479 g.
- **battery.py** (the train/v13 gait on cad/v4 r1: S2Th4, 65 mm, 2.0 s; battery 20 / 37 / 60 / 100 g × 13 / 23 mm thick
  × Δy −7 / 0 / +7 mm): 20 of 24 pass. Planned ZMP 10.5 mm (m* 12.1) in every case and τ p99 ≤ 0.111 N·m (51 % of
  rated): the pack's mass does not limit the dynamic margin. The 4 failures are **body lean** 4.0–4.4° (user rule
  ≤ 4°) with ≥ 60 g at the rear end of the rail (Δy −7): the CoM moves back and the plan moves the pelvis forward.
  **Placement rule: packs of ≥ 60 g at Δy ≥ 0 (centre or forward, toward +Y).**

## Phase 2 — `build.py` → `out/model_report.md`

All checks pass: interference sweep (107 poses), battery envelope over the ±7 mm rail without overlap, hard stops,
symmetry, zero pose, switch-over 10°, build volume. **r1 443.0 g** with the 60 g placeholder (cad/v4 r1 419.5 g with the
37 g TATTU), standing CoM 131.7 mm. Tray checked by sections of `out/stl/tray_r1.stl`: centre line, ticks at ±40.5–44 mm
every 5 mm (longer at 0 and ±10), grid holes kept clear of the marks, four bridges (3 mm strap gap) at y = ±29.

train/assets: `import_urdf.py --cad v6 --variant r1`, `postprocess_usd.py`, `check_model.py` ALL PASS
(`build/20261113-153110_r1_443.0g`).

## Using the tray

1. Hook-and-loop pad on the floor (1 mm), pack on it with its long side across, centred on the engraved line.
2. Two hook-and-loop straps (≤ 15 mm wide), each under a front and a rear bridge (x = ±21), over the pack.
3. Fore-aft position from the ticks (5 mm pitch); packs ≥ 60 g at the centre or forward.
4. Up to 74 × 40 × 23 mm, 20–100 g; foam tape only as an anti-slip layer, not as the only hold.

---

# Inherited from cad/v4 (unchanged below unless stated above)

# cad/v4 — five robots with flat whole-sole wheel feet, support on the toe

- **Parent:** cad/v3 (frozen 2026-11-01 at d211aa2). Copied from cad/v3 without `out/`, `README.md`, `VERSION.yaml`.
- **Why (user, 2026-11-01):** after train/v9 the user judged none of cad/v3's feet acceptable: the sliding foot still
  looks heel-down, fwf14 / fwf19 feet are too long for the robot, and the body leans forward while sliding. Request:
  redesign the robot and the gait (only the control loop is carried over); **the support foot stands on its toe; the
  sliding foot keeps its whole sole parallel to the floor and as close to it as possible**; build five different
  robots, the shape needs no prior approval as long as each is stable and the gait meets the requirements.
- **User decision (2026-11-01):** rolling elements under the rear half of the sole may touch the floor; the sole plate
  never does.
- **Downstream:** train/v10.

## What the user saw in v3, measured

| v3 complaint | Cause (measured) | v4 |
|---|---|---|
| sliding heel looks down | wheels only under the forefoot: the sole pivots on them, heel 1.4–2 mm up but the sole tilted | wheels under the front **and** the rear of the sole: the sole sits on four wheels, parallel, 1.75 mm above the floor |
| feet too long | forefoot-only contact needs the CoM over the forefoot: toe 62–70 mm (foot 88–96 mm = 0.53 × leg) | foot 62–68 mm (0.34–0.36 × leg; v1 was 68 mm) |
| body leans forward | pelvis 45–64 mm ahead of the support foot (train/v9 pitch was only 0–2°: the lean was the pelvis position, the shins tilted forward) | pelvis over the midpoint of the ankles: mean lean +0.5 … +3.1° (1.6–9.9 mm) |

## Foot concept `fsw` (robot.yaml `concepts`)

- One-way wheels Ø 12 × 4 on a **front** and a **rear** axle (each a 3 mm hardened pin with an HF0306 needle clutch and
  two MR63ZZ in its own block). The sole plate lies flat 1.75 mm above the floor (the clutch seat with a 1 mm wall under
  it is the lowest body point; Ø 12 wheels are the smallest the clutch allows). Ahead of the front axle the underside
  rises toward the toe pad (clear of the switch posture).
- The foot pivots about the **front axle** onto the TPU toe pad at the tip (switch-over 10.0° measured on the solids; the
  rear wheels lift 3.5 mm by then). Toe pad 8 or 12 mm.
- Collisions: four wheel spheres (`{side}_wheel_in/out`, `{side}_rear_wheel_in/out`, new link `{side}_rear_wheel`,
  joint `{side}_rear_wheel_axle`), the toe pad, the flat sole box (`{side}_foot_sole`, printed PETG μ 0.4: a touch is
  visible in train/'s contact statistics) and the foot body.
- **Wheel set mass:** two clutched axles = 6.3 g of wheel links + 2.4 g of clutches / bearings per foot, above the 6 g
  guideline of cad/CLAUDE.md (one-way at both axles so neither end can roll forward; a free rear axle would save ~1 g).

## Phase 1 — `analysis/design.py` → `out/design_report.md`

Fast gait 2.0 s, step 40 mm, O4n timing; planned ZMP (LIPM, `dynamic.plan`) ≥ 10 mm inside the support polygon,
reachable, knee 15–30° at the back of the slide, torque p99 ≤ 0.216 N·m, standing static ≥ 10 mm, buildable
switch-over, **mean body lean ≤ 4°**, **foot ≤ 0.38 × leg**. Grid: thigh 80 / 88 × shank 72 / 80 × stance 56 / 66 / 74 ×
toe 40 / 43 / 46 × heel 18 / 22 × toe pad 8 / 12 × front axle at the buildable limit or 4 mm behind (288 designs).

Findings:
1. **The role swap binds.** With v3's swap (both feet at the switch angle: front wheels + pad edges) the support
   polygon shrinks to 11 mm and no design exceeded 6.8 mm. **v4 swap: the support comes down flat first ('transfer':
   both soles flat on all eight wheels, the longest support), then the old slider rises onto its toe** (`gait.yaml`
   half_cycle `fsw`). 70 of 288 designs then pass.
2. With no slack the even-speed LP reaches its margin by making the ZMP oscillate (as fwf19 did in v3); the plan now
   keeps 10.5 mm and spends the rest on an even CoM speed (`dynamic.M_SMOOTH = 10.5` in design.py).
3. Front axle position is set by buildability: the pad's rear edge must be ≥ 17.2 mm ahead of it (≤ 1° switch-angle
   change per 0.3 mm print error), so short toes leave a short flat support; toe 34 never passes.

## Phase 1B — `analysis/phase1b.py` → `out/phase1b_report.md` (link masses from the phase-2 solids)

| | r1 | r2 | r3 | r4 | r5 |
|---|---|---|---|---|---|
| Character | compact: v1–v3 legs, shortest foot | long thigh | long shank | wide stance | long thigh, mid stance, short heel |
| Thigh / shank / stance | 80 / 72 / 56 | 88 / 72 / 56 | 80 / 80 / 56 | 80 / 72 / 74 | 88 / 72 / 66 |
| Toe / heel / pad | 40 / 22 / 8 | 43 / 22 / 12 | 46 / 22 / 12 | 43 / 22 / 8 | 46 / 18 / 8 |
| Front / rear axle | +14 / −15 | +13 / −15 | +16 / −15 | +17 / −15 | +20 / −11 |
| Foot length / leg | 62 / 0.34 | 65 / 0.35 | 68 / 0.36 | 65 / 0.36 | 64 / 0.34 |
| Hip height (fast gait) | 176 | 184 | 182 | 174 | 182 mm |
| Planned ZMP margin fa / lat | 10.5 / 20.8 | 10.5 / 21.3 | 10.5 / 19.9 | 10.5 / 23.3 | 10.5 / 22.4 mm |
| Body lean mean (max) | +1.1° (12.1 mm) | +0.7° (10.5) | +0.5° (10.4) | +1.9° (13.5) | +3.1° (18.9) |
| Knee at the back of the slide | 20.3° | 20.9° | 27.9° | 26.5° | 23.7° |
| CoM speed CoV / peak acc. | 0.08 / 0.15 | 0.12 / 0.20 | 0.02 / 0.06 | 0.18 / 0.25 | 0.13 / 0.21 m/s² |
| τ p99 worst h / k / a | 0.09 / 0.05 / 0.06 | 0.10 / 0.05 / 0.06 | 0.10 / 0.06 / 0.07 | 0.08 / 0.06 / 0.06 | 0.09 / 0.05 / 0.07 N·m |
| Standing (feet flat, knees 25°) static fa / lat | 14.5 / 47.7 | 14.0 / 47.7 | 15.5 / 47.7 | 16.0 / 56.7 | 15.5 / 52.7 mm |
| Battery region | ±60 | ±60 | ±60 | ±60 | ±60 mm |
| Phase 1 | pass | pass | pass | pass | pass |

Standing is now **flat** (all eight wheels on the floor): the long flat support gives 14–16 mm, more than the switch
posture (8.5 mm).

## Phase 2 — `build.py` → `out/model_report.md`

All checks pass for r1 … r5 (interference sweep, hard stops, build volume, symmetry, zero pose, switch-over 10.0°,
electronics, mass / CoM vs phase 1, joint directions); URDF written. Mass 392.5 / 397.0 / 399.6 / 396.1 / 397.2 g.
train/assets: imported (`--cad v4 --variant all`), post-processed, `check_model` ALL PASS for all five.

## Electronics chosen (user, 2026-11-04) — cad/CLAUDE.md phase 2 step 13

| Item | Model | Size / mass | Mounting |
|---|---|---|---|
| Battery | TATTU ACE 2S 450 mAh 7.4 V 75C | 61 × 16 × 15 mm, 37 g (user) | flat on the tray floor, long side fore-aft, between two strap bars (x ±10.5); hook-and-loop pad + strap under the bars; slides ±10 mm and out to the front / back without tools |
| Controller | MANGO X4-RP2350B (serial-servo bus, IMU, power switch, XT30 6–14 V in, 5 V 6 A out on board) | holes 80 × 53 mm centre to centre, Ø3.45, one per corner (vendor drawing); outline 90 × 61 × 1.6 mm (user); 30 g **estimated** | 4 × M3 × 25 F-F nylon standoffs at (±40, ±26.5), M3 × 6 screws from below / above; modelled as the 90 × 61 × 1.6 PCB, bottom z 56.9 (components not modelled) |
| Removed placeholders | bus adapter, IMU, power switch (on the board) | −9 g | |

- Tray 88 × 60 → **90 × 64 mm** (≥ 3 mm edge around the standoff holes); the battery rail on posts is replaced by the
  two strap bars; grid holes next to the bars and standoffs are skipped. The tray overhangs the pelvis plate by 10 mm
  front / back (plate y ±22). URDF `base_link_tray` box now covers the tray + controller stack (same collision names).
- Electronics 50 → 73 g (+23 g, inside train/'s ±50 % randomisation), electronics CoM z 46 → 50 mm.
- Phase 1B rerun: all five pass; r1 ZMP 10.5 / 21.2 mm (was 10.5 / 20.8), τ p99 hip 0.095 N·m (was 0.090), standing
  14.5 mm; battery region r3 [-60, +30] mm (was +40), still covers the ±10 mm travel. gait.yaml keyframes not rewritten
  (the re-planned pelvis_y moved ≤ 0.6 mm).
- Phase 2 rerun: all checks pass. r1 **413.3 g** (was 392.5), standing CoM height 124.5 mm (was 119.0; board modelled as the bare 1.6 mm PCB).
- To weigh / measure on arrival: board outline, tallest part, mass; standoff mass; battery mass with leads.

## Fastener audit fixes (2026-11-04)

The screws are lumped masses, so the interference sweep never saw them; a hand audit on the solids found four
must-fix problems (measured on r1):

| # | Problem (measured) | Fix |
|---|---|---|
| 1 | hip-module M2.5 inserts 0.50 mm from the servo pocket (insert z 22.9–26.9 over the case top 24.5) | `hip_module.top_wall` 2.2 → 5.5, inserts M2.5 × 4 (`print.insert_m25_depth`) fully above the pocket: 1.50 mm floor; `insert_offset` 2.5 → 1.5: 2.20 mm side wall. Pelvis plate, tray and electronics +3.3 mm (plate z 30.2–33.2, tray floor 33.2–35.2, PCB bottom 60.2) |
| 2 | hip-module screw heads on the plate top overlapped the tray floor (24.9 mm³ each) | M2.5 × 6 flat-head (DIN 7991) screws in 90° countersinks Ø5.2 (`print.countersink_m25`): flush, 0 overlap |
| 3 | ankle-crank horn-screw heads (M2 socket Ø3.8 × 2.0) touched the rod at +30° dorsiflexion (0.00 mm; 0.34 at +25°) | the crank uses horn holes 45 / 135 / 225 / 270° (`structure.crank_horn_holes_deg`, the horn has 8 every 45°): min 2.49 mm over −35 … +30° |
| 4 | ankle pin M3 × 30 2.3 mm short of engaging the nylock | M3 × 35 (2.0 g) |

Also: wheel axles Ø3 × 45 hardened pins (`wheel_set.axle_length`, 2.5 g; 0.5 mm past each wheel face).

Recommended items, done 2026-11-05:

| # | Problem | Fix |
|---|---|---|
| 5 | ankle pin clamped the fork arms onto the MR63 outer rings / tongue faces (0.3 mm gaps, nothing in them) | a shim 3 × 4.5 × 0.3 in each gap (`structure.ankle.shim`): pin clamps fork + shims + inner rings only |
| 6 | linkage pin "M2 × 8 shoulder" did not exist at Ø2; its head (Ø3.8) and the crank face both sat on the MR52 shields | M2 × 6 socket head into the crank / lever insert, shim 2 × 3.5 × 0.3 under the head and in the rod gap (`structure.linkage.pin` / `shim`): grip 3.1 + 2.9 in the 3.5 mm crank, tip 0.6 inside |
| 7 | shank-cover M2 inserts 1.20 mm from the servo pocket, 1.40 mm outward | `cover_boss.insert_y` 13.0 → 13.8, `y_out` 16.0 → 17.4: 2.00 / 2.00 mm |
| 8 | TPU wheels only press-fitted on the round pin: they could slip (the clutch lock would not reach the floor) and nothing located the axle axially | PETG hub + NBR O-ring 8 × 2 tyre (Ø12 unchanged) + M2 × 2 grub screw under the O-ring (`wheel_set.hub` / `tyre` / `grub`); a shim 3 × 4.5 × 0.3 between each hub and its MR63 inner ring (`tyre_gap` 0.4 → 0.3) locates the axle |

The shim outer diameters lie between the inner-ring land and the outer ring's inner edge, estimated from the ball
size (1/32″) — not catalogue values; check with calipers before buying. Grub-screw hold on the hardened pin is an
estimate; grinding a small flat on the pin under the screw is the fallback.
Phase 2 rerun: all checks pass (hip roll pending); r1 419.5 g (standing CoM 125.7 mm), r3 426.5 g (+0.7 g each: shims, hubs, O-rings, grub screws vs the TPU wheels).
Phase 1B rerun after the +3.3 mm: all five pass, r1 unchanged (ZMP 10.5 / 21.2 mm, standing 14.5 mm). Phase 2 rerun: all checks pass; r1 418.8 g, r3 425.8 g (+5.5 g: taller hip modules, 45 mm axles, M3 x 35).

## What v4 changes in code

| File | Change |
|---|---|
| `config/robot.yaml` | concept `fsw` + r1 … r5; `variant_overrides` with thigh / shank / ankle height / stance / ankle range; `mass_estimate` per robot from the solids; collision name `rear_wheel`; thigh taper relative to the knee |
| `config/gait.yaml` | half cycle `fsw` (flat-first role swap) and r1 … r5 (planned pelvis keyframes), hip heights, flat standing |
| `params.py` | `activate` overrides the leg geometry too; `is_wheel2`, `axles`; `foot_cfg` for `wheel2` |
| `parts/foot.py`, `parts/hardware.py` | a wheel block, clutch and bearings per axle; flat sole underside |
| `parts/leg.py` | geometry read at call time (thigh / shank vary); shank cache keyed by its length |
| `parts/base.py`, `checks.py`, `urdf.py`, `build.py` (2026-11-04) | chosen electronics: tray with strap bars and standoff holes, standoff bodies, electronics check over the tray footprint, tray + controller collision box, mass budget line |
| `links.py`, `assembly.py`, `urdf.py`, `checks.py`, `build.py` | rear wheel link / joint / collisions; switch-over check with the rear wheels; one part set per robot |
| `analysis/kinematics.py`, `model.py` | `wheel2` foot; per-robot leg geometry and measured link masses |
| `analysis/design.py`, `phase1b.py`, `write_gait.py` | v4 phase 1 (sweep, body lean, proportion), phase 1B per robot, gait.yaml writer |

## Tempo plans for train/v13 (2026-11-11)

`analysis/tempo.py --v13` (env `TEMPO_V13_ONLY="tims:cycles:steps"` to restrict): r1 plans with longer slides and
shorter flat-first swaps (S1, S2, S3, H1, H2), trapezoidal slide speed (S2T, S2T1: keyframes `slide_acc`,
`slide_dec`), and lower-hip variants h2 / h4 / h6, merged into `out/analysis/tempo.json`. At 70 mm / 2.0 s every
feasible plan has a planned ZMP margin of 10.5 mm at slide_start; train/v13 measured 9.1–9.9 mm there and settled on
S2Th4 at 65 mm.

## Frozen (2026-11-12)

Frozen by the user (with train/v13). Next design: cad/v5.

## Used by train/v15 — Frozen (2026-11-13)

train/v15 trained the train/v13 gait on this model (battery ±40 g). No policy reached the ZMP margin ≥ 10 mm (best
9.9 mm, every dip at the role swap); see train/v15/README.md. Frozen by the user on 2026-11-13; development continues
on cad/v7 (cad/v4 r1 without the strap bars).
