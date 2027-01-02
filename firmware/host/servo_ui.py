"""Servo dashboard: live status of the 6 servos and manual control, in the browser.

    python3 servo_ui.py                  # real robot through firmware/bus_bridge on /dev/ttyACM0
    python3 servo_ui.py --sim            # simulated servos, no hardware
    then open http://localhost:8765

One background thread owns the bus and runs at ~50 Hz: SYNC READ of registers 40-70 of all servos, then a SYNC WRITE
of goal positions for the servos this program is driving. The browser only sends requests; every safety rule lives
here:
  - nothing is written at start-up; a servo already holding torque keeps its own goal until you touch it
  - a goal is never written to a servo whose torque is off (on the HD-1910 a goal write switches torque on)
  - torque on = hold the present position; targets are reached by ramping at <= max speed (default 30 deg/s)
  - targets are clamped to the soft limits of calibration.yaml once raw_zero and sign are set
  - STOP (Space in the page) = torque off on all servos (broadcast + each id); a servo at >= 60 C is switched off

Step 1 tools (HANDOFF.md), all run inside the bus thread:
  - EEPROM backup: read registers 0-70 of every servo twice, save to firmware/bench/servo_eeprom_original.yaml
    (never overwritten: later backups get a timestamped name). Read only.
  - Zero: record 1 s of positions with all torque off (robot held in the zero pose); after >= 3 samples, save the
    mean as raw_zero in calibration.yaml and the samples to firmware/bench/zero/.
  - Sign: set +1 / -1 per joint in calibration.yaml.
  - Stand test: ramp all joints (<= 30 deg/s) to the standing pose of handoff/data/params.json, hold 30 s, log to
    firmware/bench/stand_hold/; pass = every |error| < 2 deg and every servo < 50 C.

Whole-robot pose moves (stand test, Zero pose, gait start / end) are coordinated like the rule-based controller:
hip and knee move together along one minimum-jerk curve (peak joint speed <= the chosen speed) and each ankle is
computed from its leg's MEASURED hip and knee so the sole keeps its pitch (foot pitch = hip - knee + ankle, pelvis
level). Ramping every joint on its own at the same deg/s (the old way) leans the pelvis ~10 deg forward and moves the
CoM to +11.5 mm of the +14 mm front axle between the zero pose and the standing pose (cad/v7 r1 URDF, feet flat).

Moonwalk-ready pose (ready_pose.py): from the standing pose, slowly and statically stable, one foot rolls back
flat and the other rises onto its toe pad; "Back to standing pose" plays the same path backwards. The path is planned
with the cad/v7 r1 static model (CoM >= ~14 mm inside the support polygon at every sample); hip and knee follow it, the
ankles come from the measured hip and knee. Aborts (holding) on STOP / torque off / a servo missing 3 loops / IMU tilt
change > 20 deg (was 10 until 2026-12-23). Logs to firmware/bench/ready_pose/.

Slow (quasi-static) moonwalk, run stage by stage (slow_gait.py): from the L-toe ready pose, six stages per cycle
(1 toe foot down flat, 2 back foot up onto its toe, 3 front foot rolls back past it; then the same with the feet
swapped); the robot moves 2 x step back per cycle. Every sample keeps the CoM inside the support polygon (static
model, ~9 mm minimum at the default step 35 mm / toe 12 deg / hip 172 mm). "Next stage" runs one stage and holds;
"Undo" plays the last stage backwards (not a slide: the wheels do not roll forward); leaving to the standing pose is
possible from either ready pose (after stage 3 or 6). Same aborts and logging as the ready pose
(firmware/bench/slow_gait/).

Pose check (sag): with the robot standing on the floor, compares per joint the goal, the servo's own reading and
(through the IMU) the real pelvis pitch. IMU mount first: "Level" = 1 s gravity average in the zero pose on a flat
table (pelvis pitch 0 by definition); "Forward axis" = robot tilted forward by hand >= 8 deg (sets the pitch axis and
its sign: forward lean positive). Both are saved to calibration.yaml (imu_mount). Foot pitch of each leg (toe up +) =
pelvis pitch + hip - knee + ankle from the MEASURED joints; on a flat foot it should be 0, so its value is the sum of
zero errors and the compliance the encoders do not see (horn spline, printed parts). "Record" logs 5 s still or 20 s
while pushing the pelvis by hand to firmware/bench/pose_check/.

Continuous slow gait: the same planned stages joined into one path (no stop between stages): within each stage the
progress is (1 - j) x minimum jerk + j x constant speed, j = junction speed (0 = stop at every join, 1 = constant
speed through the joins). Starts and ends at a ready pose; "Stop at next ready pose" shortens the run to the next
ready pose (after stage 3 or 6). Same static plan, aborts and logging as the stage-by-stage mode; the IMU tilt
reference is reset at every stage join (as before, per stage).

Rule-based gait, ROBOT HUNG (feet in the air): rule_gait.py (train/v17 rule-based controller, no policy). Ramps to
the standing pose, holds 1 s, then plays the gait at 0.25x / 0.5x / 1x with the loop at 100 Hz: hip and knee from the
reference table, ankle from the measured hip and knee. Targets are clamped to the soft limits. Logs every loop to
firmware/bench/gait_hung/; aborts (servos keep their last goal) on STOP, torque off, >= 60 C, a servo missing for
3 loops, or a target jump > 12 deg in one loop. "Stop gait" ramps back to the standing pose.
"""

from __future__ import annotations

import argparse
import collections
import csv
import datetime as dt
import json
import math
import pathlib
import re
import statistics
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import yaml

import bisect

from ready_pose import plan as ready_plan
from slow_gait import STAGE_NAMES
from slow_gait import build_plan as slow_build_plan, build_glide_plan as slow_build_glide_plan
from slow_gait import build_mixed_plan as slow_build_mixed_plan
from rule_gait import JOINT_ORDER, RuleGait
import bench_tools
import static_model
from v21_ctrl import V21Runner   # train/v21 slow controller mode (needs numpy: moonwalk-host conda env)

HERE = pathlib.Path(__file__).resolve().parent
FIRMWARE = HERE.parent
CALIB = FIRMWARE / "calibration.yaml"
PARAMS = FIRMWARE / "handoff" / "data" / "params.json"
BENCH = FIRMWARE / "bench"
STATIC = HERE / "servo_ui"

DEG_PER_COUNT = 360.0 / 4096
BLOCK_ADDR, BLOCK_LEN = 40, 31  # registers 40..70
TEMP_CUTOFF_C = 60
INST_WRITE, INST_READ, INST_SYNC_READ, INST_SYNC_WRITE = 0x03, 0x02, 0x82, 0x83

STAND_SPEED_DPS = 30.0
STAND_SPEED_FACTORS = (1.0, 0.5, 0.25, 0.1)   # stand test ramp = factor x STAND_SPEED_DPS
STAND_HOLD_S = 30.0
STAND_PASS_ERR_DEG = 2.0
STAND_PASS_TEMP_C = 50
ZERO_SAMPLE_S = 1.0
ZERO_MIN_SAMPLES = 3
ZERO_EXPECTED_COUNTS = (2048, 82)  # HANDOFF: horn at mid travel, within one spline tooth (+-82 counts)

GAIT_PERIOD_S = 0.01             # 100 Hz loop while the gait runs (train/v17 control rate)
GAIT_SPEEDS = (0.25, 0.5, 1.0)
GAIT_MAX_JUMP_DEG = 12.0         # abort if a target moves more than this in one loop (1x needs <= 3.2 deg per 10 ms)
GAIT_MISS_LIMIT = 3              # consecutive loops a servo may miss before abort
GAIT_STEADY_S = 8.0              # gait time after which the reference table is periodic (2 s start-up + clock ease-in)
GAIT_SIM_P99_ERR = "2.7-3.4 deg per joint (sim, steady part, 1 tick later; HANDOFF step 4)"
GAIT_PASS_P99_DEG = 5.0          # HANDOFF step 4 hung pass at 1x
PLAY_CSV = FIRMWARE / "handoff" / "data" / "targets_100hz.csv"     # step 4: open-loop playback of the Q1 run
PLAY_LOG = FIRMWARE / "handoff" / "data" / "reference_log.npz"     # the same run's simulated joint angles
GAIT_SOURCES = ("rule", "playback")


def load_playback() -> dict:
    """targets_100hz.csv (deg) + the simulated measured q of the same run (reference_log.npz, rad -> deg)."""
    from rule_gait import load_npz
    rows = list(csv.DictReader(open(PLAY_CSV)))
    tgt = [[float(r[f"{n}_deg"]) for n in JOINT_ORDER] for r in rows]
    sim_q = None
    try:
        (sh, q) = load_npz(PLAY_LOG)["q"]
        sim_q = [[math.degrees(v) for v in q[i * sh[1]:(i + 1) * sh[1]]] for i in range(sh[0])]
    except (OSError, KeyError, ValueError):
        pass
    return {"targets": tgt, "sim_q": sim_q, "n": len(tgt)}

READY_DEFAULT = {"toe": "L", "back_mm": 30.0, "theta_deg": 14.0, "hip_mm": 174.0, "duration_s": 30.0}
READY_LIMITS = {"back_mm": (5.0, 40.0), "theta_deg": (4.0, 16.0), "hip_mm": (168.0, 176.0), "duration_s": (8.0, 180.0)}
READY_MAX_PEAK_DPS = 30.0        # refuse a duration that needs a faster joint
READY_START_TOL_DEG = 1.0        # commanded pose must be this close to the path start
READY_TILT_ABORT_DEG = 20.0      # IMU gravity direction change that aborts the move (user 2026-12-23: was 10)
READY_MISS_LIMIT = 3
TICK_WAIT_S = 0.03         # Wi-Fi: longest wait for the previous loop's TICK reply before a plain read
IMU_LOST_S = 0.2           # IMU read failures for this long (not one lost Wi-Fi packet) = IMU lost
# Link pause (user 2027-01-01, after a 1-2 s Wi-Fi outage at 15:12): while the bus does not answer, the control loop
# cannot run the move, so the servos hold their last goal. When the link is back, the move's clock is shifted by the
# outage, so the move resumes where it stopped instead of jumping ahead (path / slow-gait / pose moves: self.coord).
READY_BLEND_DEG = 3.0            # a path may start up to this far from where the robot is: the gap is blended out
SLOW_PLAY_MODELS = {   # body play the plan is made robust to (deg, + = body back; static_model.static_robust)
    "sym1": ((-1.0, 0.0, 1.0), "symmetric +-1 deg (both ankle linkages tight, from 2026-12-29)"),
    "back3": ((0.0, 3.0), "body back 0..+3 deg (loose L ankle, 2026-12-26)"),
    "none": ((0.0,), "none (nominal model)"),
    "mid": ((0.0, 1.0, 2.0), "body back 0..+2 deg (between back3 and sym1, from 2026-12-30)"),
    "mix": (None, "mixed: R-up half body back 0..+3, L-up half 0..+2 (moonwalk only; pelvis moves in the down stages)"),
    "mix2": (None, "mixed 2: R-up half body back 0..+2, L-up half symmetric +-1 (moonwalk only, from 2027-01-01)"),
    "fwd2": ((-2.0, -1.0, 0.0), "body forward 0..-2 deg (epoch C L-up half, from 2027-01-01)"),
    "mix3": (None, "mixed 3: R-up half body back 0..+2, L-up half body forward 0..-2 (moonwalk only, from 2027-01-01)"),
    "mix4": (None, "mixed 4: as mix3, but 3 R slide from the 0..+2 plan (pelvis ~8 mm forward by s 0.35; from 2027-01-01)")}
# mix halves (2026-12-30 01:01: the L-up half with sym1 tipped 3 deg back in L up; with back3 (12-29) it fell forward)
MIX_PLAY_A, MIX_PLAY_B = "back3", "mid"
# mixed models: (R-up half, L-up half). mix2 (user 2027-01-01, epoch C, no cables): with mix every L up fell forward at
# the L heel lift (3 of 3, s 0.18-0.20); with sym1 the L up passed the heel lift (fell later at s 0.72) but the R up
# swung 5-6 deg (dips to -3.6 deg) against ~3.5 with mix, so the R-up half takes "mid", between back3 and sym1.
SLOW_MIXES = {"mix": (MIX_PLAY_A, MIX_PLAY_B), "mix2": ("mid", "sym1"), "mix3": ("mid", "fwd2"), "mix4": ("mid", "fwd2")}
# mix4 (user 2027-01-01 18:3x, epoch C_battery_5v5): the play model "3 R slide" takes instead of the L-up half's, its
# pelvis blended in over s 0 .. MIX_R_SLIDE_BLEND_TO. Why: with mix3 every R slide (6 of 6) tipped BACK, the last two at
# s 0.40-0.45 (4.8 V and 5.5 V alike, so not the L-ankle voltage sag); the fwd2 pelvis in R slide is ~8 mm behind mid's
# and the L toe ankle drew ~200 against ~20-45 for the R toe ankle in 3 L slide (mid).
SLOW_MIX_R_SLIDE = {"mix4": "mid"}
MIX_R_SLIDE_BLEND_TO = 0.35
# mix3 (user 2027-01-01 17:2x): every L up so far fell FORWARD (mid half: at the heel lift, s 0.18; sym1 half: at
# s 0.62-0.72, also with slow_mid, so the pose, not the speed). fwd2 puts the whole L-up pelvis track ~4 mm further
# back (-73.5 -> -62.5 mm vs -69.2 -> -58.5) at the same margin (L up 7.8 mm, R slide 8.3 mm; 18 deg / 174 / D 40).
SLOW_PLAY_DEFAULT = "sym1"   # 2026-12-29: every L up with "back3" fell forward at the L heel lift; back3 moves the
#                              pelvis forward (L up margin at 3 deg forward 6.5 mm vs 9.3 mm with sym1)
SLOW_PLAN_PLAY_DEG = SLOW_PLAY_MODELS[SLOW_PLAY_DEFAULT][0]
PLAN_LOCK = threading.Lock()   # one plan at a time: static_model.PLAY_DEG is a module global (two overlapping Plan
#                                requests could mix two play settings in one plan)
SLOW_DEFAULT = {"D": 40.0, "theta": 18.0, "H": 174.0, "stage_s": 8.0,   # user 2027-01-01: panel defaults 18 deg / 174 mm / 8 s
                "pause_s": 2.0, "toe_model": "both",
                "gait": "moonwalk", "play_model": "mix4"}   # 2026-12-29: sym1 fell back at the end of R up
# 2026-12-26: plans are made robust to the ankle play (analysis/slow_gait_robust.md): the pelvis track maximises the
# worse margin of 0 and 3 deg of body-back play; 20 samples per stage (with 30 the robust track trips the 10 mm
# pelvis-jump check). D 40 / toe 10 / hip 174 is the best of the sweep (7.2 mm at 3 deg vs 1.3 for D 35 / 12 / 172).
SLOW_PLAN_N = 20
SLOW_OFFSET_HEADROOM_DEG = 0.5   # assist offsets never push an ankle goal closer than this to its soft limit
SLOW_CONT_DEFAULT = {"cycles": 2, "junction": 0.5}   # continuous slow gait
SLOW_CONT_JUNCTIONS = (0.0, 0.25, 0.5, 0.75, 1.0)   # joint-path speed kept at a stage join, as a fraction of the mean
SLOW_CONT_MAX_CYCLES = 50

# Slow-gait assists (user 2026-12-26, after the robot tipped back in "2 R up": the rising foot's toe pad, 19.5 mm
# ahead of the support foot's rear axle, was driven into the floor and levered the robot back over that axle).
#   comp  : ankle stop-short compensation from the encoder: on a FLAT foot (planned foot pitch |phi| <= 1 deg, faded out
#           by 3 deg) the goal sent to the servo is pushed past the target until the reading is within the dead band.
#   hover : in "2 X up" the toe of foot X is planned to hover hover_mm above the floor (ankle dorsiflexed by
#           hover_mm / TOE_LEVER_MM rad, ramped in over the first 30 % of the stage) and is let down again over the
#           first 30 % of the next stage (the slide), so the toe lands by gravity instead of being pushed down.
#   guard : in "2 X up", if the IMU pelvis lean moves more than guard_deg from the stage start, the stage pauses and the
#           rising ankle backs off 1 deg (at most 2 deg in all). It resumes once the lean has STOPPED changing
#           (|rate| < GUARD_STEADY_DPS for GUARD_STEADY_S: the robot settled into a new pose, e.g. the ~2 deg of ankle
#           play taken up when the heel lifts, user 2026-12-26); the next pause needs GUARD_RETRIGGER_DEG more than the
#           lean change at the last pause. Aborts (holding) beyond GUARD_ABORT_DEG, or if the lean is still changing
#           after GUARD_MAX_PAUSE_S.
#   pelvis: IMU loop in "2 X up" that holds the pelvis lean at its value at the stage start through BOTH ankles (the
#           same offset on both, so the feet keep their pitch and the closed chain is not strained): lean back ->
#           dorsiflex, which carries the heavy body forward over the feet (ankle strategy). Dead band PELVIS_DEADBAND_DEG,
#           <= PELVIS_MAX_RATE_DPS, |offset| <= PELVIS_LIMIT_DEG; runs while the guard pauses; the offset is kept (not
#           integrated) in the other stages and reset by Standing -> ready.
#           (Replaces the 'flat' loop of 2026-12-26 00:50, which kept the support foot flat by plantarflexing it and so
#           tipped the body further back: lean change -3 deg already at 28 % of R up, log 20261226_005259_2_R_up.)
#   land  : toe landing at the start of every slide (user 2026-12-26: at the start of "3 L slide" the R toe foot, still
#           hovering, was dragged FORWARD while the L foot stayed; the L foot only slid once the R toe bore weight).
#           The progress is held while the hover is taken out over LAND_S and the toe foot's ankle is brought to its
#           target by the stop-short compensation (which also runs on the toe foot for the rest of the slide); the
#           slide starts once that ankle is within LAND_ERR_DEG, at the latest after LAND_MAX_S. The IMU guard watches
#           the landing too (a pause holds the landing).
SLOW_ASSIST_DEFAULT = {"comp": True, "hover_mm": 1.0, "guard": True, "guard_deg": 3.0, "pelvis": False, "land": True,
                       "precheck": True, "glide_pelvis": False,
                       "hip_comp": True, "down_pelvis": True, "toe_press": True,
                       "slow_mid": True, "slide_slow": True, "flat_keep": True, "heel_down": True,
                       "up_flat": True, "up_back": True, "slide_fwd": True,
                       "slide_fwd_deg": 1.0, "lup_back": True, "lup_back_deg": 1.5,
                       "ltoe_bias": True, "ltoe_bias_deg": 1.25, "rup_back": False, "rup_back_deg": 1.0}
# rup_back off by default from 2027-01-02 02:xx (user): its one run (01:40) did not stop the R up tip (+2.5 deg with the
# body 1.3 deg further back) and, stacked with up_back, the R up then fell back 3.9 deg in its last 0.3 s
# rup_back (user 2027-01-02 01:3x): the mirror of lup_back for "2 R up" (same ramp LUP_BACK_IN, held to the end of the
# stage, faded over the next "3 L slide" toe landing; the L slide pre-check widens its back limit by it). Why: from
# 00:00 every R up tipped ~3 deg forward at s 0.62-0.66, where the R foot passes from its front axle onto its toe pad
# (4 of 4 paused 4.8-9.0 s by the guard; the 01:31 one tipped again in the pause, +8.9, aborted); up_back (<= 1 deg/s)
# reacts after a 0.2 s tip. 22:59-23:34 R ups never tipped.
# ltoe_bias (user 2027-01-02 00:1x, epoch C_L_ankle_free): whenever the L foot is the toe foot, its ankle goal is
# dorsiflexed by ltoe_bias_deg (toe less far down): ramped in over s LTOE_BIAS_IN of "2 L up", held through "3 R slide",
# faded over s 0..LTOE_BIAS_OUT of "1 L down". Part of the wanted goal, so comp does not wind it back. Why: on its pad
# the L ankle always stops 1.0-1.9 deg short of its goal at current 100-180 (R toe ankle on its pad: 0.4-0.7 deg, current
# 5-35), so the L ankle keeps pushing its toe into the floor and turns the body back about the feet (every L up with
# lup_back ended 2.7-3.1 deg back of the ready lean, the R slider toe up). The user saw the L toe pad sit further from
# its front wheel than the R one (photo, 2027-01-01): ~0.9 deg of contact angle per mm at 18 deg.
LTOE_BIAS_IN = (0.45, 0.75)
LTOE_BIAS_OUT = 0.5
# lup_back (user 2027-01-01 23:1x, epoch C_L_ankle_free): in "2 L up" both ankles plantarflex by lup_back_deg (the body
# turns back about the ankles, the same kind of offset as up_back), ramped in over s LUP_BACK_IN, held to the end of
# the stage, kept through the next "3 R slide" toe landing and faded there (slide_fwd comes in later, s 0.2-0.4). Why: after the L
# ankle link was freed (22:56) the L ankle tracks better and the robot stands ~1.5-2 deg further forward; at s 0.62,
# where the L foot passes from the front axle onto its toe pad, the lean was +0.5 deg (the L ups that did not tip
# forward were at -1..-2) and it tipped +3.7 deg forward (up_back, reacting after the fact, hit its 2.5 deg limit).
# The R slide pre-check discounts the back lean it asked for.
LUP_BACK_IN = (0.30, 0.55)
# up_back (user 2027-01-01, epoch C): in "2 X up", once the pelvis leans more than UP_BACK_DEADBAND_DEG FORWARD of its
# value at the stage start, both ankles plantarflex together (the same pelvis offset as the 'pelvis' loop, so the feet
# keep their pitch): the whole body turns back about the ankles. Forward only: a backward lean is never acted on (the
# two-way 'pelvis' loop of 2026-12-26 could not catch a backward tip). <= UP_BACK_MAX_RATE_DPS, <= UP_BACK_LIMIT_DEG
# beyond the offset the stage started with; kept into the next slide and faded there at SLIDE_PELVIS_FADE_DPS.
# Why: every R up of epoch C ended +1.3..+2.4 deg forward (7 of 10 past the +-1.5 slide pre-check) with mix, sym1 and
# mix2 alike; epoch B (PSU cable pulling back-left) ended +0.2..+1.3.
UP_BACK_DEADBAND_DEG = 0.75
UP_BACK_GAIN_PER_S = 1.0
UP_BACK_MAX_RATE_DPS = 1.0
UP_BACK_LIMIT_DEG = 2.5
# slide_fwd (user 2027-01-01 17:5x, gait-side before any rewiring): in "3 R slide" both ankles dorsiflex by
# R_SLIDE_FWD_DEG (the body turns forward about the ankles, ~4-5 mm at the pelvis), ramped in over the toe landing and
# out over s 0.8-1.0. Why: every R slide of epoch C with mix3 (4 of 4) tipped BACK within 0.25 s at s 0.11-0.26, and
# mix3 had moved the L-up half (L up + R slide) pelvis track 4 mm back to save the L up.
# From 2027-01-01 18:3x the size is the panel's slide_fwd_deg (default 0.75, off by default: with 1.5 the R slide first
# crept +6 deg forward, then still tipped back at s 0.40-0.45).
R_SLIDE_FWD_DEG = 1.5   # no longer used; see SLOW_ASSIST_DEFAULT["slide_fwd_deg"]
R_SLIDE_FWD_OUT_FROM = 0.8
# 2027-01-02: ramped in over s R_SLIDE_FWD_IN instead of the toe landing. With lup_back fading out AND slide_fwd coming in
# during the 2 s landing the body turned ~2.5 deg forward about the ankles just before the slide; the 00:00 R slide
# then tipped +8 deg forward at s 0.005-0.008 (L foot -14.7 -> -21). The back tips it was meant for start at s 0.35-0.40.
R_SLIDE_FWD_IN = (0.20, 0.40)
# measurement mode (training side's SIM_REPLAY_REPORT §4, 2026-12-31): in one chosen stage, freeze the move at given
# wall-clock seconds after the stage start (progress, assists and commands held; the 8 deg guard abort and the tilt
# abort stay on) so scales / an inclinometer can be read; snapshots average MEASURE_SNAP_S of readings
MEASURE_DEFAULT = {"on": False, "stage": "3 L slide", "stops_s": [2.0, 4.0]}
MEASURE_SNAP_S = 1.0
# pelvis off by default (2026-12-26 00:58: with the L foot unloaded it only lifted the L toe, lean still -8 deg)
SLOW_ASSIST_LIMITS = {"hover_mm": (0.0, 2.0), "guard_deg": (2.0, 8.0), "slide_fwd_deg": (0.0, 2.0), "lup_back_deg": (0.0, 3.0),
                      "ltoe_bias_deg": (0.0, 3.0), "rup_back_deg": (0.0, 3.0)}
TOE_LEVER_MM = 33.0          # toe pad front edge ahead of the ankle axis with the foot pitched -12..-14 deg (cad/v7 r1)
COMP_DEADBAND_DEG = 0.3      # |target - reading| left alone (resolution 0.088 deg)
COMP_GAIN_PER_S = 2.0        # compensation rate per deg beyond the dead band
COMP_MAX_RATE_DPS = 2.0
COMP_LIMIT_DEG = 3.0
COMP_LIMIT_SIDE_DEG = {"L": 4.0, "R": 4.0}   # 2026-12-31: R too (sat at 3.0 at the 15 deg toe, 23:57 run); 2026-12-30: L ankle comp sat at -3.0 through the R slide (R needed <= 1.4 in the L slide): larger L play
# stall guard on the ankle comp (user 2027-01-01 22:3x): at the end of 3 R slide (s 0.86-1.0) the L toe ankle stopped at
# -4.8 / -6.9 deg while the goal went on to -12 / -13.5: the comp wound to its -4 limit, the current read 260-300 (the
# highest of the gait), the L ankle supply fell to 3.8 V and the servo made a high metallic grinding noise; the lean
# stayed steady, so the missing degrees were not needed. Stalled = within STALL_WINDOW_S the wanted goal (plan + assists,
# comp excluded) moved >= STALL_GOAL_MOVE_DEG further away while the ankle moved < STALL_MOVE_DEG and the current reads
# >= STALL_CURRENT (a still goal, e.g. the 2 s toe landing at ~200, never counts). Then, for the rest of the stage, the
# comp stops winding that way and backs off STALL_BACKOFF_DEG at STALL_BACKOFF_DPS (never past zero), and the whole goal
# is held at most STALL_HOLD_ERR_DEG beyond the reading (pulled in at STALL_HOLD_IN_DPS, released at STALL_HOLD_OUT_DPS).
STALL_MOVE_DEG = 0.3
STALL_WINDOW_S = 1.0
STALL_GOAL_MOVE_DEG = 1.0
STALL_HOLD_ERR_DEG = 2.0
STALL_HOLD_IN_DPS = 4.0
STALL_HOLD_OUT_DPS = 1.0
STALL_CURRENT = 220          # current_unverified units (sign bit masked), L toe ankle in R slide ~200, stalled 260-300
STALL_BACKOFF_DEG = 1.0
STALL_BACKOFF_DPS = 1.0
GUARD_STEADY_DPS = 0.3        # lean rate counted as "settled" ...
GUARD_STEADY_S = 1.5          # ... for this long -> resume
GUARD_RATE_WINDOW_S = 0.5     # lean rate = change over this window (lean itself is low-passed ~0.1 s)
GUARD_RETRIGGER_DEG = 1.5
GUARD_ABORT_DEG = 8.0
GUARD_BACKOFF_DEG = 1.0
GUARD_BACKOFF_MAX_DEG = 2.0
GUARD_BACKOFF_RATE_DPS = 1.0
GUARD_MAX_PAUSE_S = 15.0
PELVIS_DEADBAND_DEG = 0.5
PELVIS_GAIN_PER_S = 2.0
PELVIS_MAX_RATE_DPS = 3.0
PELVIS_LIMIT_DEG = 5.0
ASSIST_CARRY_S = 2.0
SLOW_MID_STAGES = ("3 R slide",)   # slow_mid (user 2026-12-30): every R slide tipped back 6-9 deg within 1 s at s 0.54-0.63
SLOW_MID_FROM, SLOW_MID_TO = 0.4, 0.7   # (01:13, 01:18, 01:21, 01:29; fell twice): the pelvis passes behind the L ankle
# per-stage windows (user 2027-01-01, epoch C): every L up with the sym1 L-up half (3 of 3: 16:44, 17:12, 17:14) rocked
# back at s 0.50-0.64 (lean -1.3..-1.6, R front wheels up, R foot +3.6 deg) while the plan moved R hip -2.6 / R ankle
# +3.7 deg in ~1.1 s, then rebounded forward and fell at s 0.71-0.72
# 2027-01-02 (user): "2 R up" gets the same window as "2 L up". From 00:00 every R up tipped ~2.5-3.2 deg forward in
# ~0.2 s at s 0.62-0.66, where the R foot passes from its front axle onto its toe pad (4 paused 4.8-9.0 s, 01:31 aborted
# +8.9); the R up was the only up stage crossing that point at full plan speed.
SLOW_MID_STAGES = ("3 R slide", "2 L up", "2 R up")
SLOW_MID_WINDOWS = {"3 R slide": (SLOW_MID_FROM, SLOW_MID_TO), "2 L up": (0.45, 0.80), "2 R up": (0.45, 0.80)}
SLOW_MID_FACTOR = 3.0              # there (its torque reverses). Progress runs SLOW_MID_FACTOR times slower in this window,
SLOW_MID_RAMP = 0.05               # ramped in / out over SLOW_MID_RAMP of the stage at both edges
SLIDE_SLOW_FACTOR = 2.5          # slide_slow (user 2026-12-31): every slide stage runs this many times slower. The 8 s L slides
SLIDE_SLOW_RAMP = 0.05             # (00:10-00:22, 15/18 deg) all tipped forward with the slide jerking (ay std 0.032-0.052 g,
#                                    yaw up to 32 dps); the 20 s L slides and the stand -> ready R glide (6 mm/s, 0.017-0.031 g)
#                                    were smooth. Ramped in / out over SLIDE_SLOW_RAMP of the stage at both edges.
TOE_PRESS_TARGET_DEG = -11.0   # 2026-12-30 14:3x: -12 -> -11 (user: in the successful slides the toe foot stood on its front wheel AND the pad edge; past ~12 deg the front wheel lifts, pad alone tipped back at 14:07)
# toe press (user 2026-12-30: "the toe pad never touched; the support foot stood on its
R_SLIDE_TOE_PRESS_DEG = -15.0  # user 2027-01-01 17:3x: in "3 R slide" the L toe foot is pressed no steeper than this
#                                (both mix3 R slides tipped back in 0.25 s once the L foot reached -17.4 / -18.8 deg with
#                                the press at -2.3 / -3.4; the L slides hold the R toe at -17.5 median and stay at -theta)
TOE_PRESS_DEADBAND_DEG = 0.5   # front wheels only and slipped"): in a slide, after the toe landing, the toe foot's
TOE_PRESS_GAIN_PER_S = 1.0     # world pitch (IMU lean + measured joints) is pulled to this (pad starts to touch at
TOE_PRESS_MAX_RATE_DPS = 1.0   # 9.7 deg, front edge 1 mm into the floor at 12 deg; 00:22 L slide: R foot -7.4..-8.5
TOE_PRESS_LEAN_GATE_DEG = 0.5  # 2027-01-02: see the toe press block in _assist_offset
TOE_PRESS_LIMIT_DEG = 4.0      # deg in its first half) by extra plantarflexion of that ankle, 0..-LIMIT deg; held
#                                while the guard pauses, faded out over the first 30 % of that foot's next "down".
LAND_S = 2.0
LAND_MAX_S = 5.0
PRE_LEAN_FWD_DEG = 1.0     # pre-check before an "up" stage: refuse if the pelvis leans this much more forward than at
PRE_HEEL_DEG = 1.0         # the ready pose, or if either foot's heel is already up (world foot pitch < -this);
PRE_SLIDE_LEAN_DEG = 1.5   # 2026-12-31: 2.0 -> 1.5 (00:44 R slide started at -1.99 vs the L up start, tipped back). Before a slide: |lean - lean at the start of the up stage before it| (2026-12-30 01:01: L up
#                            ended 3.0 deg further back, the R slide then fell backward at s 0.33)
#                            2026-12-27 00:05 / 00:10: L up began at +1.3 / +2.2 deg vs the ready pose with the R foot at
#                            -1.8 / -2.0 deg (already rocked onto the front wheels after a failed L slide) and fell forward
HIP_COMP_FROM = 0.8        # slide / glide stages: from this progress the hips integrate out their stop-short error
HIP_COMP_DEADBAND_DEG = 0.3   # (2026-12-29 22:16: both hips ended the L slide ~1 deg short; finishing that 1 deg
HIP_COMP_GAIN_PER_S = 2.0     # in the hold afterwards tipped the robot 3.3 deg forward onto the L front wheel)
HIP_COMP_MAX_RATE_DPS = 1.0
HIP_COMP_LIMIT_DEG = 1.5
HIP_COMP_FADE = 0.2        # ... and the offset fades out over the first 20 % of the next stage
HIP_COMP_LEAN_STOP_DEG = 1.0  # 2026-12-30 00:22: at s 0.96 of "3 L slide" the pelvis pitched +4.5 deg forward in 1.5 s
HIP_COMP_RELEASE_DPS = 2.0    # with the hips on target; the full hip offset then pushed the hips 0.7-0.9 deg past it.
#                               Once the lean moved more than this from its value at the start of the comp window, the
#                               offset is released toward 0 at this rate (and no longer integrated) for that stage.
DOWN_PELVIS_DEADBAND_DEG = 0.75  # "1 X down": pull the pelvis lean back toward the pre-check reference of the next up
#                               stage (the start of X up, else the ready pose) through both ankles, beyond this band
#                               (2026-12-30 00:23: R down kept the +4.7 deg forward lean left by the L slide, so the
#                               pre-check refused L up at +2.5 deg). Same gain / rate / limit as the pelvis hold; the
#                               offset is kept (not integrated) through the following stages until the next down stage.
DOWN_PELVIS_FROM = 0.7      # 2026-12-30 13:35: the lean dips ~1.5 deg while the toe foot comes down (s 0.3-0.6) and
DOWN_PELVIS_HEEL_UP_DEG = 1.5  # 2026-12-31 (15 deg run, 1 R down): pulling back drove the offset to -5 and tilted both
#                               feet heel-up 4.4-4.8 deg instead of the body; no more pull back once a foot is this far
#                               below its planned pitch (world pitch - plan, heel up -)
DOWN_PELVIS_TOE_UP_DEG = 1.5   # recovers by itself; integrating that dip dorsiflexed both ankles 5 deg (limit) and left
#                               the L toe 5.9 deg up. Now: integrate only from s >= DOWN_PELVIS_FROM, only against the
#                               mirrored up-stage reference (never the ready pose: that is a toe pose), and never push
#                               further toward toe-up once a foot's world pitch exceeds DOWN_PELVIS_TOE_UP_DEG.
FLAT_KEEP_DEADBAND_DEG = 0.75   # flat_keep: in a slide, heel-up of the sliding foot (world pitch - plan) beyond this is
FLAT_KEEP_GAIN_PER_S = 1.0       # taken out by dorsiflexing that ankle (heel down, body back), at most this rate and
FLAT_KEEP_MAX_RATE_DPS = 1.0     # limit; kept to the end of the slide, faded out over the first 30 % of the next down
FLAT_KEEP_LIMIT_DEG = 3.0        # stage
HEEL_DOWN_FROM = 0.7             # heel_down: in "1 X down" from this progress, a foot whose heel is up by more than the
HEEL_DOWN_DEADBAND_DEG = 0.75    # dead band (world pitch - plan) is dorsiflexed (rear wheel down), at most this rate and
HEEL_DOWN_GAIN_PER_S = 1.0       # limit; kept into the next up stage and faded out over its first 30 %
HEEL_DOWN_MAX_RATE_DPS = 1.0
HEEL_DOWN_LIMIT_DEG = 3.0
SLIDE_PELVIS_FADE_DPS = 1.0  # 2026-12-31: the down pull's offset (both ankles) is kept through the up stage, then faded to 0
#                               at this rate from the start of the slide (its toe landing included); the toe press waits
#                               until it is 0. 00:44 / 00:46: a -2.6..-2.7 deg pull kept into the R slide, plus the toe
#                               press, tipped it back at its start. Clamping the pull to 1 deg behind the ready lean
#                               instead (00:52) left L up 0.9 deg further forward, and it tipped forward at s 0.09.
HOLD_LOG_HZ = 20.0         # the hold between slow-gait moves is logged too (until the next move, at most:)
HOLD_LOG_MAX_S = 120.0
LAND_ERR_DEG = 0.5         # an offset left from the previous move is faded out over this time


def cont_profile(tau: float, alpha: float) -> float:
    """Progress through one stage: alpha = 0 -> minimum jerk (stops at every join), 1 -> constant speed."""
    return (1.0 - alpha) * tau * tau * tau * (10 - 15 * tau + 6 * tau * tau) + alpha * tau


# (2026-12-31: the automatic switch to pad_only from 12 deg was removed. Every L slide planned with pad_only (00:07-00:34,
# 15/18 deg, 8 and 20 s) tipped forward at s 0.44-0.59, where the front-axle-only margin of the measured pose was -3..-5.5
# mm; the "both" plans (23:59, 00:03, 20 s) kept it at +6.7..+7.1 mm and finished. The real forward edge acts like the
# front axle even with the front wheel lifted.)
SLOW_TOE_MODELS = {"pad_only": "toe pad alone bears, front wheel lifted (use with toe 12-18 deg)",
                   "all": "robust: worst of toe pad, front axle and toe pad alone (front wheel lifted)",
                   "both": "robust: worse of toe pad and front axle", "pad": "toe pad bears (cad geometry)",
                   "axle": "front axle bears (conservative)"}
SLOW_LIMITS = {"D": (20.0, 40.0), "theta": (10.0, 18.0), "H": (170.0, 176.0), "stage_s": (8.0, 180.0),
               "pause_s": (0.0, 30.0)}

# Register names for the EEPROM backup. verified = used by servo_console on the HD-1910;
# the others follow the Feetech STS memory table and are unverified on this servo.
# step 3: step response (one servo, robot hung) and Kp from sag (gravity load of the robot itself)
STEP_AMP_COUNTS = 200            # HANDOFF: +200 counts (17.6 deg) and back
STEP_REPS = 30                   # each way
STEP_POLL_S = 0.5                # poll the one servo as fast as possible after each command
STEP_DWELL_S = 0.3               # normal loop between steps (UI, STOP, temperature)
STEP_MAX_TEMP_C = 55
# ankle friction test (user 2027-01-01 23:4x): the user loosens the L ankle link screws bit by bit and wants the load
# without a whole gait cycle. Each ankle in turn sweeps a slow triangle of +-FRIC_AMP_DEG around its present target at
# FRIC_SPEED_DPS for FRIC_CYCLES cycles (the rest hold). Robot HUNG / held with the feet in the air, so the ankle carries
# only the foot: the current while turning (and its swing between the two directions) is then mostly friction.
FRIC_AMP_DEG = 8.0
FRIC_SPEED_DPS = 10.0
FRIC_CYCLES = 3
FRIC_SETTLE_S = 0.5
FRIC_SKIP_S = 0.3           # after each reversal: not counted (the servo catches up)
KP_SETTLE_S = 2.0                # after a pose is reached
KP_CAP_S = 2.0                   # capture length
KP_TILT_ABORT_DEG = 12.0         # standing sequence: IMU gravity change from the start that aborts


def _kp_pose(**kw):
    q = {f"{s}_{n}": 0.0 for s in "LR" for n in ("hip_pitch", "knee_pitch", "ankle_pitch")}
    q.update(kw)
    return q


def _kp_stand(k, o):             # both legs: knee k, hip k/2 + o, ankle so the soles stay flat (pelvis level)
    h = k / 2 + o
    return _kp_pose(**{f"{s}_{n}": v for s in "LR" for n, v in (("hip_pitch", h), ("knee_pitch", k), ("ankle_pitch", k - h))})


def _kp_hung_leg(s):
    out = [(f"{s} hip {h:+d}", _kp_pose(**{f"{s}_hip_pitch": h})) for h in (30, 60, 85, 60, 30, 0, -25, 0)]
    out += [(f"{s} knee {k}", _kp_pose(**{f"{s}_knee_pitch": k})) for k in (45, 90, 45, 0)]
    out += [(f"{s} hip +85 knee 45", _kp_pose(**{f"{s}_hip_pitch": 85, f"{s}_knee_pitch": 45})), (f"{s} zero", _kp_pose())]
    return out


# poses screened with the model (CoM >= 4 mm inside the wheel axles, ankle inside its soft limit)
KP_SEQ = {
    "hung": [("zero", _kp_pose())] + _kp_hung_leg("L") + _kp_hung_leg("R"),
    "standing": [(f"knee {k} offset {o:+d}", _kp_stand(k, o)) for k, o in
                 ((10, 0), (10, 8), (10, -3), (25, -3), (25, 0), (25, 8), (40, -3), (40, 0), (40, 8), (55, 4),
                  (55, 8), (40, 4), (25, 4), (10, 4), (10, 0))],
}
SAG_DURATIONS = (5.0, 20.0)       # pose check: still record / push test (hand pushes the pelvis gently back and forth)
SAG_AVG_S = 1.0                   # IMU averaging for the level / forward-axis captures
SAG_MIN_AXIS_TILT_DEG = 8.0       # the forward tilt for the axis capture must be at least this

REG_NAMES = {
    0: ("firmware_major", False), 1: ("firmware_minor", False), 3: ("servo_major", False), 4: ("servo_minor", False),
    5: ("id", True), 6: ("baud", False), 7: ("return_delay", False), 8: ("status_return_level", False),
    9: ("min_angle_limit_lo", False), 10: ("min_angle_limit_hi", False), 11: ("max_angle_limit_lo", False),
    12: ("max_angle_limit_hi", False), 13: ("max_temperature", False), 14: ("max_voltage", False),
    15: ("min_voltage", False), 16: ("max_torque_lo", False), 17: ("max_torque_hi", False), 18: ("phase", True),
    19: ("unload_condition", False), 20: ("led_alarm", False), 21: ("p_eeprom", False), 22: ("d_eeprom", False),
    23: ("i_eeprom", False), 24: ("min_start_force_lo", False), 25: ("min_start_force_hi", False),
    26: ("cw_dead_band", False), 27: ("ccw_dead_band", False), 28: ("protect_current_lo", False),
    29: ("protect_current_hi", False), 30: ("angular_resolution", False), 31: ("position_offset_lo", False),
    32: ("position_offset_hi", False), 33: ("mode", True), 34: ("protect_torque", False), 35: ("protect_time", False),
    36: ("overload_torque", False), 37: ("speed_p", False), 38: ("overcurrent_time", False), 39: ("speed_i", False),
    40: ("torque_enable", True), 41: ("acceleration", True), 42: ("goal_position_lo", True),
    43: ("goal_position_hi", True), 46: ("goal_speed_lo", True), 47: ("goal_speed_hi", True),
    48: ("torque_limit_lo", True), 49: ("torque_limit_hi", True), 50: ("running_p", True), 51: ("running_d", True),
    55: ("eeprom_lock", True), 56: ("present_position_lo", True), 57: ("present_position_hi", True),
    62: ("present_voltage", True), 63: ("present_temperature", True), 65: ("status", True),
}


def calib_set(name: str, key: str, value) -> None:
    """Change one value of one joint line in calibration.yaml, keeping the comments."""
    text = CALIB.read_text()
    if value is None:
        s = "null"
    elif isinstance(value, float):
        s = f"{value:.1f}"
    else:
        s = str(value)
    pat = re.compile(rf"^(\s*{re.escape(name)}:\s*\{{.*?\b{key}:\s*)([^,}}]+)", re.M)
    new, n = pat.subn(lambda m: m.group(1) + s, text)
    if n != 1:
        raise RuntimeError(f"calibration.yaml: could not find {name}.{key}")
    CALIB.write_text(new)


def imu_mount_load() -> dict | None:
    m = (yaml.safe_load(CALIB.read_text()) or {}).get("imu_mount")
    if not m or not m.get("level_g") or not m.get("pitch_axis"):
        return None
    return {"level_g": [float(v) for v in m["level_g"]], "pitch_axis": [float(v) for v in m["pitch_axis"]],
            "date": m.get("date"), "chip": m.get("chip", "BMI270")}   # mounts saved before 2026-12-25: BMI270


def calib_block_save(key: str, block: str) -> None:
    """Replace the top-level `key:` block of calibration.yaml (with the comment lines directly above it) by `block`
    (its comments + `key:` + indented lines), appended at the end; every other line stays as it is."""
    lines = CALIB.read_text().split("\n")
    while True:
        i = next((n for n, l in enumerate(lines) if l.startswith(f"{key}:")), None)
        if i is None:
            break
        j = i + 1
        while j < len(lines) and (lines[j].startswith((" ", "\t")) or lines[j] == "" and j + 1 < len(lines)
                                  and lines[j + 1].startswith((" ", "\t"))):
            j += 1
        k = i
        while k > 0 and lines[k - 1].startswith("#"):
            k -= 1
        del lines[k:j]
    # comment headers of this block left over from older versions (no key line under them any more)
    tag = {"imu_mount": "# IMU mount (pose check", "imu_accel_cal": "# IMU accelerometer six-face"}.get(key)
    if tag:
        out, skip = [], False
        for l in lines:
            if l.startswith(tag):
                skip = True
                continue
            if skip and l.startswith("#   "):
                continue
            skip = False
            out.append(l)
        lines = out
    text = "\n".join(lines).rstrip("\n")
    while "\n\n\n" in text:
        text = text.replace("\n\n\n", "\n\n")
    CALIB.write_text(text + "\n\n" + block.rstrip("\n") + "\n")


def imu_mount_save(m: dict) -> None:
    f = lambda v: "[" + ", ".join(f"{x:.5f}" for x in v) + "]"
    calib_block_save("imu_mount", (
        "# IMU mount (pose check, servo_ui.py): the IMU chip's own axes, unit vectors; chip = which IMU it was taken with.\n"
        "#   level_g: gravity reaction with the robot in the zero pose on a flat table (pelvis pitch 0 by definition)\n"
        "#   pitch_axis: rotation axis of a forward tilt; forward lean of the pelvis = positive about it\n"
        f"imu_mount:\n  chip: '{m.get('chip') or 'unknown'}'\n  level_g: {f(m['level_g'])}\n  pitch_axis: {f(m['pitch_axis'])}\n"
        f"  date: '{m['date']}'\n"))


ACC_FACES = ("+x", "-x", "+y", "-y", "+z", "-z")
ACC_CAL_S = 1.5                  # averaging time per face
ACC_CAL_MAX_GYRO_DPS = 3.0       # the IMU must be still during a face capture
ACC_CAL_MIN_AXIS_G = 0.85        # the face's axis must carry most of gravity (face within ~30 deg of vertical)
ACC_FIT_MIN_POINTS = 9           # ellipsoid fit (any orientations) needs at least this many still poses
ACC_FIT_COVER_G = 0.5            # ... and on every axis one pose reading > +0.5 g and one < -0.5 g


def acc_ellipsoid_fit(pts):
    """Axis-aligned ellipsoid through still readings: A x^2 + B y^2 + C z^2 + D x + E y + F z = 1 (linear least
    squares), then offset o = -D / 2A and scale s = sqrt(G / A) with G = 1 + A ox^2 + B oy^2 + C oz^2."""
    rows = [[x * x, y * y, z * z, x, y, z] for x, y, z in pts]
    M = [[sum(r[i] * r[j] for r in rows) for j in range(6)] + [sum(r[i] for r in rows)] for i in range(6)]
    for c in range(6):                                   # Gauss-Jordan with partial pivoting
        p = max(range(c, 6), key=lambda r: abs(M[r][c]))
        if abs(M[p][c]) < 1e-12:
            raise ValueError("poses do not span all axes")
        M[c], M[p] = M[p], M[c]
        for r in range(6):
            if r != c:
                k = M[r][c] / M[c][c]
                M[r] = [a - k * b for a, b in zip(M[r], M[c])]
    A, B, C, D, E, F = (M[i][6] / M[i][i] for i in range(6))
    if min(A, B, C) <= 0:
        raise ValueError("fit is not an ellipsoid (poses too similar)")
    off = [-D / (2 * A), -E / (2 * B), -F / (2 * C)]
    G = 1 + A * off[0] ** 2 + B * off[1] ** 2 + C * off[2] ** 2
    return off, [math.sqrt(G / A), math.sqrt(G / B), math.sqrt(G / C)]


def acc_cal_load() -> dict | None:
    m = (yaml.safe_load(CALIB.read_text()) or {}).get("imu_accel_cal")
    if not m or not m.get("offset_g") or not m.get("scale"):
        return None
    return {"chip": m.get("chip"), "offset_g": [float(v) for v in m["offset_g"]], "scale": [float(v) for v in m["scale"]],
            "date": m.get("date"), "residual_g": m.get("residual_g"), "method": m.get("method"),
            "n_points": len(m.get("points") or []) or len(m.get("faces") or {})}


def acc_cal_save(c: dict) -> None:
    f = lambda v, n=5: "[" + ", ".join(f"{x:.{n}f}" for x in v) + "]"
    calib_block_save("imu_accel_cal", (
        "# IMU accelerometer six-face calibration (servo_ui.py), the chip's own axes: corrected = (raw - offset_g) / scale.\n"
        "#   points: mean raw readings (g) of still poses (six faces and / or any orientations); residual_g = max ||corrected| - 1|\n"
        f"imu_accel_cal:\n  chip: '{c.get('chip') or 'unknown'}'\n  method: '{c['method']}'\n  offset_g: {f(c['offset_g'])}\n"
        f"  scale: {f(c['scale'])}\n  residual_g: {c['residual_g']:.4f}\n  date: '{c['date']}'\n"
        "  points:\n" + "".join(f"    - {{label: '{lab}', g: {f(p, 4)}}}\n" for lab, p in c["points"])))


def _unit(v):
    n = math.sqrt(sum(x * x for x in v))
    return [x / n for x in v] if n > 1e-9 else None


def _cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def _dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def lean_side(acc, mount: dict):
    """(forward lean, side tilt) of the pelvis in deg from one accelerometer reading; None if not usable."""
    g = _unit(acc)
    if not g or not mount or not mount.get("level_g") or not mount.get("pitch_axis"):
        return None
    g0, ax = mount["level_g"], mount["pitch_axis"]
    side = math.degrees(math.asin(max(-1.0, min(1.0, _dot(g, ax)))))
    gp = [x - _dot(g, ax) * a for x, a in zip(g, ax)]
    lean = math.degrees(math.atan2(_dot(_cross(g0, gp), ax), _dot(g0, gp)))
    return lean, side


def rel(path: pathlib.Path) -> str:
    try:
        return str(path.relative_to(FIRMWARE.parent))
    except ValueError:
        return str(path)


def stamp() -> str:
    return dt.datetime.now().strftime("%Y%m%d_%H%M%S")


def dec_sm(v: int, bit: int = 15) -> int:
    m = 1 << bit
    return -(v & (m - 1)) if v & m else (v & (m - 1))


def enc_sm(v: int) -> int:
    return (0x8000 | (-v & 0x7FFF)) if v < 0 else (v & 0x7FFF)


def parse_block(b: bytes) -> dict:
    """Registers 40..70. Names from servo_console (verified on the HD-1910) unless marked '_unverified'."""
    g = lambda a: b[a - BLOCK_ADDR]
    g16 = lambda a: b[a - BLOCK_ADDR] | (b[a - BLOCK_ADDR + 1] << 8)
    return {
        "torque": g(40), "acc": g(41), "goal": dec_sm(g16(42)), "goal_speed": dec_sm(g16(46)),
        "torque_limit": g16(48), "p": g(50), "d": g(51), "lock": g(55),
        "pos": dec_sm(g16(56)), "speed": dec_sm(g16(58)),
        "load_unverified": dec_sm(g16(60), 10), "voltage": g(62) / 10, "temp": g(63), "status": g(65),
        "moving_unverified": g(66), "current_unverified": g16(69),
    }


# ===== bus back-ends =====
class RealBus:
    def __init__(self, port: str, ids: list[int]):
        from bridge import open_bridge, servo_packet
        self.br, self.pkt, self.ids = open_bridge(port), servo_packet, ids
        self.imu = None
        # Wi-Fi: one TICK per loop (goal write + servo read + IMU read in one datagram), sent at the END of the loop
        # without waiting; the next loop's read_all collects the reply (the round trip overlaps the loop's sleep).
        # No reply within TICK_WAIT_S: a plain read instead (a lost goal write is replaced by the next loop's).
        self.combined = port.startswith("udp:")
        self._tick_pending = False
        self._tick_imu = None

    def imu_init(self) -> dict:
        """Auto-detect the IMU on I2C0: MPU-6050 / 6500 family (WHO_AM_I 0x75), else BMI270 (CHIP_ID 0x00 = 0x24),
        at address 0x68 then 0x69."""
        import bmi270
        import mpu6050
        for addr in (0x68, 0x69):
            who = self.br.i2c_read(addr, 0x75, 1)
            if who is not None and who[0] in mpu6050.WHO_AM_I_OK:
                self.imu = mpu6050.MPU6050(self.br.i2c_write, self.br.i2c_read, addr)
                break
            cid = self.br.i2c_read(addr, 0x00, 1)
            if cid is not None and cid[0] == bmi270.CHIP_ID:
                self.imu = bmi270.BMI270(self.br.i2c_write, self.br.i2c_read, addr)
                break
        else:
            self.imu = None
            raise OSError("no IMU answers at 0x68 / 0x69 (MPU-6050/6500 WHO_AM_I or BMI270 CHIP_ID)")
        info = self.imu.init()
        info.setdefault("chip", "BMI270" if isinstance(self.imu, bmi270.BMI270) else "MPU-6050")
        info["addr"] = f"0x{addr:02X}"
        return info

    def i2c_scan(self) -> list[dict]:
        """Every 7-bit address 0x08-0x77 on I2C0 that acknowledges a 1-byte read of register 0x00, with its
        register 0x00 and WHO_AM_I (0x75) values."""
        out = []
        for a in range(0x08, 0x78):
            r = self.br.i2c_read(a, 0x00, 1)
            if r is not None:
                w = self.br.i2c_read(a, 0x75, 1)
                out.append({"addr": f"0x{a:02X}", "reg00": f"0x{r[0]:02X}", "who_am_i": None if w is None else f"0x{w[0]:02X}"})
        return out

    def imu_read(self) -> dict:
        if self.imu is None:
            raise OSError("IMU not initialised")
        if self._tick_imu is not None:
            d, self._tick_imu = self._tick_imu, None
            return self.imu.parse(d)
        return self.imu.read()

    def imu_temp(self) -> float:
        return self.imu.read_temp()

    def _read_pkt(self) -> tuple[bytes, int]:
        return (self.pkt(0xFE, INST_SYNC_READ, bytes([BLOCK_ADDR, BLOCK_LEN]) + bytes(self.ids)),
                (6 + BLOCK_LEN) * len(self.ids))

    def _goal_pkt(self, goals: dict[int, int]) -> bytes:
        if not goals:
            return b""
        par = bytes([42, 2])
        for sid, g in goals.items():
            v = enc_sm(g)
            par += bytes([sid, v & 0xFF, v >> 8])
        return self.pkt(0xFE, INST_SYNC_WRITE, par)

    def tick(self, goals: dict[int, int]) -> None:
        """Wi-Fi loop exchange, sent without waiting: goals out; servo block + IMU burst come back."""
        from bridge import CMD_TICK
        rpkt, rexp = self._read_pkt()
        burst = getattr(self.imu, "BURST", None) if self.imu is not None else None
        i2c = (self.imu.addr, burst[0], burst[1]) if burst and hasattr(self.imu, "parse") else None
        self.br.send_nowait(CMD_TICK, self.br.tick_payload(self._goal_pkt(goals), rpkt, rexp, 8, i2c))
        self._tick_pending = True

    def read_all(self) -> dict[int, dict]:
        self._tick_imu = None
        if self._tick_pending:
            self._tick_pending = False
            p = self.br.recv_pending(TICK_WAIT_S)
            if p is not None:
                _, rx, self._tick_imu = self.br.tick_parse(p)
                return self._parse_block_reply(rx)
        pkt, expect = self._read_pkt()
        _, _, rx = self.br.raw(pkt, expect=expect, timeout_ms=8)
        return self._parse_block_reply(rx)

    def _parse_block_reply(self, rx: bytes) -> dict[int, dict]:
        out, i = {}, 0
        while i + 4 < len(rx):
            if rx[i] != 0xFF or rx[i + 1] != 0xFF:
                i += 1
                continue
            sid, ln = rx[i + 2], rx[i + 3]
            end = i + 4 + ln
            if end > len(rx):
                break
            if (~sum(rx[i + 2 : end - 1]) & 0xFF) == rx[end - 1] and ln == BLOCK_LEN + 2:
                out[sid] = parse_block(rx[i + 5 : end - 1])
                i = end
            else:
                i += 1
        return out

    def write_goals(self, goals: dict[int, int]) -> None:
        if not goals:
            return
        self.br.raw(self._goal_pkt(goals), expect=0)

    def write_u8(self, sid: int, addr: int, val: int) -> None:
        expect = 0 if sid == 0xFE else 6
        self.br.raw(self.pkt(sid, INST_WRITE, bytes([addr, val])), expect=expect)

    def read_range(self, sid: int, addr: int, n: int) -> bytes | None:
        return self.br.read_reg(sid, addr, n)

    def read_static(self, sid: int) -> dict:
        b = self.br.read_reg(sid, 0, 40)
        if b is None:
            return {}
        return {"mode": b[33], "phase": b[18], "id_reg": b[5],
                "min_angle_unverified": b[9] | (b[10] << 8), "max_angle_unverified": b[11] | (b[12] << 8),
                "raw_0_39": b.hex()}


class SimBus:
    """First-order servos with a speed limit, for UI work without hardware."""

    def __init__(self, ids: list[int]):
        self.s = {i: {"pos": 1900.0 + 60 * i, "goal": 1900 + 60 * i, "torque": 0, "temp": 28.0} for i in ids}
        self.t = time.perf_counter()

    def _step(self):
        now = time.perf_counter()
        dt, self.t = now - self.t, now
        for v in self.s.values():
            if v["torque"]:
                err = v["goal"] - v["pos"]
                step = max(-4096 * 1.2 * dt, min(4096 * 1.2 * dt, err * min(1, 25 * dt)))
                v["spd"] = step / dt if dt else 0
                v["pos"] += step
                v["temp"] += (0.02 * abs(err) / 50 - 0.01) * dt
            else:
                v["spd"] = 0
            v["temp"] = max(28.0, v["temp"])

    def read_all(self):
        self._step()
        return {i: {"torque": v["torque"], "acc": 0, "goal": v["goal"], "goal_speed": 0, "torque_limit": 1000,
                    "p": 32, "d": 40, "lock": 1, "pos": int(round(v["pos"])), "speed": int(v["spd"]),
                    "load_unverified": int(v["torque"] * (v["goal"] - v["pos"]) * 3), "voltage": 6.1,
                    "temp": int(v["temp"]), "status": 0, "moving_unverified": int(abs(v["spd"]) > 5),
                    "current_unverified": int(abs(v["spd"]) / 20)} for i, v in self.s.items()}

    def write_goals(self, goals):
        for i, g in goals.items():
            self.s[i]["goal"], self.s[i]["torque"] = g, 1

    def write_u8(self, sid, addr, val):
        if addr == 40:
            for i in (self.s if sid == 0xFE else [sid]):
                self.s[i]["torque"] = val

    def read_static(self, sid):
        return {"mode": 4, "phase": 0x34, "id_reg": sid, "sim": True}

    def imu_init(self):
        return {"chip": "sim", "chip_id": "0x00", "sim": True}

    def i2c_scan(self):
        return [{"addr": "0x68", "reg00": "0x00", "who_am_i": "0x70", "sim": True}]

    def imu_read(self):
        import random
        t = time.perf_counter()
        ax, ay = 0.05 * math.sin(t), 0.29
        acc = [ax + random.gauss(0, 0.001), ay + random.gauss(0, 0.001), 0.94 + random.gauss(0, 0.001)]
        gyr = [-0.13 + random.gauss(0, 0.08), -0.65 + random.gauss(0, 0.08), 0.14 + random.gauss(0, 0.08)]
        n = math.sqrt(sum(a * a for a in acc))
        return {"acc_g": acc, "gyr_dps": gyr, "acc_norm_g": n, "tilt_x_deg": math.degrees(math.atan2(acc[1], acc[2])),
                "tilt_y_deg": math.degrees(math.atan2(-acc[0], math.hypot(acc[1], acc[2])))}

    def imu_temp(self):
        return 25.7

    def read_range(self, sid, addr, n):
        self._step()
        mem = bytearray(71)
        mem[5], mem[6], mem[18], mem[33], mem[12], mem[11] = sid, 0, 0x34, 4, 0x0F, 0xFF
        v = self.s[sid]
        p = int(round(v["pos"]))
        mem[40], mem[50], mem[51], mem[56], mem[57], mem[62], mem[63] = v["torque"], 32, 40, p & 0xFF, p >> 8, 61, int(v["temp"])
        sp = enc_sm(int(v.get("spd", 0)))
        mem[58], mem[59] = sp & 0xFF, sp >> 8
        return bytes(mem[addr : addr + n])


# ===== controller =====
class Controller:
    def __init__(self, bus, joints: list[dict], stand_deg: dict[str, float], period: float = 0.02):
        self.bus, self.joints, self.period = bus, joints, period
        self.stand_deg = stand_deg
        self.ids = [j["id"] for j in joints]
        self.lock = threading.Lock()
        self.queue: collections.deque = collections.deque()
        self.max_speed_dps = 30.0
        self.state: dict[int, dict] = {}
        self.cmd: dict[int, float | None] = {i: None for i in self.ids}     # ramped goal (counts), None = not driven
        self.target: dict[int, float | None] = {i: None for i in self.ids}  # where the ramp is heading
        self.static: dict[int, dict] = {}
        self.events: collections.deque = collections.deque(maxlen=40)
        self.loop_hz = 0.0
        self.bus_errors = 0
        self.running = True
        self.connected = False
        self.link_down_t0 = None      # loop time of the first failed read of the current outage
        self.link_outages = []        # [{t, gap_s, move}] this session
        # step 1 tools
        self.eeprom: dict = {"status": "not done"}
        self.zero_acc: dict | None = None          # running 1 s sample
        self.zero_samples: list[dict] = []          # finished samples: {id: mean counts}
        self.zero_result: dict | None = None
        self.test: dict | None = None               # stand test
        self.pose_move: str | None = None           # name of a whole-robot pose move in progress (speed capped)
        self.coord: dict | None = None              # coordinated (foot-flat) pose move in progress
        # IMU (BMI270 on I2C0, IMU's own axes)
        self.imu: dict = {"ok": False, "info": None, "error": "not initialised", "data": None, "temp": None,
                          "gyro_bias_dps": [0.0, 0.0, 0.0], "rate_hz": 0.0, "errors": 0}
        self.imu_next_try = 0.0
        self.imu_bias_acc: dict | None = None       # running gyro-bias average
        self.imu_n = 0
        self.acc_cal: dict = {"cal": acc_cal_load(), "faces": {}, "free": [], "cap": None, "active": False}
        # pose check (sag)
        self.sag: dict = {"mount": imu_mount_load(), "avg": None, "rec": None, "last": None, "acc_f": None}
        # rule-based gait (hung)
        self.gait_ctl = RuleGait()
        self.gait: dict | None = None
        self.play: dict | None = None               # step 4 playback table (loaded on first use)
        # moonwalk-ready pose
        self.ready: dict = {"state": "standing?", "plan": None, "preview": None, "params": dict(READY_DEFAULT),
                            "last": None}
        # slow moonwalk: pos = index of the next stage (0 = at the L-toe ready pose, 3 = at the R-toe ready pose)
        self.slow: dict = {"plan": None, "preview_error": None, "params": dict(SLOW_DEFAULT), "pos": None,
                           "state": "not started", "auto": 0, "next_t": None, "done": [], "last": None,
                     "cont": dict(SLOW_CONT_DEFAULT), "assist": dict(SLOW_ASSIST_DEFAULT), "measure": dict(MEASURE_DEFAULT, stops_s=list(MEASURE_DEFAULT["stops_s"])), "lean_ready": None, "precheck": None, "up_lean": {},
                     "adj": self._assist_fresh()}
        # step 3 bench: step response and Kp from sag
        self.steptest: dict | None = None
        self.fric: dict | None = None
        self.fric_last: list = []
        self.step_last: dict | None = None
        self.step_runs: list = []
        self.kp: dict = {"caps": [], "seq": None, "cap": None, "last": None}
        # train/v21 slow controller (replaces the slow-gait plan and assists while it runs; see v21_ctrl.py)
        self.v21 = V21Runner(self, lean_side, BENCH, rel, stamp, {k: globals()[k] for k in (
            "READY_MISS_LIMIT", "READY_TILT_ABORT_DEG", "DEG_PER_COUNT", "GAIT_MAX_JUMP_DEG", "GUARD_ABORT_DEG",
            "GUARD_RATE_WINDOW_S", "GUARD_STEADY_DPS", "GUARD_STEADY_S", "GUARD_RETRIGGER_DEG", "GUARD_MAX_PAUSE_S",
            "STALL_MOVE_DEG", "STALL_WINDOW_S", "STALL_GOAL_MOVE_DEG", "STALL_HOLD_ERR_DEG", "STALL_HOLD_IN_DPS",
            "STALL_HOLD_OUT_DPS", "STALL_CURRENT", "COMP_DEADBAND_DEG")})

    def log(self, msg: str) -> None:
        self.events.appendleft({"t": time.strftime("%H:%M:%S"), "msg": msg})

    # --- calibration helpers ---
    @staticmethod
    def calibrated(j: dict) -> bool:
        return j.get("raw_zero") is not None and j.get("sign") is not None

    def limits(self, j: dict) -> tuple[float, float]:
        if not self.calibrated(j):
            return 0.0, 4095.0
        a, b = (j["raw_zero"] + j["sign"] * d / DEG_PER_COUNT for d in j["soft_limit_deg"])
        return max(0.0, min(a, b)), min(4095.0, max(a, b))

    def to_counts(self, j: dict, deg: float) -> float:
        return j["raw_zero"] + j["sign"] * deg / DEG_PER_COUNT

    def to_deg(self, j: dict, counts: float) -> float:
        return j["sign"] * (counts - j["raw_zero"]) * DEG_PER_COUNT

    def joint(self, sid: int) -> dict:
        return next(j for j in self.joints if j["id"] == sid)

    def set_target(self, sid: int, goal: float) -> None:
        lo, hi = self.limits(self.joint(sid))
        clamped = min(hi, max(lo, goal))
        if clamped != goal:
            self.log(f"ID {sid}: target clamped to limit")
        self.target[sid] = clamped

    # --- commands from the web thread ---
    def submit(self, cmd: dict) -> None:
        self.queue.append(cmd)

    def _apply(self, c: dict) -> None:
        act, sid = c.get("action"), c.get("id")
        if act == "stop":
            self.bus.write_u8(0xFE, 40, 0)
            for i in self.ids:
                self.bus.write_u8(i, 40, 0)
                self.cmd[i] = self.target[i] = None
            self.slow.update(auto=0, next_t=None)
            if self.coord and "u" in self.coord:
                self._ready_abort("STOP pressed")
            self.coord = None
            self._abort_test("STOP pressed")
            self._abort_gait("STOP pressed")
            if self.steptest:
                self.steptest["queue"] = []
                self._step_save("aborted: STOP")
            if self.kp["seq"] or self.kp["cap"]:
                self._kp_abort("STOP pressed")
            self.v21.abort("STOP pressed")
            self.log("STOP: torque off on all servos")
        elif act == "torque":
            if not c.get("on"):
                self._abort_test(f"ID {sid} torque off")
                self._abort_gait(f"ID {sid} torque off")
            self._torque(int(sid), bool(c.get("on")))
        elif act == "torque_all":
            for i in self.ids:
                self._torque(i, True)
        elif act in ("target", "nudge", "hold"):
            sid = int(sid)
            st = self.state.get(sid)
            if not st or not st["torque"] or self.cmd[sid] is None:
                self.log(f"ID {sid}: turn torque on first (move ignored)")
                return
            if self.test and self.test["phase"] in ("moving", "holding"):
                self.log("stand test running: manual moves ignored (STOP to abort)")
                return
            if self.v21.active():
                self.log("v21 controller running: manual moves ignored (End it or STOP)")
                return
            if self.gait_active():
                self.log("gait running: manual moves ignored (Stop gait or STOP)")
                return
            if self.coord:
                self.log(f"{self.coord['label']} in progress: manual moves ignored (STOP to abort)")
                return
            if self.steptest or self.kp["seq"]:
                self.log("bench test running: manual moves ignored (Abort or STOP)")
                return
            if act == "hold":
                goal = st["pos"]
            elif act == "nudge":
                goal = (self.target[sid] if self.target[sid] is not None else st["pos"]) + float(c["counts"])
            else:
                goal = float(c["counts"])
            self.set_target(sid, goal)
        elif act == "max_speed":
            self.max_speed_dps = max(1.0, min(200.0, float(c["value"])))
            self.log(f"max speed {self.max_speed_dps:.0f} deg/s")
        elif act == "eeprom_backup":
            self._eeprom_backup()
        elif act == "zero_sample":
            self._zero_start()
        elif act == "zero_clear":
            self.zero_samples, self.zero_acc = [], None
            self.log("zero samples cleared")
        elif act == "zero_save":
            self._zero_save()
        elif act == "set_sign":
            self._set_sign(int(sid), c.get("sign"))
        elif act == "stand_test":
            self._stand_start(float(c.get("speed", 1.0)))
        elif act == "imu_init":
            self._imu_init()
        elif act == "i2c_scan":
            if self.coord or self.gait_active() or (self.test and self.test.get("phase") == "moving") or self.steptest:
                self.log("I2C scan refused: a move is running (the scan holds the control loop for ~1 s)")
                return
            t = time.perf_counter()
            try:
                found = self.bus.i2c_scan()
                self.imu["scan"] = {"found": found, "at": dt.datetime.now().isoformat(timespec="seconds"), "error": None}
                self.log(f"I2C0 scan (GP20 SDA / GP21 SCL, 0x08-0x77) in {time.perf_counter() - t:.1f} s: "
                         + (", ".join(f"{f['addr']} (WHO_AM_I {f['who_am_i']})" for f in found) if found
                            else "no device answers (check SDA/SCL, VCC, GND and the connector)"))
            except Exception as e:  # noqa: BLE001
                self.imu["scan"] = {"found": None, "at": dt.datetime.now().isoformat(timespec="seconds"), "error": str(e)}
                self.log(f"I2C scan failed: {e}")
        elif act == "acc_face":
            face = c.get("face")
            if face not in ACC_FACES + ("free",):
                self.log(f"accel calibration: unknown face {face}")
            elif not self.imu["ok"]:
                self.log("accel calibration: IMU not running")
            elif self.acc_cal["cap"]:
                self.log("accel calibration: a capture is running")
            else:
                self.acc_cal["cap"] = {"face": face, "t_end": time.perf_counter() + ACC_CAL_S, "acc": [0.0] * 3,
                                       "n": 0, "gmax": 0.0}
                self.log(f"accel calibration: capturing " + ("a pose" if face == "free" else f"IMU {face} up") +
                         f" for {ACC_CAL_S:g} s, keep it still")
        elif act == "acc_clear":
            self.acc_cal.update(faces={}, free=[], cap=None)
            self.log("accel calibration: captured faces cleared")
        elif act == "acc_compute":
            self._acc_compute()
        elif act == "acc_off":
            self.acc_cal["cal"] = None
            self.log("accel calibration: switched off until restart (calibration.yaml unchanged; a new compute "
                     "overwrites it)")
        elif act == "imu_zero_gyro":
            if self.imu["ok"]:
                self.imu_bias_acc = {"t_end": time.perf_counter() + 1.0, "sum": [0.0, 0.0, 0.0], "n": 0}
            else:
                self.log("IMU not running: gyro zero ignored")
        elif act in ("sag_level", "sag_axis"):
            if not self.imu["ok"]:
                self.log("pose check: IMU not running")
            elif act == "sag_axis" and not (self.sag["mount"] or {}).get("level_g"):
                self.log("pose check: capture Level first (zero pose on a flat table)")
            else:
                self.sag["avg"] = {"kind": act[4:], "t_end": time.perf_counter() + SAG_AVG_S, "sum": [0.0] * 3, "n": 0}
                self.log(f"pose check: averaging IMU for {SAG_AVG_S:g} s ({act[4:]}), keep the robot still")
        elif act == "sag_record":
            self._sag_record(c)
        elif act == "sag_cancel":
            if self.sag["rec"]:
                self._sag_save("cancelled")
        elif act == "go_zero":
            self._go_pose("zero pose", {j["name"]: 0.0 for j in self.joints})
        elif act == "gait_start":
            self._gait_start(float(c.get("speed", 0.25)), float(c.get("duration_s", 60)), str(c.get("source", "rule")))
        elif act == "gait_stop":
            self._gait_stop()
        elif act == "ready_go":
            self._ready_start(c, back=False)
        elif act == "ready_back":
            self._ready_start(c, back=True)
        elif act.startswith("measure_"):
            self._measure_action(c)
        elif act.startswith("v21_"):
            self.v21.action(c)
        elif act.startswith("slow_"):
            if self.v21.active() and c.get("action") not in ("slow_assist", "slow_plan"):
                self.log("slow gait refused: the v21 controller is running (Stop / End it first)")
                return
            self._slow_action(c)
        elif act == "step_start":
            self._step_start(c)
        elif act == "fric_start":
            self._fric_start(c)
        elif act == "fric_abort":
            if self.fric:
                self.fric["queue"] = []
                self._fric_finish("aborted")
        elif act == "step_abort":
            if self.steptest:
                self.steptest["queue"] = []
                self._step_save("aborted")
        elif act == "kp_seq":
            self._kp_seq_start(c)
        elif act == "kp_capture":
            self._kp_capture_start(str(c.get("mode", "hung")), str(c.get("label") or "manual"))
        elif act == "kp_abort":
            self._kp_abort("aborted")
        elif act == "kp_clear":
            if self.kp["seq"] or self.kp["cap"]:
                self.log("Kp: running, abort first")
            else:
                self.kp["caps"] = []
                self.log("Kp: captures cleared")
        elif act == "kp_drop":
            if self.kp["caps"] and not self.kp["cap"]:
                self.log(f"Kp: dropped capture '{self.kp['caps'].pop()['label']}'")
        elif act == "kp_fit":
            self._kp_fit_save()

    def _torque(self, sid: int, on: bool) -> None:
        st = self.state.get(sid)
        if on:
            if not st or not st.get("ok"):
                self.log(f"ID {sid}: no data, torque not enabled")
                return
            pos = st["pos"]
            self.bus.write_goals({sid: pos})  # goal = present position first, so nothing jumps
            self.bus.write_u8(sid, 40, 1)
            self.cmd[sid] = self.target[sid] = float(pos)
            self.log(f"ID {sid}: torque ON, holding {pos}")
        else:
            self.bus.write_u8(sid, 40, 0)
            self.cmd[sid] = self.target[sid] = None
            self.log(f"ID {sid}: torque OFF")

    # --- EEPROM backup (read only) ---
    def _eeprom_backup(self) -> None:
        servos, problems = {}, []
        for j in self.joints:
            sid = j["id"]
            reads = []
            for _ in range(2):
                a, b = self.bus.read_range(sid, 0, 40), self.bus.read_range(sid, 40, 31)
                reads.append(None if a is None or b is None else a + b)
            if None in reads:
                problems.append(f"ID {sid}: no reply")
                continue
            same = reads[0][:40] == reads[1][:40]
            if not same:
                problems.append(f"ID {sid}: registers 0-39 differ between the two reads")
            mem = reads[0]
            fields = {}
            for addr, (name, verified) in REG_NAMES.items():
                fields[addr] = {"name": name, "value": mem[addr], "verified_on_hd1910": verified}
            servos[sid] = {
                "joint": j["name"],
                "hex_0_70_read1": reads[0].hex(),
                "hex_0_70_read2": reads[1].hex(),
                "regs_0_39_identical": same,
                "decoded": {
                    "id": mem[5], "mode": mem[33], "phase": f"0x{mem[18]:02X}",
                    "min_angle_limit_unverified": mem[9] | (mem[10] << 8),
                    "max_angle_limit_unverified": mem[11] | (mem[12] << 8),
                    "position_offset_unverified": mem[31] | (mem[32] << 8),
                    "running_p_d": [mem[50], mem[51]], "torque_limit": mem[48] | (mem[49] << 8),
                    "eeprom_lock": mem[55],
                },
                "registers": fields,
            }
        st0 = next(iter(self.state.values()), {})
        doc = {
            "description": "HD-1910 register backup before any change (HANDOFF step 1). Registers 0-70, read twice. "
                           "Restore from hex_0_70_read1. Names marked verified_on_hd1910: false follow the "
                           "Feetech STS table and are unverified on this servo.",
            "date": dt.datetime.now().isoformat(timespec="seconds"),
            "conditions": {"supply": "bench PSU via buck module", "servo_voltage_V": st0.get("voltage"),
                           "bus": "1 Mbps via firmware/bus_bridge"},
            "problems": problems,
            "servos": servos,
        }
        BENCH.mkdir(parents=True, exist_ok=True)
        path = BENCH / "servo_eeprom_original.yaml"
        if path.exists():
            path = BENCH / f"servo_eeprom_{stamp()}.yaml"
        path.write_text(yaml.safe_dump(doc, sort_keys=False, allow_unicode=True, width=120))
        rel_path = rel(path)
        self.eeprom = {"status": "done" if not problems else "done with problems", "path": rel_path,
                       "problems": problems, "n": len(servos)}
        self.log(f"EEPROM backup: {len(servos)} servos -> {rel_path}" + (f" ({'; '.join(problems)})" if problems else ""))

    # --- zero ---
    def _zero_start(self) -> None:
        if self.zero_acc:
            return
        missing = [i for i in self.ids if not self.state.get(i, {}).get("ok")]
        on = [i for i in self.ids if self.state.get(i, {}).get("torque")]
        if missing or on:
            self.log(f"zero sample refused: {'no reply ' + str(missing) if missing else ''}"
                     f"{' torque on ' + str(on) if on else ''} (all torque must be off)")
            return
        self.zero_acc = {"t_end": time.perf_counter() + ZERO_SAMPLE_S, "vals": {i: [] for i in self.ids}}

    def _zero_step(self) -> None:
        z = self.zero_acc
        if not z:
            return
        if any(self.state.get(i, {}).get("torque") for i in self.ids):
            self.zero_acc = None
            self.log("zero sample aborted: torque came on")
            return
        for i in self.ids:
            st = self.state.get(i)
            if st and st.get("ok"):
                z["vals"][i].append(st["pos"])
        if time.perf_counter() >= z["t_end"]:
            sample = {}
            for i, v in z["vals"].items():
                if not v:
                    self.zero_acc = None
                    self.log(f"zero sample failed: no data from ID {i}")
                    return
                sample[i] = {"mean": statistics.fmean(v), "min": min(v), "max": max(v), "n": len(v)}
            self.zero_samples.append(sample)
            self.zero_acc = None
            self.log(f"zero sample {len(self.zero_samples)} recorded: "
                     + ", ".join(f"{i}:{s['mean']:.1f}" for i, s in sample.items()))

    def _zero_save(self) -> None:
        n = len(self.zero_samples)
        if n < ZERO_MIN_SAMPLES:
            self.log(f"zero not saved: {n} sample(s), need {ZERO_MIN_SAMPLES}")
            return
        result, warnings = {}, []
        for j in self.joints:
            i = j["id"]
            means = [s[i]["mean"] for s in self.zero_samples]
            mean = statistics.fmean(means)
            spread = max(means) - min(means)
            result[j["name"]] = {"id": i, "raw_zero": round(mean, 1), "samples": [round(m, 1) for m in means],
                                 "spread_counts": round(spread, 1), "spread_deg": round(spread * DEG_PER_COUNT, 2)}
            c, tol = ZERO_EXPECTED_COUNTS
            if abs(mean - c) > tol:
                warnings.append(f"{j['name']} raw_zero {mean:.0f} is more than {tol} counts from {c}")
        for j in self.joints:
            r = result[j["name"]]
            calib_set(j["name"], "raw_zero", r["raw_zero"])
            j["raw_zero"] = r["raw_zero"]
        out = BENCH / "zero"
        out.mkdir(parents=True, exist_ok=True)
        path = out / f"zero_{stamp()}.json"
        path.write_text(json.dumps({"date": dt.datetime.now().isoformat(timespec="seconds"),
                                    "pose": "zero pose (legs straight, soles flat on a board), torque off, held by hand",
                                    "sample_s": ZERO_SAMPLE_S, "joints": result, "warnings": warnings,
                                    "raw_samples": self.zero_samples}, indent=2))
        self.zero_result = {"joints": result, "warnings": warnings, "path": rel(path)}
        self.zero_samples = []
        self.log(f"raw_zero saved to calibration.yaml (mean of {n}); max spread "
                 f"{max(r['spread_deg'] for r in result.values()):.2f} deg" + (f"; {len(warnings)} warning(s)" if warnings else ""))

    def _set_sign(self, sid: int, sign) -> None:
        if sign not in (1, -1, None):
            return
        j = self.joint(sid)
        if self.cmd[sid] is not None:
            self.log(f"ID {sid}: sign not changed while driven — torque off first")
            return
        calib_set(j["name"], "sign", sign)
        j["sign"] = sign
        self.log(f"{j['name']} (ID {sid}): sign = {sign}")

    # --- IMU ---
    def _imu_init(self) -> None:
        try:
            info = self.bus.imu_init()
            self.imu.update(ok=True, info=info, error=None)
            self.log(f"IMU ready: {info.get('chip')} (id {info.get('chip_id')}, I2C {info.get('addr', '?')}), "
                     f"init {info.get('init_s', 0)} s")
            self._imu_mount_check(info)
        except Exception as e:  # noqa: BLE001
            self.imu.update(ok=False, error=str(e))
            self.log(f"IMU init failed: {e}")
        self.imu_next_try = time.perf_counter() + 3.0

    def _imu_mount_check(self, info: dict) -> None:
        """A pose-check mount taken with another IMU chip is not valid: drop it (calibration.yaml keeps it until the
        next Level / Forward axis capture overwrites it)."""
        M = self.sag.get("mount") if hasattr(self, "sag") else None
        chip = info.get("chip")
        if M and chip and chip != "sim" and M.get("chip") and M["chip"] != chip:
            self.sag["mount"] = None
            self.log(f"pose check: IMU mount was taken with {M['chip']}, now {chip}: redo Level + Forward axis")

    def _acc_cal_valid(self) -> bool:
        cal, chip = self.acc_cal["cal"], (self.imu.get("info") or {}).get("chip")
        return bool(cal and chip and cal.get("chip") == chip)

    def _acc_points(self) -> list:
        return [(f"face {k}", v) for k, v in self.acc_cal["faces"].items()] + \
            [(f"pose {n + 1}", v) for n, v in enumerate(self.acc_cal["free"])]

    def _acc_compute(self) -> None:
        F = self.acc_cal["faces"]
        P = self._acc_points()
        pts = [p for _, p in P]
        cover = all(any(p[i] > ACC_FIT_COVER_G for p in pts) and any(p[i] < -ACC_FIT_COVER_G for p in pts)
                    for i in range(3))
        if len(pts) >= ACC_FIT_MIN_POINTS and cover:
            try:
                off, sc = acc_ellipsoid_fit(pts)
            except ValueError as e:
                self.log(f"accel calibration: fit failed ({e}); add poses in other orientations")
                return
            method = f"ellipsoid fit, {len(pts)} poses"
        elif all(k in F for k in ACC_FACES):
            off, sc = [], []
            for i, ax in enumerate("xyz"):
                up, dn = F["+" + ax][i], F["-" + ax][i]
                off.append((up + dn) / 2)
                sc.append((up - dn) / 2)
            method = "six faces"
        else:
            need = [ax for i, ax in enumerate("xyz") if not (any(p[i] > ACC_FIT_COVER_G for p in pts)
                                                             and any(p[i] < -ACC_FIT_COVER_G for p in pts))]
            self.log(f"accel calibration: need all six faces, or >= {ACC_FIT_MIN_POINTS} poses (have {len(pts)}) with "
                     f"every axis both up and down" + (f" (missing: {', '.join(need)} up or down)" if need else ""))
            return
        bad = [f"{ax}: scale {s:.3f}, offset {o:+.3f} g" for ax, s, o in zip("xyz", sc, off)
               if not (0.85 <= s <= 1.15) or abs(o) > 0.2]
        if bad:
            self.log("accel calibration refused (implausible): " + "; ".join(bad))
            return
        res = max(abs(math.sqrt(sum(((p[i] - off[i]) / sc[i]) ** 2 for i in range(3))) - 1.0) for p in pts)
        chip = (self.imu.get("info") or {}).get("chip")
        cal = {"chip": chip, "offset_g": off, "scale": sc, "residual_g": res, "points": P, "method": method,
               "n_points": len(pts), "date": dt.datetime.now().isoformat(timespec="seconds")}
        try:
            acc_cal_save(cal)
        except OSError as e:
            self.log(f"accel calibration: could not save: {e}")
            return
        self.acc_cal["cal"] = cal
        self.log(f"accel calibration saved ({method}): offset " + ", ".join(f"{v:+.4f}" for v in off) + " g, scale " +
                 ", ".join(f"{v:.4f}" for v in sc) + f"; worst |g| after correction {res * 1000:.1f} mg")
        if self.sag.get("mount"):
            self.sag["mount"] = None
            self.log("pose check: IMU mount was taken with uncorrected readings: redo Level + Forward axis")

    def _imu_step(self, t0: float) -> None:
        if not self.imu["ok"]:
            if t0 >= self.imu_next_try:   # retry quietly, e.g. after the IMU lost power
                try:
                    info = self.bus.imu_init()
                    self.imu.update(ok=True, info=info, error=None)
                    self.log(f"IMU ready again: {info.get('chip')}")
                    self._imu_mount_check(info)
                except Exception as e:  # noqa: BLE001
                    self.imu["error"] = str(e)
                self.imu_next_try = t0 + 3.0
            return
        try:
            d = self.bus.imu_read()
            if self.imu_n % 50 == 0:
                self.imu["temp"] = self.bus.imu_temp()
        except Exception as e:  # noqa: BLE001
            # a lost packet / NACK: keep the last sample; the IMU counts as lost only after IMU_LOST_S of failures
            self.imu["glitches"] = self.imu.get("glitches", 0) + 1
            if self.imu.get("fail_t0") is None:
                self.imu["fail_t0"] = t0
            if t0 - self.imu["fail_t0"] < IMU_LOST_S:
                return
            self.imu["errors"] += 1
            self.imu.update(ok=False, error=f"read failed for {t0 - self.imu['fail_t0']:.2f} s: {e}", fail_t0=None)
            self.log(f"IMU read failed for {IMU_LOST_S:g} s: {e} (retrying every 3 s)")
            self.imu_next_try = t0 + 3.0
            return
        self.imu["fail_t0"] = None
        self.imu_n += 1
        raw = list(d["acc_g"])
        d["acc_raw_g"] = raw
        A = self.acc_cal["cap"]
        if A:   # six-face capture uses RAW readings
            for k in range(3):
                A["acc"][k] += raw[k]
            A["n"] += 1
            A["gmax"] = max(A["gmax"], math.sqrt(sum((g - o) ** 2 for g, o in zip(d["gyr_dps"], self.imu["gyro_bias_dps"]))))
            if t0 >= A["t_end"]:
                self.acc_cal["cap"] = None
                m = [v / A["n"] for v in A["acc"]]
                if A["face"] == "free":
                    if A["gmax"] > ACC_CAL_MAX_GYRO_DPS:
                        self.log(f"accel calibration pose: moved during the capture (gyro {A['gmax']:.1f} deg/s); again")
                    else:
                        near = [n + 1 for n, q in enumerate(self.acc_cal["free"])
                                if sum(a * b for a, b in zip(_unit(m), _unit(q))) > math.cos(math.radians(15))]
                        self.acc_cal["free"].append(m)
                        self.log(f"accel calibration pose {len(self.acc_cal['free'])}: " + ", ".join(f"{v:+.4f}" for v in m)
                                 + " g" + (f" (within 15 deg of pose {near[0]}: turn it further next time)" if near else ""))
                    i = None
                else:
                    i, sgn = "xyz".index(A["face"][1]), (1 if A["face"][0] == "+" else -1)
                if i is None:
                    pass
                elif A["gmax"] > ACC_CAL_MAX_GYRO_DPS:
                    self.log(f"accel calibration {A['face']}: moved during the capture (gyro {A['gmax']:.1f} deg/s); again")
                elif sgn * m[i] < ACC_CAL_MIN_AXIS_G:
                    self.log(f"accel calibration {A['face']}: that axis reads {m[i]:+.3f} g, not {A['face'][0]}1 g: "
                             f"turn the IMU so its {A['face']} axis points UP")
                else:
                    self.acc_cal["faces"][A["face"]] = m
                    self.log(f"accel calibration {A['face']}: " + ", ".join(f"{v:+.4f}" for v in m) + f" g ({A['n']} samples)")
        self.acc_cal["active"] = self._acc_cal_valid()
        if self.acc_cal["active"]:
            cal = self.acc_cal["cal"]
            acc = [(r - o) / s for r, o, s in zip(raw, cal["offset_g"], cal["scale"])]
            d["acc_g"] = acc
            d["acc_norm_g"] = math.sqrt(sum(a * a for a in acc)) or 1.0
            d["tilt_x_deg"] = math.degrees(math.atan2(acc[1], acc[2]))
            d["tilt_y_deg"] = math.degrees(math.atan2(-acc[0], math.hypot(acc[1], acc[2])))
        b = self.imu_bias_acc
        if b:
            for k in range(3):
                b["sum"][k] += d["gyr_dps"][k]
            b["n"] += 1
            if t0 >= b["t_end"] and b["n"]:
                self.imu["gyro_bias_dps"] = [v / b["n"] for v in b["sum"]]
                self.imu_bias_acc = None
                self.log("gyro zeroed: bias " + ", ".join(f"{v:+.3f}" for v in self.imu["gyro_bias_dps"]) + " dps")
        d["gyr_corr_dps"] = [g - o for g, o in zip(d["gyr_dps"], self.imu["gyro_bias_dps"])]
        self.imu["data"] = d

    # --- pose check (sag): goal vs servo reading vs IMU ---
    def _sag_live(self) -> dict:
        """Current pelvis lean (IMU), foot pitch per leg (IMU + measured joints) and per-joint goal / reading."""
        out = {"lean_deg": None, "side_deg": None, "foot_pitch_deg": {"L": None, "R": None}, "joints": {}}
        deg = {}
        for j in self.joints:
            st = self.state.get(j["id"])
            if not st or not st.get("ok") or not self.calibrated(j):
                continue
            pos = self.to_deg(j, st["pos"])
            goal = self.to_deg(j, st["goal"]) if st["torque"] else None
            deg[j["name"]] = pos
            out["joints"][j["name"]] = {"goal_deg": goal, "pos_deg": pos,
                                        "err_deg": None if goal is None else goal - pos,
                                        "load": st.get("load_unverified"), "current": st.get("current_unverified"),
                                        "temp": st.get("temp")}
        acc = self.sag["acc_f"]
        ls = lean_side(acc, self.sag["mount"]) if acc else None
        if ls:
            out["lean_deg"], out["side_deg"] = ls
            for s in "LR":
                n = [f"{s}_hip_pitch", f"{s}_knee_pitch", f"{s}_ankle_pitch"]
                if all(k in deg for k in n):   # pelvis pitch (backward +) = -lean; foot pitch toe up +
                    out["foot_pitch_deg"][s] = -ls[0] + deg[n[0]] - deg[n[1]] + deg[n[2]]
        return out

    def _sag_step(self, t0: float) -> None:
        S = self.sag
        d = self.imu.get("data") if self.imu["ok"] else None
        if d:   # light low-pass for the live display (loop ~50 Hz, ~0.1 s)
            a = d["acc_g"]
            S["acc_f"] = list(a) if not S["acc_f"] else [0.8 * f + 0.2 * x for f, x in zip(S["acc_f"], a)]
        else:
            S["acc_f"] = None          # IMU down: show / record nothing rather than the last value
            if S["avg"]:
                S["avg"] = None
                self.log("pose check: IMU dropped out during the capture; press it again")
        if S["rec"] and not d:
            S["rec"]["imu_dropouts"] = S["rec"].get("imu_dropouts", 0) + 1
        A = S["avg"]
        if A and d:
            for k in range(3):
                A["sum"][k] += d["acc_g"][k]
            A["n"] += 1
            if t0 >= A["t_end"]:
                S["avg"] = None
                g = _unit([v / A["n"] for v in A["sum"]])
                m = dict(S["mount"] or {})
                if A["kind"] == "level":
                    m.update(level_g=g, pitch_axis=m.get("pitch_axis"))
                    self.log(f"pose check: level captured ({A['n']} samples); now tilt forward and capture the axis"
                             if not m.get("pitch_axis") else f"pose check: level re-captured ({A['n']} samples)")
                    if m.get("pitch_axis"):   # keep the old axis, made perpendicular to the new level
                        ax = m["pitch_axis"]
                        m["pitch_axis"] = _unit([x - _dot(ax, g) * y for x, y in zip(ax, g)])
                else:
                    g0 = m["level_g"]
                    tilt = math.degrees(math.acos(max(-1.0, min(1.0, _dot(g0, g)))))
                    if tilt < SAG_MIN_AXIS_TILT_DEG:
                        self.log(f"pose check: forward tilt only {tilt:.1f} deg (need >= {SAG_MIN_AXIS_TILT_DEG:g}); "
                                 "axis not set")
                        return
                    m["pitch_axis"] = _unit(_cross(g0, g))
                    self.log(f"pose check: forward axis set from a {tilt:.1f} deg tilt")
                m["date"] = dt.datetime.now().isoformat(timespec="seconds")
                m["chip"] = (self.imu.get("info") or {}).get("chip")
                if m.get("level_g") and m.get("pitch_axis"):
                    try:
                        imu_mount_save(m)
                        self.log("pose check: IMU mount saved to calibration.yaml")
                    except OSError as e:
                        self.log(f"pose check: could not save the IMU mount: {e}")
                S["mount"] = m
        R = S["rec"]
        if R:
            L = self._sag_live()
            row = {"t_s": round(t0 - R["t0"], 3), "lean_deg": L["lean_deg"], "side_deg": L["side_deg"],
                   "foot_L_deg": L["foot_pitch_deg"]["L"], "foot_R_deg": L["foot_pitch_deg"]["R"]}
            for j in self.joints:
                q = L["joints"].get(j["name"], {})
                for k in ("goal_deg", "pos_deg", "err_deg", "load", "current", "temp"):
                    row[f"{j['name']}_{k}"] = q.get(k)
            R["rows"].append(row)
            if t0 - R["t0"] >= R["duration_s"]:
                self._sag_save("done")

    def _sag_record(self, c: dict) -> None:
        if self.sag["rec"]:
            self.log("pose check: already recording")
            return
        dur = float(c.get("duration_s", SAG_DURATIONS[0]))
        label = re.sub(r"[^A-Za-z0-9_-]+", "_", str(c.get("label") or "pose"))[:40] or "pose"
        if not (self.sag["mount"] or {}).get("pitch_axis"):
            self.log("pose check: recording without IMU mount (no pelvis lean / foot pitch); set Level + axis first")
        self.sag["rec"] = {"t0": time.perf_counter(), "duration_s": max(1.0, min(120.0, dur)), "label": label,
                           "push": bool(c.get("push")), "rows": []}
        self.log(f"pose check: recording '{label}' for {dur:g} s" + (" (push test)" if c.get("push") else ""))

    def _sag_save(self, outcome: str) -> None:
        R, self.sag["rec"] = self.sag["rec"], None
        rows = R["rows"]

        def stats(key):
            v = [r[key] for r in rows if r.get(key) is not None]
            if not v:
                return None
            return {"mean": round(statistics.fmean(v), 3), "min": round(min(v), 3), "max": round(max(v), 3),
                    "range": round(max(v) - min(v), 3)}

        def slope(xk, yk):   # least squares dy/dx (push test: how much of the IMU lean the joint / foot follows)
            p = [(r[xk], r[yk]) for r in rows if r.get(xk) is not None and r.get(yk) is not None]
            if len(p) < 10:
                return None
            mx, my = statistics.fmean(x for x, _ in p), statistics.fmean(y for _, y in p)
            sxx = sum((x - mx) ** 2 for x, _ in p)
            return None if sxx < 0.05 * len(p) else round(sum((x - mx) * (y - my) for x, y in p) / sxx, 3)

        joints = {}
        for j in self.joints:
            n = j["name"]
            joints[n] = {k: stats(f"{n}_{k}") for k in ("goal_deg", "pos_deg", "err_deg", "load", "current", "temp")}
        res = {"lean_deg": stats("lean_deg"), "side_deg": stats("side_deg"),
               "foot_pitch_deg": {"L": stats("foot_L_deg"), "R": stats("foot_R_deg")}, "joints": joints,
               "n_rows": len(rows), "duration_s": rows[-1]["t_s"] if rows else 0}
        if R["push"]:
            res["push_slopes"] = {"foot_L_per_lean": slope("lean_deg", "foot_L_deg"),
                                  "foot_R_per_lean": slope("lean_deg", "foot_R_deg")} | {
                f"{j['name']}_pos_per_lean": slope("lean_deg", f"{j['name']}_pos_deg") for j in self.joints}
        out = BENCH / "pose_check" / f"{stamp()}_{R['label']}{'_push' if R['push'] else ''}"
        out.mkdir(parents=True, exist_ok=True)
        if rows:
            with open(out / "rows.csv", "w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
                w.writeheader()
                w.writerows(rows)
        (out / "summary.json").write_text(json.dumps({
            "date": dt.datetime.now().isoformat(timespec="seconds"), "label": R["label"], "outcome": outcome,
            "conditions": {"push_test": R["push"], "imu_dropout_loops": R.get("imu_dropouts", 0), "supply": "bench PSU via buck module", "loop_hz": round(self.loop_hz, 1),
                           "imu_mount": self.sag["mount"], "servo_pid": "factory",
                           "conventions": "lean + = pelvis leaning forward (IMU); foot pitch + = toe up, "
                                          "= -lean + hip - knee + ankle (measured); err = goal - reading"},
            "result": res}, indent=2))
        self.sag["last"] = {"path": rel(out), "label": R["label"], "outcome": outcome, "push": R["push"]} | res
        self.log(f"pose check '{R['label']}' {outcome} -> {rel(out)}")

    # --- whole-robot pose move ---
    def _go_pose(self, label: str, deg: dict[str, float]) -> None:
        if self.test and self.test["phase"] in ("moving", "holding"):
            self.log(f"{label} refused: stand test running")
            return
        if self.gait_active():
            self.log(f"{label} refused: gait running")
            return
        if self.v21.active():
            self.log(f"{label} refused: v21 controller running")
            return
        notcal = [j["name"] for j in self.joints if not self.calibrated(j)]
        missing = [i for i in self.ids if not self.state.get(i, {}).get("ok")]
        if notcal or missing:
            self.log(f"{label} refused: {'not calibrated ' + str(notcal) if notcal else ''}"
                     f"{' no reply ' + str(missing) if missing else ''}")
            return
        for i in self.ids:
            if self.cmd[i] is None:
                self._torque(i, True)
        if any(self.cmd[i] is None for i in self.ids):
            self.log(f"{label} refused: could not enable torque on all servos")
            return
        self._coord_start(label, deg, STAND_SPEED_DPS)
        self.pose_move = label

    # --- coordinated pose move (rule-based: hip/knee together, ankle from measured hip/knee, sole keeps its pitch) ---
    LEGS = (("L_hip_pitch", "L_knee_pitch", "L_ankle_pitch"), ("R_hip_pitch", "R_knee_pitch", "R_ankle_pitch"))

    def _clamp_deg(self, name: str, d: float) -> float:
        lo, hi = self.joint_by_name(name)["soft_limit_deg"]
        return min(hi, max(lo, d))

    def joint_by_name(self, name: str) -> dict:
        return next(j for j in self.joints if j["name"] == name)

    def _coord_start(self, label: str, end_deg: dict[str, float], speed_dps: float) -> None:
        """All 6 joints must be driven and calibrated. end_deg = requested pose (before soft-limit clamping)."""
        start = {j["name"]: self.to_deg(j, self.cmd[j["id"]]) for j in self.joints}
        legs = []
        for h, k, a in self.LEGS:
            h1, k1 = self._clamp_deg(h, end_deg[h]), self._clamp_deg(k, end_deg[k])
            phi1 = end_deg[h] - end_deg[k] + end_deg[a]        # foot pitch of the requested pose (pelvis level)
            phi0 = start[h] - start[k] + start[a]
            a1 = self._clamp_deg(a, phi1 - (h1 - k1))
            legs.append({"names": (h, k, a), "h": (start[h], h1), "k": (start[k], k1), "phi": (phi0, phi1),
                         "a_end": a1})
        span = max(max(abs(L["h"][1] - L["h"][0]), abs(L["k"][1] - L["k"][0]),
                       abs((L["phi"][1] - L["h"][1] + L["k"][1]) - (L["phi"][0] - L["h"][0] + L["k"][0])))
                   for L in legs)
        T = 1.875 * span / speed_dps          # minimum-jerk peak speed = 1.875 x mean speed
        self.coord = {"label": label, "t0": time.perf_counter(), "T": T, "legs": legs, "speed_dps": speed_dps}
        for L in legs:                         # where the move ends (used by the 'reached' checks)
            for n, d in zip(L["names"], (L["h"][1], L["k"][1], L["a_end"])):
                j = self.joint_by_name(n)
                self.target[j["id"]] = self.to_counts(j, d)
        self.log(f"{label}: coordinated move, {span:.1f} deg in {T:.1f} s (peak <= {speed_dps:g} deg/s, soles kept flat)")

    def _coord_stop(self) -> None:
        if self.coord:
            for i in self.ids:
                if self.cmd[i] is not None:
                    self.target[i] = self.cmd[i]
            self.coord = None

    def _coord_step(self, t0: float) -> None:
        C = self.coord
        if not C:
            return
        if any(self.cmd[i] is None for i in self.ids):
            if "u" in C:
                return self._ready_abort("a servo stopped being driven (torque off / temperature)")
            self.log(f"{C['label']}: stopped (torque off / STOP)")
            self.coord = None
            return
        if "u" in C:   # path move: watch for missing servos and the robot tipping
            for i in self.ids:
                C["miss"][i] = 0 if self.state.get(i, {}).get("ok") and self.state[i].get("t") == t0 else C["miss"][i] + 1
                if C["miss"][i] >= READY_MISS_LIMIT:
                    return self._ready_abort(f"ID {i} missed {READY_MISS_LIMIT} reads in a row")
            tilt = self._tilt_change(C)
            if tilt is not None and tilt > READY_TILT_ABORT_DEG:
                return self._ready_abort(f"IMU tilt changed {tilt:.1f} deg (> {READY_TILT_ABORT_DEG:.0f})")
            if C.get("kind") == "slow" and not self._assist_tick(C, t0):
                return
            if C.get("kind") == "slow" and C["guard"].get("mpause"):
                return self._measure_row(C, t0)
        # t0 is taken at the top of the loop, before the command that started this move: clamp to [0, 1]
        if C.get("cont"):   # continuous slow gait: u is in stage units (stage k spans [k, k+1])
            K = C["cont"]
            xs = min(float(K["n_end"]), max(0.0, (t0 - C["t0"]) / K["Ts"]))
            k = min(int(xs), K["n_end"] - 1)
            s = k + cont_profile(xs - k, K["alpha"])
            x = xs / K["n_end"]
            if k != K["k"]:
                self._slow_cont_join(C, k)
        else:
            x = min(1.0, max(0.0, (t0 - C["t0"]) / C["T"])) if C["T"] > 1e-3 else 1.0
            s = x * x * x * (10 - 15 * x + 6 * x * x)
        if "guard" in C:
            C["guard"]["s_prev"] = s
        if "u" in C:
            u = C["u"]
            i = min(max(bisect.bisect_right(u, s) - 1, 0), len(u) - 2)
            w = 0.0 if u[i + 1] == u[i] else (s - u[i]) / (u[i + 1] - u[i])
            C["cur_idx"] = i + (1 if w >= 0.5 else 0)
        row = {"t_s": round(t0 - C["t0"], 4), "s": round(s, 5)} if "rows" in C else None
        if row is not None and C.get("cont"):
            row["stage"] = C["cont"]["names"][min(int(s), C["cont"]["n_end"] - 1)]
        for L in C["legs"]:
            h, k, a = L["names"]
            jh, jk, ja = (self.joint_by_name(n) for n in (h, k, a))
            if "u" in C:
                lerp = lambda v: v[i] + (v[i + 1] - v[i]) * w  # noqa: E731
                hd, kd, phi, a_end = lerp(L["h"]), lerp(L["k"]), lerp(L["phi"]), L["a"][-1]
            else:
                hd = L["h"][0] + (L["h"][1] - L["h"][0]) * s
                kd = L["k"][0] + (L["k"][1] - L["k"][0]) * s
                phi = L["phi"][0] + (L["phi"][1] - L["phi"][0]) * s
                a_end = L["a_end"]
            sh, sk, sa = (self.state.get(j["id"], {}) for j in (jh, jk, ja))
            if x >= 1.0 and "guard" not in C:
                ad = L["a"][C["cont"]["end_idx"][C["cont"]["n_end"] - 1]] if C.get("cont") else a_end
            elif x >= 1.0 and not (sh.get("ok") and sk.get("ok")):
                ad = L["a"][C["cont"]["end_idx"][C["cont"]["n_end"] - 1]] if C.get("cont") else a_end
            else:   # slow gait keeps this flat-sole formula on its last tick too (2026-12-27 00:50: switching to the
                #     planned ankle there stepped the front ankle by 1-2 deg at every stage end)
                hm = self.to_deg(jh, sh["pos"]) if sh.get("ok") else hd   # MEASURED hip / knee when available
                km = self.to_deg(jk, sk["pos"]) if sk.get("ok") else kd
                ad = self._clamp_deg(a, phi - (hm - km))
            ad_cmd, hd_cmd = ad, hd
            if "guard" in C:   # slow-gait assists: ankle offset on top of the planned / flat-sole target
                side = h[0]
                ch = (self.to_deg(jh, sh["pos"]) - self.to_deg(jk, sk["pos"]) + self.to_deg(ja, sa["pos"])
                      if sh.get("ok") and sk.get("ok") and sa.get("ok") else None)
                cu = sa.get("current_unverified") if sa.get("ok") else None
                Ao = self._assist_offset(C, side, s, phi, ad, self.to_deg(ja, sa["pos"]) if sa.get("ok") else None, t0,
                                         ch, (int(cu) & 0x7FFF) if isinstance(cu, (int, float)) else None)
                # headroom: the offset may not push the goal past (soft limit - headroom) anywhere in this stage
                # (2026-12-26 00:58: hover + back-off + pelvis held the R ankle goal at the 28 deg limit, so the
                # planned plantarflexion never reached the servo); +1 deg for the measured-hip/knee ankle formula
                kst = min(int(s), len(C["a_peak"][side]) - 1) if C.get("cont") else 0
                cap = (self.joint_by_name(a)["soft_limit_deg"][1] - SLOW_OFFSET_HEADROOM_DEG
                       - (C["a_peak"][side][kst] + 1.0))
                off_used = min(Ao["off"], max(0.0, cap))
                self.slow["adj"]["last_off"][side] = off_used
                ad_cmd = self._clamp_deg(a, ad + off_used)
                hip_off = self._hip_comp(C, side, s, hd, self.to_deg(jh, sh["pos"]) if sh.get("ok") else None)
                hd_cmd = self._clamp_deg(h, hd + hip_off)
            if row is not None:
                for j, d, st in ((jh, hd, sh), (jk, kd, sk), (ja, ad, sa)):
                    row[f"{j['name']}_target_deg"] = round(d, 3)
                    row[f"{j['name']}_meas_deg"] = round(self.to_deg(j, st["pos"]), 3) if st.get("ok") else None
                    row[f"{j['name']}_temp_C"] = st.get("temp")
                    row[f"{j['name']}_current_unverified"] = st.get("current_unverified")
                    row[f"{j['name']}_voltage_V"] = st.get("voltage")   # 2027-01-01: L-ankle sag under load (end of the bus)
                if "guard" in C:
                    row[f"{a}_goal_sent_deg"] = round(ad_cmd, 3)
                    row[f"{a}_comp_deg"] = round(Ao["comp"], 3)
                    row[f"{a}_stall_capped"] = int(bool(Ao.get("stall")))
                    row[f"{a}_stall_hold_deg"] = round(Ao.get("stall_hold", 0.0), 3)
                    row[f"{a}_hover_deg"] = round(Ao["hover"], 3)
                    row[f"{a}_pelvis_hold_deg"] = round(Ao["flat"] - Ao["press"] - Ao.get("keep", 0.0), 3)
                    row[f"{a}_toe_press_deg"] = round(Ao["press"], 3)
                    row[f"{a}_flat_keep_deg"] = round(Ao.get("keep", 0.0), 3)
                    row[f"{a}_slide_fwd_deg"] = round(Ao.get("fwd", 0.0), 3)
                    row[f"{a}_lup_back_deg"] = round(Ao.get("lub", 0.0), 3)
                    row[f"{a}_ltoe_bias_deg"] = round(Ao.get("ltb", 0.0), 3)
                    row[f"{a}_offset_capped_deg"] = round(Ao["off"] - off_used, 3)
                    row[f"{h}_hip_comp_deg"] = round(hd_cmd - hd, 3)
                    row[f"{side}_foot_world_pitch_deg"] = None if Ao["foot_world"] is None else round(Ao["foot_world"], 3)
            for j, d in ((jh, hd_cmd), (jk, kd), (ja, ad_cmd)):
                if not math.isfinite(d):
                    self.log(f"{C['label']}: non-finite target for {j['name']}, move aborted")
                    self._coord_stop()
                    return
                c = self.to_counts(j, d)
                if abs(c - self.cmd[j["id"]]) * DEG_PER_COUNT > GAIT_MAX_JUMP_DEG:
                    self.log(f"{C['label']}: {j['name']} target jumped "
                             f"{abs(c - self.cmd[j['id']]) * DEG_PER_COUNT:.1f} deg, move aborted (holding)")
                    self._coord_stop()
                    return
                self.cmd[j["id"]] = self.target[j["id"]] = c
        if row is not None:
            imu = self.imu.get("data") if self.imu["ok"] else None
            for k3, ax in enumerate("xyz"):
                row[f"imu_acc_{ax}_g"] = round(imu["acc_g"][k3], 4) if imu else None
                row[f"imu_gyr_{ax}_dps"] = round(imu["gyr_corr_dps"][k3], 3) if imu else None
            tilt = self._tilt_change(C)
            row["imu_tilt_change_deg"] = None if tilt is None else round(tilt, 3)
            if "guard" in C:
                G = C["guard"]
                row["wall_s"] = round(t0 - G["t_wall0"], 4)
                row["lean_deg"] = None if (lv := self._lean_now()) is None else round(lv, 3)
                row["lean_change_deg"] = None if G["lean_change"] is None else round(G["lean_change"], 3)
                row["guard_paused"] = int(G["paused"])
                row["landing"] = int(bool(G.get("land")) and not G["land"]["done"])
                row["lean_rate_dps"] = None if G.get("lean_rate") is None else round(G["lean_rate"], 3)
                row["progress_rate"] = round(G.get("rate_k", 1.0), 3)
                row["measure_pause"] = 0
            C["rows"].append(row)
            C["progress"] = s / C["cont"]["n_end"] if C.get("cont") else s
        if x >= 1.0:
            self.coord = None
            if "u" in C:
                (self._slow_finish if C["kind"] == "slow" else self._ready_finish)(C)

    # --- slow-gait assists (comp / hover / guard, see SLOW_ASSIST_DEFAULT) ---
    @staticmethod
    def _assist_fresh() -> dict:
        return {"comp": {"L": 0.0, "R": 0.0}, "pelvis": 0.0, "backoff": {"L": 0.0, "R": 0.0}, "backoff_goal": {"L": 0.0, "R": 0.0},
                "last_off": {"L": 0.0, "R": 0.0}}

    @staticmethod
    def _slow_stage_at(C: dict, s: float) -> tuple[str, float]:
        """(stage name, progress within the stage) of a slow-gait move at path progress s."""
        K = C.get("cont")
        if K:
            k = min(int(s), K["n_end"] - 1)
            return K["names"][k], s - k
        return C["step"], s

    @staticmethod
    def _up_side(name: str) -> str | None:
        p = name.split()
        return p[1] if len(p) == 3 and p[2] == "up" else None

    def _lean_now(self) -> float | None:
        a = self.sag["acc_f"]
        ls = lean_side(a, self.sag["mount"]) if a else None
        return ls[0] if ls else None

    def _assist_tick(self, C: dict, t0: float) -> bool:
        """Once per loop of a slow-gait move, before the progress is computed. Runs the IMU guard: while paused the
        move's clock is held (C['t0'] moves with t0). Returns False if the move was aborted."""
        G = C["guard"]
        A = G["assist"]
        dt = max(0.0, min(0.1, t0 - G["t_prev"])) if G["t_prev"] is not None else 0.0
        G["t_prev"] = t0
        name, sl = self._slow_stage_at(C, G["s_prev"])
        lean = self._lean_now()
        G["lean"] = lean
        if name != G["stage"]:                      # new stage: new lean reference
            G.update(stage=name, lean0=lean, trigger=A["guard_deg"], hist=[], fp0={})
            p = name.split()
            if A.get("land") and len(p) == 3 and p[2] == "slide":
                G["land"] = {"side": "R" if p[1] == "L" else "L", "t": 0.0, "done": False}
                self.log(f"{name}: toe landing ({G['land']['side']} foot) before the slide")
            else:
                G["land"] = None
            up = self._up_side(name)
            G["upb0"] = self.slow["adj"]["pelvis"]   # up_back: its limit counts from the offset at the stage start
            if up:
                adj = self.slow["adj"]
                adj["backoff"][up] = adj["backoff_goal"][up] = 0.0
        if G["lean0"] is None and lean is not None:
            G["lean0"] = lean
        dl = None if lean is None or G["lean0"] is None else lean - G["lean0"]
        G["lean_change"] = dl
        G["max_abs_lean_change"] = max(G["max_abs_lean_change"], abs(dl)) if dl is not None else G["max_abs_lean_change"]
        up = self._up_side(name)
        H = G.setdefault("hist", [])
        if lean is not None:
            H.append((t0, lean))
            while len(H) > 2 and H[1][0] <= t0 - GUARD_RATE_WINDOW_S:
                H.pop(0)
        rate = ((H[-1][1] - H[0][1]) / (H[-1][0] - H[0][0])
                if len(H) >= 2 and H[-1][0] - H[0][0] >= 0.8 * GUARD_RATE_WINDOW_S else None)
        G["lean_rate"] = rate
        Ld = G.get("land")
        landing = bool(Ld) and not Ld["done"]
        glide = len(name.split()) == 3 and name.split()[2] == "glide"
        slide = len(name.split()) == 3 and name.split()[2] == "slide"
        down = len(name.split()) == 3 and name.split()[2] == "down"
        watch = up or landing or glide or slide or down   # where the guard acts (glide: the wheel-test gait; slide: from
        #                                               2026-12-30, the L slide tipped +6.3 deg unwatched at its end;
        #                                               down: 2026-12-30 14:21, 1 R down pitched +12 deg unwatched)
        if A["guard"] and watch and dl is not None and abs(dl) > GUARD_ABORT_DEG:
            self._ready_abort(f"IMU guard: lean change {dl:+.1f} deg (> {GUARD_ABORT_DEG:g}) in {name}")
            return False
        M = G.get("measure") or {}
        if M.get("on") and not C.get("cont") and name == M.get("stage") and not G.get("mpause"):
            ws = t0 - G["t_wall0"] - G["measure_s"]    # stage seconds, frozen time excluded
            for sp in sorted(M.get("stops_s") or []):
                if ws >= sp and sp not in G["mstops"]:
                    G["mstops"].append(sp)
                    G["mpause"] = {"stop_s": sp, "t": t0, "stage_s": round(ws, 3), "wall_s": round(t0 - G["t_wall0"], 3),
                                   "s": round(G["s_prev"], 4),
                                   "lean_deg": None if lean is None else round(lean, 3)}
                    G.setdefault("measure_events", []).append(dict(G["mpause"], t=None))
                    self.log(f"measure: {name} frozen at {ws:.1f} s (stop {sp:g} s, s {G['s_prev']:.3f}); read the "
                             "scales, Snapshot, then Continue or End stage")
                    self._msnap_start({"tag": f"auto_{name.replace(' ', '_')}_{sp:g}s", "auto": True})
                    break
        if G.get("mpause"):
            C["t0"] += dt                           # progress held; assists and commands frozen (see _coord_step)
            G["measure_s"] += dt
            G["dt"] = dt
            return True
        if landing:
            if not G["paused"]:
                C["t0"] += dt                       # hold the progress while the toe lands
                Ld["t"] += dt
            err = G.get("toe_err", {}).get(Ld["side"])
            if (Ld["t"] >= LAND_S and err is not None and abs(err) <= LAND_ERR_DEG) or Ld["t"] >= LAND_MAX_S:
                Ld["done"] = True
                G.setdefault("landings", []).append({"stage": name, "s": round(Ld["t"], 2),
                                                     "toe_err_deg": None if err is None else round(err, 2)})
                self.log(f"{name}: {Ld['side']} toe landed in {Ld['t']:.1f} s (ankle error "
                         f"{'—' if err is None else format(err, '+.2f')} deg), sliding")
        rate_k = 1.0                                # slow_mid: progress rate in the mid-slide window
        smw = SLOW_MID_WINDOWS.get(name, (SLOW_MID_FROM, SLOW_MID_TO))
        if A.get("slow_mid") and name in SLOW_MID_STAGES and smw[0] <= sl <= smw[1]:
            sm_ = lambda v: (lambda y: y * y * (3 - 2 * y))(max(0.0, min(1.0, v)))  # noqa: E731
            w = min(sm_((sl - smw[0]) / SLOW_MID_RAMP), sm_((smw[1] - sl) / SLOW_MID_RAMP))
            rate_k = 1.0 - (1.0 - 1.0 / SLOW_MID_FACTOR) * w
            if not G["paused"] and not landing:
                C["t0"] += dt * (1.0 - rate_k)      # the move's clock runs at rate_k
                G["slowmo_s"] = G.get("slowmo_s", 0.0) + dt * (1.0 - rate_k)
        if A.get("slide_slow") and slide:
            sm_ = lambda v: (lambda y: y * y * (3 - 2 * y))(max(0.0, min(1.0, v)))  # noqa: E731
            w = min(sm_(sl / SLIDE_SLOW_RAMP), sm_((1.0 - sl) / SLIDE_SLOW_RAMP))
            k_sl = 1.0 - (1.0 - 1.0 / SLIDE_SLOW_FACTOR) * w
            if not G["paused"] and not landing:
                C["t0"] += dt * rate_k * (1.0 - k_sl)   # on top of slow_mid
                G["slideslow_s"] = G.get("slideslow_s", 0.0) + dt * rate_k * (1.0 - k_sl)
            rate_k *= k_sl
        G["rate_k"] = rate_k
        if G["paused"]:
            C["t0"] += dt                           # hold the progress
            G["paused_s"] += dt
            steady = rate is not None and abs(rate) < GUARD_STEADY_DPS
            G["calm_s"] = G["calm_s"] + dt if steady else 0.0
            if G["calm_s"] >= GUARD_STEADY_S:
                G["paused"] = False
                G["trigger"] = max(G["trigger"], abs(dl if dl is not None else 0.0) + GUARD_RETRIGGER_DEG)
                self.log(f"IMU guard: lean settled at {dl if dl is not None else float('nan'):+.1f} deg, {name} resumes "
                         f"(next pause beyond {G['trigger']:.1f} deg)")
            elif t0 - G["pause_t"] > GUARD_MAX_PAUSE_S:
                self._ready_abort(f"IMU guard: lean still changing after {GUARD_MAX_PAUSE_S:.0f} s paused "
                                  f"(change {dl if dl is not None else float('nan'):+.1f} deg)")
                return False
        elif A["guard"] and watch and dl is not None and abs(dl) > G.get("trigger", A["guard_deg"]):
            adj = self.slow["adj"]
            if up:
                adj["backoff_goal"][up] = min(GUARD_BACKOFF_MAX_DEG, adj["backoff_goal"][up] + GUARD_BACKOFF_DEG)
            G.update(paused=True, pause_t=t0, calm_s=0.0, trigger=abs(dl) + GUARD_RETRIGGER_DEG)
            G["events"].append({"stage": name + (" (landing)" if landing else ""), "t_s": round(t0 - G["t_wall0"], 2),
                                "lean_change_deg": round(dl, 2), "backoff_deg": adj["backoff_goal"][up] if up else None})
            self.log(f"IMU guard: {name}{' landing' if landing else ''} paused, pelvis lean changed {dl:+.1f} deg"
                     + (f"; {up} ankle backs off to {adj['backoff_goal'][up]:.0f} deg" if up else ""))
        adj = self.slow["adj"]
        for sd in "LR":                              # back-off ramps toward its goal
            b, g = adj["backoff"][sd], adj["backoff_goal"][sd]
            adj["backoff"][sd] = b + max(-GUARD_BACKOFF_RATE_DPS * dt, min(GUARD_BACKOFF_RATE_DPS * dt, g - b))
        if G.get("lean_move0") is None and lean is not None:
            G["lean_move0"] = lean                    # glide pelvis hold: whole-move reference (stage refs reset)
        dlp, band = None, PELVIS_DEADBAND_DEG
        pn = name.split()
        down = len(pn) == 3 and pn[2] == "down"
        if A.get("pelvis") and up:
            dlp = dl
        elif A.get("glide_pelvis") and glide and lean is not None:
            dlp = lean - G["lean_move0"]              # both feet flat and loaded: both ankles move the pelvis
        integ = True
        if dlp is None and A.get("down_pelvis") and down and lean is not None:
            nxt = "R" if pn[1] == "L" else "L"                               # next: "2 <nxt> up"
            mir = self.slow.get("up_last", {}).get("R" if nxt == "L" else "L")   # latest mirrored up start only
            ref_name = f"the start of {'R' if nxt == 'L' else 'L'} up" if mir is not None else None
            G["down_ref"] = {"stage": name, "ref_deg": None if mir is None else round(mir, 2),
                             "ref_name": ref_name or "none (no mirrored up stage yet: no pull)"}
            if mir is not None:
                dlp, band = lean - mir, DOWN_PELVIS_DEADBAND_DEG
                integ = sl >= DOWN_PELVIS_FROM
        G["pelvis_err"] = dlp
        if dlp is not None and integ and abs(dlp) > band:      # lean back -> dorsiflex both ankles
            ex = abs(dlp) - band
            pv = adj["pelvis"] - math.copysign(min(PELVIS_MAX_RATE_DPS, PELVIS_GAIN_PER_S * ex) * dt, dlp)
            fw = [v for v in G.get("fpw", {}).values() if v is not None]
            if down and pv > adj["pelvis"] and fw and max(fw) > DOWN_PELVIS_TOE_UP_DEG:
                pv = adj["pelvis"]                   # a toe is already up: no more dorsiflexion
            dv = [v for v in G.get("fpw_dev", {}).values() if v is not None]
            if down and pv < adj["pelvis"] and dv and min(dv) < -DOWN_PELVIS_HEEL_UP_DEG:
                pv = adj["pelvis"]                   # a heel is already up: no more pull back
            adj["pelvis"] = max(-PELVIS_LIMIT_DEG, min(PELVIS_LIMIT_DEG, pv))
        if (A.get("up_back") and up and not A.get("pelvis") and dl is not None and dl > UP_BACK_DEADBAND_DEG):
            ex = dl - UP_BACK_DEADBAND_DEG           # forward beyond the dead band: plantarflex both ankles
            lo = max(-PELVIS_LIMIT_DEG, G.get("upb0", 0.0) - UP_BACK_LIMIT_DEG)
            pv = max(lo, adj["pelvis"] - min(UP_BACK_MAX_RATE_DPS, UP_BACK_GAIN_PER_S * ex) * dt)
            if pv < adj["pelvis"]:
                if G.get("upb_on") != name:
                    G["upb_on"] = name
                    self.log(f"{name}: pelvis {dl:+.1f} deg forward of the stage start, both ankles plantarflex "
                             f"(up_back, <= {UP_BACK_LIMIT_DEG:g} deg)")
                adj["pelvis"] = pv
                adj["upb_carry"] = True              # hold it through the next slide's toe landing
            used = G.get("upb0", 0.0) - adj["pelvis"]
            G.setdefault("up_back_max", {})[name] = round(max(G.get("up_back_max", {}).get(name, 0.0), used), 3)
        if slide and (A.get("down_pelvis") or A.get("up_back")) and not A.get("pelvis") and not G["paused"] \
                and adj["pelvis"] != 0.0 and not (landing and adj.get("upb_carry")):
            #   an up_back offset is kept while the toe lands (the body has not started back yet), then faded
            G.setdefault("slide_fade_from", round(adj["pelvis"], 3))
            st_ = SLIDE_PELVIS_FADE_DPS * dt
            adj["pelvis"] = 0.0 if abs(adj["pelvis"]) <= st_ else adj["pelvis"] - math.copysign(st_, adj["pelvis"])
            if adj["pelvis"] == 0.0:
                adj["upb_carry"] = False
        if not (A.get("pelvis") or A.get("glide_pelvis") or A.get("down_pelvis") or A.get("up_back")):
            adj["pelvis"] = 0.0
        G["dt"] = dt
        return True

    def _hip_comp(self, C: dict, side: str, s: float, hd: float, hm: float | None) -> float:
        """Hip offset (deg) of a slow-gait move: integrates the hip's stop-short error over the last 20 % of a slide /
        glide stage (the planned foot spread is reached while the stage still moves, not later in the hold), then
        fades out over the start of the next stage of a continuous run (a new move blends it out as a start gap)."""
        G, adj = C["guard"], self.slow["adj"]
        name, sl = self._slow_stage_at(C, s)
        p = name.split()
        hc = adj.setdefault("hip", {"L": 0.0, "R": 0.0})
        stg, carry, last = G.setdefault("hip_stage", {}), G.setdefault("hip_carry", {}), G.setdefault("hip_last", {})
        if stg.get(side) != name:
            carry[side] = last.get(side, 0.0)          # 0 at the start of a move
            stg[side], hc[side] = name, 0.0
        sm = lambda v: (lambda y: y * y * (3 - 2 * y))(max(0.0, min(1.0, v)))  # noqa: E731
        slide = len(p) == 3 and p[2] in ("slide", "glide")
        w = sm((sl - HIP_COMP_FROM) / 0.1) if slide and G["assist"].get("hip_comp") else 0.0
        H = G.setdefault("hip_cur", {"stage": None})   # per stage (names repeat in a continuous run)
        if H["stage"] != name:
            H.clear()
            H.update(stage=name, lean0=None, released=False)
        if w > 0.0:
            lean = G.get("lean")
            if H["lean0"] is None and lean is not None:
                H["lean0"] = lean
            if (not H["released"] and lean is not None and H["lean0"] is not None
                    and abs(lean - H["lean0"]) > HIP_COMP_LEAN_STOP_DEG):
                H["released"] = True
                G.setdefault("hip_release", []).append(
                    {"stage": name, "s": round(sl, 3), "lean_change_deg": round(lean - H["lean0"], 2),
                     "offset_deg": {sd: round(v, 2) for sd, v in hc.items()}})
                self.log(f"{name}: pelvis lean moved {lean - H['lean0']:+.1f} deg in the hip-comp window "
                         f"(s {sl:.2f}), hip comp released")
        if H["released"]:
            step = HIP_COMP_RELEASE_DPS * G["dt"]
            hc[side] = hc[side] - max(-step, min(step, hc[side]))
        elif w > 0.0 and hm is not None and not G["paused"]:
            e = hd - hm
            ex = abs(e) - HIP_COMP_DEADBAND_DEG
            if ex > 0:
                v = hc[side] + math.copysign(min(HIP_COMP_MAX_RATE_DPS, HIP_COMP_GAIN_PER_S * ex) * G["dt"], e)
                hc[side] = max(-HIP_COMP_LIMIT_DEG, min(HIP_COMP_LIMIT_DEG, v))
        off = w * hc[side] + carry.get(side, 0.0) * (1.0 - sm(sl / HIP_COMP_FADE))
        last[side] = off
        return off

    # --- measurement mode (SIM_REPLAY_REPORT §4) ---
    def _measure_row(self, C: dict, t0: float) -> None:
        """One log row while the move is frozen: commands as last sent, fresh readings."""
        G = C["guard"]
        if not C["rows"]:
            return
        row = dict(C["rows"][-1])
        row["t_s"] = round(t0 - C["t0"], 4)
        for j in self.joints:
            st = self.state.get(j["id"], {})
            row[f"{j['name']}_meas_deg"] = round(self.to_deg(j, st["pos"]), 3) if st.get("ok") else None
            row[f"{j['name']}_temp_C"] = st.get("temp")
            row[f"{j['name']}_current_unverified"] = st.get("current_unverified")
            row[f"{j['name']}_voltage_V"] = st.get("voltage")
        lean = self._lean_now()
        for sd in "LR":
            v = self._foot_world_now(sd, lean)
            row[f"{sd}_foot_world_pitch_deg"] = None if v is None else round(v, 3)
        imu = self.imu.get("data") if self.imu["ok"] else None
        for k3, ax in enumerate("xyz"):
            row[f"imu_acc_{ax}_g"] = round(imu["acc_g"][k3], 4) if imu else None
            row[f"imu_gyr_{ax}_dps"] = round(imu["gyr_corr_dps"][k3], 3) if imu else None
        tilt = self._tilt_change(C)
        row["imu_tilt_change_deg"] = None if tilt is None else round(tilt, 3)
        row["wall_s"] = round(t0 - G["t_wall0"], 4)
        row["lean_deg"] = None if lean is None else round(lean, 3)
        row["lean_change_deg"] = None if G["lean_change"] is None else round(G["lean_change"], 3)
        row["guard_paused"] = int(G["paused"])
        row["lean_rate_dps"] = None if G.get("lean_rate") is None else round(G["lean_rate"], 3)
        row["progress_rate"] = 0.0
        row["measure_pause"] = 1
        C["rows"].append(row)

    def _measure_action(self, c: dict) -> None:
        act, M = c["action"], self.slow["measure"]
        C = self.coord if self.coord and self.coord.get("kind") == "slow" else None
        G = C["guard"] if C else None
        if act == "measure_set":
            if "on" in c:
                M["on"] = bool(c["on"])
            if c.get("stage"):
                M["stage"] = str(c["stage"])
            if "stops_s" in c:
                try:
                    v = sorted({round(float(x), 2) for x in c["stops_s"] if 0.0 < float(x) <= 600.0})
                except (TypeError, ValueError):
                    v = None
                if v is None:
                    self.log("measure: stops must be seconds > 0 (unchanged)")
                else:
                    M["stops_s"] = v
            self.log(f"measure mode {'on' if M['on'] else 'off'}: freeze {M['stage']} at "
                     f"{', '.join(f'{x:g}' for x in M['stops_s']) or '—'} s after its start (applies to the next move)")
        elif act == "measure_continue":
            if not (G and G.get("mpause")):
                self.log("measure: nothing frozen")
                return
            held = time.perf_counter() - G["mpause"]["t"]
            if G.get("pause_t") is not None:
                G["pause_t"] += held                # a guard pause under the freeze keeps its own 15 s budget
            G["t_prev"] = None                      # no dt jump on the next tick
            self.log(f"measure: {G['stage']} continues after {held:.1f} s frozen")
            G["mpause"] = None
        elif act == "measure_end":
            if not (G and G.get("mpause")):
                self.log("measure: End stage works while a stage is frozen")
                return
            self._ready_abort("stopped for measurement (End stage)")
        elif act == "measure_snap":
            f = {"tag": str(c.get("tag") or "manual")[:40], "auto": False}
            for k in ("scale_L_g", "scale_R_g", "scale_front_g", "scale_rear_g", "incline_deg"):
                v = c.get(k)
                if v not in (None, ""):
                    try:
                        f[k] = float(v)
                    except (TypeError, ValueError):
                        self.log(f"measure: {k} is not a number (ignored)")
            if c.get("note"):
                f["note"] = str(c["note"])[:300]
            self._msnap_start(f)

    def _msnap_start(self, fields: dict) -> None:
        if self.slow.get("msnap"):
            self.log("measure: a snapshot is still being taken (1 s), try again")
            return
        C = self.coord if self.coord and self.coord.get("kind") == "slow" else None
        ctx = {"slow_state": self.slow.get("state"), "slow_pos": self.slow.get("pos"),
               "plan": None if not self.slow.get("plan") else {k: self.slow["plan"].get(k) for k in
                                                                ("gait", "play_model", "D", "theta", "H", "toe_on_axle")}}
        if C:
            G = C["guard"]
            ctx.update(move=C["step"], progress_s=round(G["s_prev"], 4), frozen=dict(G["mpause"], t=None) if G.get("mpause") else None,
                       wall_s=round(time.perf_counter() - G["t_wall0"], 3),
                       assist_offset_deg={k: round(v, 3) for k, v in self.slow["adj"]["last_off"].items()})
        else:
            ctx["after"] = (self.slow.get("hold") or {}).get("after")
        self.slow["msnap"] = {"fields": fields, "ctx": ctx, "rows": [], "t_end": time.perf_counter() + MEASURE_SNAP_S,
                              "date": dt.datetime.now().isoformat(timespec="seconds")}

    def _msnap_tick(self, t0: float) -> None:
        S = self.slow.get("msnap")
        if not S:
            return
        row = {"t": t0}
        for j in self.joints:
            st = self.state.get(j["id"], {})
            c = self.cmd[j["id"]]
            row[f"{j['name']}_goal_deg"] = None if c is None else self.to_deg(j, c)
            row[f"{j['name']}_meas_deg"] = self.to_deg(j, st["pos"]) if st.get("ok") else None
            row[f"{j['name']}_current_unverified"] = st.get("current_unverified")
            row[f"{j['name']}_voltage_V"] = st.get("voltage")
            row[f"{j['name']}_temp_C"] = st.get("temp")
        lean = self._lean_now()
        row["lean_deg"] = lean
        for sd in "LR":
            row[f"{sd}_foot_world_pitch_deg"] = self._foot_world_now(sd, lean)
        imu = self.imu.get("data") if self.imu["ok"] else None
        for k3, ax in enumerate("xyz"):
            row[f"imu_acc_{ax}_g"] = imu["acc_g"][k3] if imu else None
            row[f"imu_gyr_{ax}_dps"] = imu["gyr_corr_dps"][k3] if imu else None
        S["rows"].append(row)
        if t0 < S["t_end"]:
            return
        self.slow.pop("msnap", None)
        rows = S["rows"]
        stats = {}
        for k in rows[0]:
            if k == "t":
                continue
            v = [r[k] for r in rows if isinstance(r.get(k), (int, float))]
            if v:
                m = sum(v) / len(v)
                stats[k] = {"mean": round(m, 4), "sd": round((sum((x - m) ** 2 for x in v) / len(v)) ** 0.5, 4),
                            "n": len(v)}
        out = BENCH / "measure" / f"{stamp()}_{S['fields']['tag']}"
        out.mkdir(parents=True, exist_ok=True)
        with open(out / "snap.csv", "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows([{k: (round(v - rows[0]["t"], 4) if k == "t" else v) for k, v in r.items()} for r in rows])
        (out / "summary.json").write_text(json.dumps(
            {"date": S["date"], "fields": S["fields"], "context": S["ctx"], "window_s": MEASURE_SNAP_S,
             "conditions": {"supply": "bench PSU via buck module", "surface": "as noted (sandpaper unless noted)",
                            "foot_world_pitch": "-lean + hip - knee + ankle (encoders), toe up +"},
             "stats": stats}, indent=2))
        fw = {sd: stats.get(f"{sd}_foot_world_pitch_deg", {}).get("mean") for sd in "LR"}
        self.slow["msnap_last"] = {"path": rel(out), "fields": S["fields"],
                                   "lean_deg": stats.get("lean_deg", {}).get("mean"), "foot_deg": fw}
        self.log(f"measure snapshot -> {rel(out)} (lean {stats.get('lean_deg', {}).get('mean', float('nan')):+.2f}, "
                 f"feet L {fw['L'] if fw['L'] is not None else float('nan'):+.2f} / "
                 f"R {fw['R'] if fw['R'] is not None else float('nan'):+.2f} deg)")

    # --- hold log: what the robot does between slow-gait moves (2026-12-29: it tipped 3.3 deg unlogged) ---
    def _hold_start(self, C: dict) -> None:
        if self.slow.get("hold"):
            self._hold_save()
        self.slow["hold"] = {"after": C["step"], "t0": time.perf_counter(), "rows": [], "next_t": 0.0,
                             "date": dt.datetime.now().isoformat(timespec="seconds")}

    def _hold_tick(self, t0: float) -> None:
        H = self.slow.get("hold")
        if not H:
            return
        if (self.coord or self.gait_active() or (self.test and self.test.get("phase") == "moving")
                or self.v21.active() or t0 - H["t0"] > HOLD_LOG_MAX_S):
            self._hold_save()
            return
        if t0 < H["next_t"]:
            return
        H["next_t"] = t0 + 1.0 / HOLD_LOG_HZ
        row = {"t_s": round(t0 - H["t0"], 3)}
        for j in self.joints:
            st = self.state.get(j["id"], {})
            c = self.cmd.get(j["id"]) if isinstance(self.cmd, dict) else self.cmd[j["id"]]
            row[f"{j['name']}_goal_deg"] = None if c is None else round(self.to_deg(j, c), 3)
            row[f"{j['name']}_meas_deg"] = round(self.to_deg(j, st["pos"]), 3) if st.get("ok") else None
            row[f"{j['name']}_current_unverified"] = st.get("current_unverified")
        lean = self._lean_now()
        row["lean_deg"] = None if lean is None else round(lean, 3)
        for sd in "LR":
            v = self._foot_world_now(sd, lean)
            row[f"{sd}_foot_world_pitch_deg"] = None if v is None else round(v, 3)
        imu = self.imu.get("data") if self.imu["ok"] else None
        for k3, ax in enumerate("xyz"):
            row[f"imu_acc_{ax}_g"] = round(imu["acc_g"][k3], 4) if imu else None
            row[f"imu_gyr_{ax}_dps"] = round(imu["gyr_corr_dps"][k3], 3) if imu else None
        H["rows"].append(row)

    def _hold_save(self) -> None:
        H = self.slow.pop("hold", None)
        if not H or not H["rows"]:
            return
        rows = H["rows"]
        out = BENCH / "slow_gait" / f"{stamp()}_hold_after_{H['after'].replace(' ', '_')}"
        out.mkdir(parents=True, exist_ok=True)
        with open(out / "hold.csv", "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
        col = lambda k: [r[k] for r in rows if r.get(k) is not None]  # noqa: E731
        ln = col("lean_deg")
        moved = {}
        for j in self.joints:
            m = col(f"{j['name']}_meas_deg")
            moved[j["name"]] = round(m[-1] - m[0], 3) if m else None
        summ = {"after": H["after"], "date": H["date"], "duration_s": rows[-1]["t_s"],
                "lean_deg": None if not ln else {"start": ln[0], "end": ln[-1], "min": min(ln), "max": max(ln)},
                "lean_change_deg": None if not ln else round(ln[-1] - ln[0], 3),
                "foot_world_pitch_deg": {sd: (lambda v: None if not v else {"start": v[0], "end": v[-1], "min": min(v)})(
                    col(f"{sd}_foot_world_pitch_deg")) for sd in "LR"},
                "joint_meas_change_deg": moved}
        (out / "summary.json").write_text(json.dumps(summ, indent=2))
        if ln and abs(ln[-1] - ln[0]) > 1.0:
            self.log(f"hold after {H['after']}: pelvis lean changed {ln[-1] - ln[0]:+.1f} deg in {rows[-1]['t_s']:.0f} s "
                     f"(logged {out.name})")

    def _assist_offset(self, C: dict, side: str, s: float, phi: float, ad: float, meas: float | None,
                       t0: float, chain: float | None = None, cur: int | None = None) -> dict:
        """Ankle offset (deg, added to the goal) for one leg of a slow-gait move at path progress s."""
        adj, G = self.slow["adj"], C["guard"]
        A = G["assist"]
        name, sl = self._slow_stage_at(C, s)
        hd = math.degrees(A["hover_mm"] / TOE_LEVER_MM)
        r = lambda v: (lambda x: x * x * (3 - 2 * x))(max(0.0, min(1.0, v / 0.3)))  # noqa: E731 smoothstep, 30 %
        hov, p = 0.0, name.split()
        b = adj["backoff"][side]
        if self._up_side(name) == side and not name.startswith("undo"):
            hov = hd * r(sl) + b
        elif len(p) == 3 and p[2] == "slide" and p[1] != side and G.get("land"):
            Ld = G["land"]                               # landing: hover out over LAND_S with the progress held
            f = 1.0 if Ld["done"] else min(1.0, Ld["t"] / LAND_S)
            hov = (hd + b) * (1.0 - r(0.3 * f))
            if Ld["done"]:
                adj["backoff"][side] = adj["backoff_goal"][side] = 0.0
        elif ((len(p) == 3 and p[2] == "slide" and p[1] != side)
              or (p[0] == "undo" and self._up_side(" ".join(p[1:])) == side)):
            hov = (hd + b) * (1.0 - r(sl))
            if sl >= 0.3:
                adj["backoff"][side] = adj["backoff_goal"][side] = 0.0
        w = max(0.0, min(1.0, (3.0 - abs(phi)) / 2.0))
        if A.get("land") and len(p) == 3 and p[2] == "slide" and p[1] != side:
            w = 1.0                                      # toe foot of a slide: stop-short comp on (landing + slide)
        elif A.get("land") and len(p) == 3 and p[2] == "down" and p[1] == side:
            w = max(w, 1.0 - r(sl))                      # ... faded out as that foot comes down flat
        lean = G.get("lean")
        fpw = None if chain is None or lean is None else -lean + chain   # world foot pitch, toe up + (logged)
        pr = adj.setdefault("press", {"L": 0.0, "R": 0.0})
        toe_slide = len(p) == 3 and p[2] == "slide" and p[1] != side
        if toe_slide and A.get("toe_press"):
            Ld = G.get("land")
            lr = self.slow.get("lean_ready")
            gated = lean is not None and lr is not None and lean < lr - TOE_PRESS_LEAN_GATE_DEG
            if gated and not G["paused"]:
                # lean gate (2027-01-02): with the body turned back, the toe foot's world pitch (IMU lean + joints) reads
                # shallow although the pad has not moved; pressing it then pushes the body further back (every R slide
                # at s 0.35-0.6: lean -3..-6.6, L toe "shallow" -13..-14, press wound to -2.7..-3.7, L ankle 150 mA-ish).
                # Behind the ready lean by more than the gate the press does not wind and relaxes toward 0.
                pr[side] = min(0.0, pr[side] + TOE_PRESS_MAX_RATE_DPS * G["dt"])
                G["press_gated_s"] = G.get("press_gated_s", 0.0) + G["dt"]   # toe leg only
            elif (not Ld or Ld["done"]) and not G["paused"] and fpw is not None and adj["pelvis"] == 0.0:
                tgt = min(TOE_PRESS_TARGET_DEG, -float((self.slow.get("plan") or {}).get("theta") or 0.0))
                if p[1] == "R":                          # "3 R slide": L toe foot, see R_SLIDE_TOE_PRESS_DEG
                    tgt = max(tgt, R_SLIDE_TOE_PRESS_DEG)
                e = tgt - fpw                             # < 0: toe not down far enough -> plantarflex more
                #                                           (target: -11 deg or the plan's toe angle if larger)
                ex = abs(e) - TOE_PRESS_DEADBAND_DEG
                if ex > 0:
                    v = pr[side] + math.copysign(min(TOE_PRESS_MAX_RATE_DPS, TOE_PRESS_GAIN_PER_S * ex) * G["dt"], e)
                    pr[side] = max(-TOE_PRESS_LIMIT_DEG, min(0.0, v))
            press = pr[side]
        elif len(p) == 3 and p[2] == "down" and p[1] == side and A.get("toe_press"):
            press = pr[side] * (1.0 - r(sl))            # faded out as that foot comes down flat
        else:
            pr[side] = press = 0.0
        fk = adj.setdefault("flat_keep", {"L": 0.0, "R": 0.0})
        if len(p) == 3 and p[2] == "slide" and p[1] == side and A.get("flat_keep"):
            # sliding foot: keep it flat (2026-12-31 01:10: every L slide ended with the body ~2.5 deg forward and
            # the L heel 1-3 deg up, joints on target; then the R down pull stopped on the heel-up test)
            if fpw is not None:                           # also while the guard holds the progress (01:19: the
                dev = fpw - phi                           # heel rose during a 9 s pause) -- heel up -> negative
                if dev < -FLAT_KEEP_DEADBAND_DEG:
                    fk[side] = min(FLAT_KEEP_LIMIT_DEG, fk[side] + min(FLAT_KEEP_MAX_RATE_DPS, FLAT_KEEP_GAIN_PER_S
                                   * (-dev - FLAT_KEEP_DEADBAND_DEG)) * G["dt"])      # dorsiflex: heel down
                elif dev > FLAT_KEEP_DEADBAND_DEG:
                    fk[side] = max(0.0, fk[side] - min(FLAT_KEEP_MAX_RATE_DPS, FLAT_KEEP_GAIN_PER_S
                                   * (dev - FLAT_KEEP_DEADBAND_DEG)) * G["dt"])       # toe up: back off only
            keep = fk[side]
            G.setdefault("flat_keep_max", {})[side] = max(G.get("flat_keep_max", {}).get(side, 0.0), keep)
        elif len(p) == 3 and p[2] == "up" and p[1] != side and A.get("up_flat"):
            # flat foot of an up stage = the slider of the next slide: keep its rear wheel down (2026-12-31 01:45: in
            # 2 L up the body rocked back then forward at s 0.55-0.75 as the L toe pad met the floor, the R heel rose
            # 3.5 deg and stayed up -2.9 deg for 11 s; the R slide pre-check refused). Same law as flat_keep, on the
            # same offset, so the next slide's flat_keep carries it on; also while the guard holds the progress
            if fpw is not None:
                dev = fpw - phi                           # heel up -> negative
                # 2027-01-02 01:27: once up_back has acted in this stage (the body tipped forward), a raised heel of the
                # flat foot is that tip, not a foot off its wheels: pressing it down (dorsiflexing) turns the body
                # forward again. In that L up up_flat wound to +3.0 on the R ankle against up_back's -2.5, the L up
                # ended +1.6 deg forward and the R slide pre-check refused. Then up_flat holds (may back off only).
                tipped = G.get("upb_on") == name
                if tipped and dev < -FLAT_KEEP_DEADBAND_DEG:
                    G["up_flat_held_s"] = G.get("up_flat_held_s", 0.0) + G["dt"]
                elif dev < -FLAT_KEEP_DEADBAND_DEG:
                    fk[side] = min(FLAT_KEEP_LIMIT_DEG, fk[side] + min(FLAT_KEEP_MAX_RATE_DPS, FLAT_KEEP_GAIN_PER_S
                                   * (-dev - FLAT_KEEP_DEADBAND_DEG)) * G["dt"])
                elif dev > FLAT_KEEP_DEADBAND_DEG:
                    fk[side] = max(0.0, fk[side] - min(FLAT_KEEP_MAX_RATE_DPS, FLAT_KEEP_GAIN_PER_S
                                   * (dev - FLAT_KEEP_DEADBAND_DEG)) * G["dt"])
            keep = fk[side]
            G.setdefault("up_flat_max", {})[side] = max(G.get("up_flat_max", {}).get(side, 0.0), keep)
        elif len(p) == 3 and p[2] == "slide" and p[1] == side and A.get("up_flat"):
            keep = fk[side]                               # flat_keep off: hold what the up stage built, unchanged
        elif len(p) == 3 and p[2] == "down" and p[1] != side and (A.get("flat_keep") or A.get("up_flat")):
            keep = fk[side] * (1.0 - r(sl))               # faded out over the first 30 % of the next down stage
        else:
            fk[side] = keep = 0.0
        hdn = adj.setdefault("heel_down", {"L": 0.0, "R": 0.0})
        if len(p) == 3 and p[2] == "down" and A.get("heel_down"):
            # both feet planned flat: from s >= HEEL_DOWN_FROM press a raised heel (rear wheel) back down by dorsiflexing
            # that ankle (user 2026-12-31 01:3x: after R down the L rear wheel stayed slightly up, L -1.5 / R -2.0 deg,
            # and the L up pre-check refused on the heel test)
            if sl >= HEEL_DOWN_FROM and fpw is not None:
                dev = fpw - phi                           # heel up -> negative
                if dev < -HEEL_DOWN_DEADBAND_DEG:
                    hdn[side] = min(HEEL_DOWN_LIMIT_DEG, hdn[side] + min(HEEL_DOWN_MAX_RATE_DPS, HEEL_DOWN_GAIN_PER_S
                                    * (-dev - HEEL_DOWN_DEADBAND_DEG)) * G["dt"])
                elif dev > HEEL_DOWN_DEADBAND_DEG:
                    hdn[side] = max(0.0, hdn[side] - min(HEEL_DOWN_MAX_RATE_DPS, HEEL_DOWN_GAIN_PER_S
                                    * (dev - HEEL_DOWN_DEADBAND_DEG)) * G["dt"])
            heel = hdn[side]
            G.setdefault("heel_down_max", {})[side] = max(G.get("heel_down_max", {}).get(side, 0.0), heel)
        elif self._up_side(name) and not name.startswith("undo") and A.get("heel_down"):
            heel = hdn[side] * (1.0 - r(sl))              # faded out over the first 30 % of the up stage
        else:
            hdn[side] = heel = 0.0
        keep += heel                                      # logged with the slider flat-keep (same kind of offset)
        fwd = 0.0                                    # slide_fwd: same on both ankles, "3 R slide" only
        if A.get("slide_fwd") and name == "3 R slide":
            Ld = G.get("land")
            v = 0.0 if (Ld and not Ld["done"]) else max(0.0, min(1.0, (sl - R_SLIDE_FWD_IN[0]) / (R_SLIDE_FWD_IN[1] - R_SLIDE_FWD_IN[0])))
            f_in = v * v * (3 - 2 * v)
            u = max(0.0, min(1.0, (1.0 - sl) / (1.0 - R_SLIDE_FWD_OUT_FROM)))
            fwd = A.get("slide_fwd_deg", 0.75) * f_in * u * u * (3 - 2 * u)
            G["slide_fwd_max"] = max(G.get("slide_fwd_max", 0.0), fwd)
        lub = 0.0                                    # lup_back: same on both ankles, "2 L up" and the R slide landing
        if A.get("lup_back"):
            B = A.get("lup_back_deg", 1.5)
            if name == "2 L up":
                u = max(0.0, min(1.0, (sl - LUP_BACK_IN[0]) / (LUP_BACK_IN[1] - LUP_BACK_IN[0])))
                lub = -B * u * u * (3 - 2 * u)
                self.slow["lup_back_applied"] = -lub          # read by the R slide pre-check
            elif name == "3 R slide" and self.slow.get("lup_back_applied"):
                Ld = G.get("land")
                f_in = 1.0 if (not Ld or Ld["done"]) else min(1.0, Ld["t"] / LAND_S)
                lub = -self.slow["lup_back_applied"] * (1.0 - f_in * f_in * (3 - 2 * f_in))
            G["lup_back_max"] = max(G.get("lup_back_max", 0.0), -lub)
        if A.get("rup_back"):                        # rup_back: the mirror for "2 R up" and the L slide landing
            B = A.get("rup_back_deg", 1.0)
            if name == "2 R up":
                u = max(0.0, min(1.0, (sl - LUP_BACK_IN[0]) / (LUP_BACK_IN[1] - LUP_BACK_IN[0])))
                lub = -B * u * u * (3 - 2 * u)
                self.slow["rup_back_applied"] = -lub          # read by the L slide pre-check
            elif name == "3 L slide" and self.slow.get("rup_back_applied"):
                Ld = G.get("land")
                f_in = 1.0 if (not Ld or Ld["done"]) else min(1.0, Ld["t"] / LAND_S)
                lub = -self.slow["rup_back_applied"] * (1.0 - f_in * f_in * (3 - 2 * f_in))
            G["rup_back_max"] = max(G.get("rup_back_max", 0.0), -lub if name in ("2 R up", "3 L slide") else 0.0)
        ltb = 0.0                                    # ltoe_bias: L ankle only, while the L foot is the toe foot
        if A.get("ltoe_bias") and side == "L":
            Bt = A.get("ltoe_bias_deg", 1.25)
            if name == "2 L up":
                u = max(0.0, min(1.0, (sl - LTOE_BIAS_IN[0]) / (LTOE_BIAS_IN[1] - LTOE_BIAS_IN[0])))
                ltb = Bt * u * u * (3 - 2 * u)
                self.slow["ltoe_bias_applied"] = ltb
            elif name == "3 R slide" and self.slow.get("ltoe_bias_applied"):
                ltb = self.slow["ltoe_bias_applied"]          # as the L up left it (not applied without an L up)
            elif name == "1 L down" and self.slow.get("ltoe_bias_applied"):
                u = max(0.0, min(1.0, sl / LTOE_BIAS_OUT))
                ltb = self.slow["ltoe_bias_applied"] * (1.0 - u * u * (3 - 2 * u))
            elif name == "2 R up":
                self.slow["ltoe_bias_applied"] = 0.0          # the L down before it has taken the bias out
            G["ltoe_bias_max"] = max(G.get("ltoe_bias_max", 0.0), ltb)
        flat = adj["pelvis"] + press + keep + fwd + lub + ltb    # ltb: L toe foot only; pelvis: same on both ankles; press: toe foot only; keep: slider / heel down
        if meas is not None:
            G.setdefault("toe_err", {})[side] = (ad + hov + flat) - meas   # vs the wanted goal (comp excluded)
        comp_prev = adj["comp"][side]
        if A["comp"] and not G["paused"] and meas is not None and w >= 0.999:
            e = (ad + hov + flat) - meas
            ex = abs(e) - COMP_DEADBAND_DEG
            if ex > 0:
                c = adj["comp"][side] + math.copysign(min(COMP_MAX_RATE_DPS, COMP_GAIN_PER_S * ex) * G["dt"], e)
                lim = COMP_LIMIT_SIDE_DEG.get(side, COMP_LIMIT_DEG)
                adj["comp"][side] = max(-lim, min(lim, c))
        stl = G.setdefault("stall", {}).get(side)
        want = ad + hov + flat
        if stl is None or stl["stage"] != name:
            stl = G["stall"][side] = {"stage": name, "ref_t": t0, "ref_m": meas, "ref_g": want, "cap": None, "dir": 0.0}
        if A["comp"] and meas is not None:
            if G["paused"] or stl["ref_m"] is None or abs(meas - stl["ref_m"]) > STALL_MOVE_DEG:
                stl["ref_t"], stl["ref_m"], stl["ref_g"] = t0, meas, want     # moved (or paused): restart the window
            e = want - meas
            if (stl["cap"] is None and not G["paused"] and w >= 0.999 and cur is not None and cur >= STALL_CURRENT
                    and abs(e) > COMP_DEADBAND_DEG and t0 - stl["ref_t"] >= STALL_WINDOW_S
                    and (want - stl["ref_g"]) * math.copysign(1.0, e) >= STALL_GOAL_MOVE_DEG):
                c0 = adj["comp"][side]
                stl["dir"] = math.copysign(1.0, e)
                stl["cap"] = c0 - stl["dir"] * min(STALL_BACKOFF_DEG, abs(c0)) if c0 * e > 0 else c0
                G.setdefault("stall_events", []).append({"stage": name, "side": side, "s": round(sl, 3),
                                                         "comp_deg": round(c0, 2), "err_deg": round(e, 2),
                                                         "current": cur, "meas_deg": round(meas, 2)})
                self.log(f"{name}: {side} ankle stalled at {meas:+.1f} deg (goal moved "
                         f"{want - stl['ref_g']:+.1f} deg in {t0 - stl['ref_t']:.1f} s, current {cur}); comp stops "
                         f"winding, goal held <= {STALL_HOLD_ERR_DEG:g} deg beyond the reading for the rest of the stage")
            if stl["cap"] is not None:
                c = adj["comp"][side]
                if (c - comp_prev) * stl["dir"] > 0:           # no further winding in the stalled direction
                    c = comp_prev
                if (c - stl["cap"]) * stl["dir"] > 0:          # wound past the cap: back off at the set rate
                    c = c - stl["dir"] * min(STALL_BACKOFF_DPS * G["dt"], (c - stl["cap"]) * stl["dir"])
                adj["comp"][side] = c
        if not A["comp"]:
            adj["comp"][side] = 0.0
        comp = w * adj["comp"][side]
        hold = adj.setdefault("stall_hold", {"L": 0.0, "R": 0.0})   # persists across moves: not part of the carry
        if side not in G["carry"]:
            G["carry"][side] = adj["last_off"][side] - (comp + hov + flat + hold[side])
        fade = max(0.0, 1.0 - (t0 - G["t_wall0"]) / ASSIST_CARRY_S)
        off = comp + hov + flat + G["carry"][side] * fade
        sdir = adj.setdefault("stall_dir", {"L": 0.0, "R": 0.0})
        if stl["cap"] is not None:
            sdir[side] = stl["dir"]
        tgt = 0.0
        if sdir[side] and meas is not None:   # also in the next stages, until the plan comes back within reach
            x = (meas + sdir[side] * STALL_HOLD_ERR_DEG) - (ad + off)   # adding x puts the goal exactly that far beyond
            if x * sdir[side] < 0:
                tgt = x
        rate = STALL_HOLD_IN_DPS if tgt else STALL_HOLD_OUT_DPS       # follow the reading; release slowly once free
        hold[side] += max(-rate * G["dt"], min(rate * G["dt"], tgt - hold[side]))
        if stl["cap"] is None and not tgt and abs(hold[side]) < 1e-3:
            hold[side], sdir[side] = 0.0, 0.0
        off += hold[side]
        adj["last_off"][side] = off
        G.setdefault("fpw", {})[side] = fpw          # read by the down pull's toe-up guard next loop
        G.setdefault("fpw_dev", {})[side] = None if fpw is None else fpw - phi   # vs the plan: heel-up guard
        return {"off": off, "comp": comp, "hover": hov, "flat": flat, "press": press, "keep": keep, "fwd": fwd, "lub": lub, "ltb": ltb,
                "stall": stl["cap"] is not None, "stall_hold": hold[side],
                "foot_world": fpw}

    # --- moonwalk-ready pose (static path from ready_pose.py) ---
    def _tilt_change(self, C: dict) -> float | None:
        g0, d = C.get("g0"), (self.imu.get("data") if self.imu["ok"] else None)
        if not g0 or not d:
            return None
        a = d["acc_g"]
        na, n0 = math.sqrt(sum(v * v for v in a)), math.sqrt(sum(v * v for v in g0))
        if na < 0.3 or n0 < 0.3:
            return None
        c = sum(x * y for x, y in zip(a, g0)) / (na * n0)
        return math.degrees(math.acos(max(-1.0, min(1.0, c))))

    def _ready_start(self, c: dict, back: bool) -> None:
        name = "back to standing" if back else "standing -> ready"
        P = self.ready["plan"] if back else c.get("plan")
        if not P:
            self.log(f"ready pose {name} refused: " + ("not in the ready pose" if back else c.get("plan_error", "no plan")))
            return
        busy = (self.coord or self.gait_active() or (self.test and self.test["phase"] == "moving") or self.v21.active())
        if busy:
            self.log(f"ready pose {name} refused: another move is running")
            return
        if any(not self.calibrated(j) for j in self.joints):
            self.log(f"ready pose {name} refused: calibrate all joints first")
            return
        if any(self.cmd[i] is None or not self.state.get(i, {}).get("ok") for i in self.ids):
            self.log(f"ready pose {name} refused: all 6 servos must be on and driven here (run the stand test first)")
            return
        S = P["samples"][::-1] if back else P["samples"]
        lo, hi = READY_LIMITS["duration_s"]
        T = max(lo, min(hi, float(c.get("duration_s", P.get("duration_s", READY_DEFAULT["duration_s"])))))
        where = "the ready pose (go there first)" if back else "the standing pose (run the stand test first)"
        C = self._path_build(f"ready pose: {name}", S, T, READY_START_TOL_DEG, where)
        if not C:
            return
        C.update(kind="ready", back=back, plan=P)
        self._path_go(C)
        self.ready["state"] = "returning" if back else "going"
        if not back:
            self.ready["plan"] = P
        self.log(f"ready pose {name}: {C['total_deg']:.1f} deg of joint travel in {T:.0f} s (peak {C['speed_dps']:.1f} "
                 f"deg/s), plan min static margin {P['min_margin_mm']:.1f} mm"
                 + ("" if C["g0"] else " — IMU not running: no tilt abort"))

    def _path_build(self, label: str, S: list, T: float, tol_deg: float, where: str,
                    off: dict | None = None) -> dict | None:
        """Checks the commanded pose against S[0]; builds the path-move dict (not started). Logs and returns None
        when refused. Gaps up to tol_deg are blended out over the first 10 % of the path."""
        worst, gap = 0.0, {}
        for side in "LR":
            for m, n in enumerate(("hip", "knee", "ankle")):
                j = self.joint_by_name(f"{side}_{n}_pitch")
                gap[(side, m)] = (self.to_deg(j, self.cmd[j["id"]]) - (off or {}).get(j["name"], 0.0)
                                  - S[0]["q"][side][m])
                worst = max(worst, abs(gap[(side, m)]))
        if worst > tol_deg:
            self.log(f"{label} refused: commanded pose is {worst:.1f} deg away from {where}")
            return None
        legs, u = [], [0.0]
        nb = max(1, (len(S) - 1) // 10)
        for side in "LR":
            L = {"names": (f"{side}_hip_pitch", f"{side}_knee_pitch", f"{side}_ankle_pitch"),
                 "h": [o["q"][side][0] for o in S], "k": [o["q"][side][1] for o in S],
                 "phi": [o["phi"][side] for o in S], "a": [o["q"][side][2] for o in S]}
            for i in range(nb + 1):           # blend the start gap out (phi gets the hip-knee-ankle sum of the gap)
                w = 1.0 - i / nb
                gh, gk, ga = (gap[(side, m)] * w for m in range(3))
                L["h"][i] += gh
                L["k"][i] += gk
                L["a"][i] += ga
                L["phi"][i] += gh - gk + ga
            legs.append(L)
        for a, b in zip(S, S[1:]):   # path parameter = largest joint change so far (even joint speed)
            u.append(u[-1] + max(abs(b["q"][sd][m] - a["q"][sd][m]) for sd in "LR" for m in range(3)))
        total = u[-1]
        u = [v / total for v in u] if total > 0 else [i / (len(u) - 1) for i in range(len(u))]
        peak = 1.875 * total / T
        if peak > READY_MAX_PEAK_DPS:
            self.log(f"{label} refused: {T:.0f} s needs {peak:.0f} deg/s peak (> {READY_MAX_PEAK_DPS:.0f})")
            return None
        return {"label": label, "T": T, "u": u, "legs": legs, "speed_dps": peak, "total_deg": total,
                "miss": {i: 0 for i in self.ids}, "rows": [], "progress": 0.0, "samples": S}

    def _path_go(self, C: dict) -> None:
        if self.test and self.test["phase"] == "holding":
            self._abort_test(f"{C['label']} started")   # the hold so far is still logged
        d = self.imu.get("data") if self.imu["ok"] else None
        C.update(t0=time.perf_counter(), g0=list(d["acc_g"]) if d else None,
                 date=dt.datetime.now().isoformat(timespec="seconds"))
        if C.get("kind") == "slow":
            C["guard"] = {"t_wall0": C["t0"], "t_prev": None, "s_prev": 0.0, "stage": None, "lean0": None,
                          "lean_change": None, "max_abs_lean_change": 0.0, "paused": False, "pause_t": None,
                          "calm_s": 0.0, "paused_s": 0.0, "events": [], "carry": {}, "dt": 0.0,
                          "assist": dict(self.slow["assist"]),
                          "measure": dict(self.slow["measure"], stops_s=list(self.slow["measure"]["stops_s"])),
                          "mstops": [], "mpause": None, "measure_s": 0.0}
            K = C.get("cont")
            bounds = ([0] + K["end_idx"]) if K else [0, len(C["samples"]) - 1]
            C["a_peak"] = {L["names"][0][0]: [max(L["a"][a:b + 1]) for a, b in zip(bounds, bounds[1:])]
                           for L in C["legs"]}
        self.coord = C
        for L in C["legs"]:
            for n, v in zip(L["names"], (L["h"][-1], L["k"][-1], L["a"][-1])):
                j = self.joint_by_name(n)
                self.target[j["id"]] = self.to_counts(j, v)

    def _ready_finish(self, C: dict) -> None:
        self.ready["state"] = "standing" if C["back"] else "ready"
        self._save_ready(C, "done")
        self.log(f"{C['label']}: reached, holding")

    def _ready_abort(self, why: str) -> None:
        """Abort the running path move (ready pose or slow gait)."""
        C = self.coord
        self._coord_stop()
        kind = C.get("kind") if C else None
        if kind == "slow":
            self.slow.update(state="aborted", pos=None, auto=0, next_t=None)
            self._save_slow(C, f"aborted: {why}")
        else:
            self.ready["state"] = "aborted"
            if C and "u" in C:
                self._save_ready(C, f"aborted: {why}")
        held = [i for i in self.ids if self.cmd[i] is not None]
        self.log(f"{C['label'] if C else 'move'} aborted: {why}" + (" (holding where it was)" if held else " (torque off)"))

    def _save_ready(self, C: dict, outcome: str) -> None:
        rows = C["rows"]
        per = {}
        for n in JOINT_ORDER:
            e = [abs(r[f"{n}_meas_deg"] - r[f"{n}_target_deg"]) for r in rows if r.get(f"{n}_meas_deg") is not None]
            per[n] = {"max_abs_err_deg": round(max(e), 3) if e else None,
                      "max_temp_C": max((r[f"{n}_temp_C"] or 0 for r in rows), default=None)}
        tilts = [r["imu_tilt_change_deg"] for r in rows if r.get("imu_tilt_change_deg") is not None]
        P = C["plan"]
        out = BENCH / "ready_pose" / f"{stamp()}_{'back' if C['back'] else 'go'}"
        out.mkdir(parents=True, exist_ok=True)
        if rows:
            with open(out / "move.csv", "w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
                w.writeheader()
                w.writerows(rows)
        res = {"outcome": outcome, "ran_s": rows[-1]["t_s"] if rows else 0, "duration_s": C["T"],
               "peak_joint_dps": round(C["speed_dps"], 2), "joints": per,
               "max_imu_tilt_change_deg": round(max(tilts), 2) if tilts else None}
        (out / "summary.json").write_text(json.dumps({
            "date": C["date"], "direction": "back to standing" if C["back"] else "standing -> ready",
            "conditions": {"supply": "bench PSU via buck module", "servo_pid": "factory (mode 4, P/D 32/40)",
                           "model": "cad/v7 r1 URDF static model (static_model.py)",
                           "error": "measured - target of the same loop (target leads by one loop)"},
            "plan": {k: P[k] for k in ("toe", "back_mm", "theta_deg", "hip_mm", "stand_hip_mm", "switch_deg",
                                       "min_margin_mm")},
            "result": res}, indent=2))
        res["path"] = rel(out)
        self.ready["last"] = res
        self.log(f"ready pose log -> {res['path']}")

    # --- slow moonwalk, stage by stage ---
    def _slow_action(self, c: dict) -> None:
        act, SL = c["action"], self.slow
        if act == "slow_plan":
            return
        if act == "slow_assist":          # allowed any time; a running move keeps the values it started with
            return self._slow_assist_set(c)
        if act == "slow_stop" and self.coord and self.coord.get("cont"):
            return self._slow_cont_stop()
        if act == "slow_stop":            # stop auto-continue after the current stage
            SL["auto"], SL["next_t"] = 0, None
            self.log("slow gait: auto-continue off (the running stage finishes)")
            return
        if self.coord or self.gait_active() or (self.test and self.test["phase"] == "moving"):
            self.log(f"slow gait {act[5:]} refused: another move is running")
            return
        P = SL["plan"]
        if not P:
            self.log("slow gait refused: press Plan first" + (f" ({SL['preview_error']})" if SL["preview_error"] else ""))
            return
        if any(not self.calibrated(j) for j in self.joints) or any(
                self.cmd[i] is None or not self.state.get(i, {}).get("ok") for i in self.ids):
            self.log("slow gait refused: all 6 servos must be calibrated, on and driven here (run the stand test first)")
            return
        prm = SL["params"]
        if act == "slow_enter":
            self.slow["adj"] = self._assist_fresh()   # fresh compensation; the path start blends out any old offset
            C = self._path_build("slow gait: standing -> ready", P["ready_L"]["samples"], prm["stage_s"],
                                 READY_START_TOL_DEG, "the standing pose (run the stand test first)")
            if C:
                C.update(kind="slow", step="enter", next_pos=0, plan=P)
        elif act == "slow_exit":
            if SL["pos"] not in (0, 3):
                self.log("slow gait: leave from a ready pose only (after stage 3 or 6)")
                return
            R = P["ready_L"] if SL["pos"] == 0 else P["ready_R"]
            C = self._path_build("slow gait: ready -> standing", R["samples"][::-1], prm["stage_s"], READY_BLEND_DEG,
                                 "the ready pose", off=self._assist_off_by_joint())
            if C:
                C.update(kind="slow", step="exit", next_pos=None, plan=P)
        elif act == "slow_next":
            if SL["pos"] is None:
                self.log("slow gait: go to the ready pose first (Standing -> ready)")
                return
            k = SL["pos"]
            st = P["stages"][k]
            if self._up_side(st["name"]) and SL["assist"].get("precheck") and self._slow_precheck(st["name"]):
                SL["auto"], SL["next_t"] = 0, None
                SL["state"] = f"holding before stage {st['name']} (pre-check refused)"
                return
            if st["slide"] and SL["assist"].get("precheck") and self._slide_precheck(st["name"]):
                SL["auto"], SL["next_t"] = 0, None
                SL["state"] = f"holding before stage {st['name']} (slide pre-check refused)"
                return
            if self._up_side(st["name"]):
                SL["up_start"] = {"stage": st["name"], "lean": self._lean_now()}   # reference of the slide check
                SL.setdefault("up_last", {})[self._up_side(st["name"])] = SL["up_start"]["lean"]   # down pull ref
            C = self._path_build(f"slow gait: stage {st['name']}", st["samples"], prm["stage_s"], READY_BLEND_DEG,
                                 f"the start of stage {st['name']}", off=self._assist_off_by_joint())
            if C:
                C.update(kind="slow", step=st["name"], next_pos=(k + 1) % 6, plan=P)
                C["precheck"] = SL["precheck"] if (self._up_side(st["name"]) or st["slide"]) else None
                SL["auto"] = max(0, int(c.get("count", 1)) - 1)
        elif act == "slow_cont":
            C = self._slow_cont_build(c, P, prm)
        elif act == "slow_undo":
            if SL["pos"] is None or not SL["done"]:
                self.log("slow gait: nothing to undo")
                return
            k = (SL["pos"] - 1) % 6
            st = P["stages"][k]
            if st["slide"]:
                self.log(f"slow gait: cannot undo {st['name']} (the sliding foot would have to roll forward; the "
                         "one-way wheels lock)")
                return
            C = self._path_build(f"slow gait: undo {st['name']}", st["samples"][::-1], prm["stage_s"],
                                 READY_BLEND_DEG, f"the end of stage {st['name']}", off=self._assist_off_by_joint())
            if C:
                C.update(kind="slow", step="undo " + st["name"], next_pos=k, plan=P)
                SL["auto"] = 0
        else:
            self.log(f"unknown slow gait action {act}")
            return
        if not C:
            return
        self._path_go(C)
        if C.get("cont"):
            C["cont"]["g0_t"] = C["t0"]
        SL.update(state=f"moving: {C['step']}", next_t=None)
        smin = min(o["margin_mm"] for o in C["samples"])
        self.log(f"{C['label']}: {C['total_deg']:.1f} deg in {C['T']:.0f} s (peak {C['speed_dps']:.1f} deg/s), "
                 f"planned min margin {smin:.1f} mm" + ("" if C["g0"] else " — IMU not running: no tilt abort"))

    def _foot_world_now(self, side: str, lean: float | None) -> float | None:
        """World pitch of one foot (toe up +) from the measured hip / knee / ankle and the IMU lean."""
        js = [self.joint_by_name(f"{side}_{n}_pitch") for n in ("hip", "knee", "ankle")]
        st = [self.state.get(j["id"], {}) for j in js]
        if lean is None or not all(x.get("ok") for x in st):
            return None
        h, k, a = (self.to_deg(j, x["pos"]) for j, x in zip(js, st))
        return -lean + h - k + a

    def _lean_ref(self, up: str) -> tuple:
        """Lean reference of the pre-check before "2 <up> up" (also the target of the down-stage pelvis pull)."""
        other = "R" if up == "L" else "L"
        mir = self.slow["up_lean"].get(other)   # 2026-12-29: the ready-pose lean moved 1.45 deg between sessions;
        if mir is not None:                     # the mirrored up stage of this run is the better reference
            return mir, f"the start of {other} up"
        return self.slow["lean_ready"], "the ready pose"

    def _slide_precheck(self, name: str) -> str | None:
        """Before a slide: None if the pelvis lean is still within PRE_SLIDE_LEAN_DEG of the start of the up stage."""
        lean = self._lean_now()
        U = self.slow.get("up_start") or {}
        ref = U.get("lean")
        feet = {sd: self._foot_world_now(sd, lean) for sd in "LR"}
        dl = None if lean is None or ref is None else lean - ref
        asked = (self.slow.get("lup_back_applied", 0.0) if name == "3 R slide"
                 else self.slow.get("rup_back_applied", 0.0) if name == "3 L slide" else 0.0)   # the back lean lup_back / rup_back
        #                                          asked for widens the BACK side only (the IMU may not show all of it)
        r = {"stage": name, "lup_back_discount_deg": asked, "lean_deg": lean, "lean_ready_deg": self.slow["lean_ready"], "ref_deg": ref,
             "ref_name": f"the start of {U['stage']}" if U.get("stage") else "the start of the up stage",
             "lean_vs_ready_deg": dl, "feet_deg": feet, "ok": False, "reason": None, "wall": time.strftime("%H:%M:%S")}
        if lean is None:
            r["reason"] = "IMU not running"
        elif ref is None:
            r["reason"] = None                  # no up stage run in this session (e.g. resumed): nothing to compare
        elif dl > PRE_SLIDE_LEAN_DEG or dl < -(PRE_SLIDE_LEAN_DEG + asked):
            r["reason"] = (f"pelvis leans {dl:+.1f} deg vs {r['ref_name']} (beyond "
                           + (f"-{PRE_SLIDE_LEAN_DEG + asked:g}..+{PRE_SLIDE_LEAN_DEG:g}" if asked else f"+-{PRE_SLIDE_LEAN_DEG:g}")
                           + f"; {'back' if dl < 0 else 'forward'})")
        r["ok"] = r["reason"] is None
        self.slow["precheck"] = {k: (round(v, 2) if isinstance(v, float) else
                                     ({a: (None if b is None else round(b, 2)) for a, b in v.items()} if k == "feet_deg" else v))
                                 for k, v in r.items()}
        self.log(f"slow gait slide pre-check {name}: {'ok' if r['ok'] else 'REFUSED — ' + r['reason']} (lean "
                 f"{'—' if dl is None else format(dl, '+.1f')} deg vs {r['ref_name']}"
                 + (f"; back limit widened by the {asked:.1f} deg {'L' if name == '3 R slide' else 'R'} up back lean" if asked else "") + ")"
                 + ("" if r["ok"] else "; bring the pelvis back by hand or undo the up stage, or turn the pre-check off"))
        return r["reason"]

    def _slow_precheck(self, name: str) -> str | None:
        """Before an "up" stage: None if the robot sits as at the ready pose, else the reason to refuse."""
        lean = self._lean_now()
        up = self._up_side(name)
        mir = self.slow["up_lean"].get("R" if up == "L" else "L")
        ref, ref_name = self._lean_ref(up)
        feet = {sd: self._foot_world_now(sd, lean) for sd in "LR"}
        # the pelvis offset is a deliberate plantarflexion of BOTH ankles (down pelvis pull); with the feet flat it is
        # taken up by play, not by the heels (user 2026-12-30 00:53: rear wheels all down at -1.4 / -1.5 deg after a
        # -2.1 deg pull), so the heel test discounts it
        pel = min(0.0, self.slow["adj"].get("pelvis", 0.0)) if self.slow.get("adj") else 0.0
        feet_raw, feet = feet, {sd: (None if v is None else v - pel) for sd, v in feet.items()}
        dl = None if lean is None or ref is None else lean - ref
        r = {"stage": name, "lean_deg": lean, "lean_ready_deg": self.slow["lean_ready"], "ref_deg": ref,
             "ref_name": ref_name, "lean_vs_ready_deg": dl, "feet_deg": feet, "feet_raw_deg": feet_raw,
             "pelvis_offset_deg": pel,
             "ok": False, "reason": None, "wall": time.strftime("%H:%M:%S")}
        if lean is None:
            r["reason"] = "IMU not running"
        elif ref is None:
            r["reason"] = "no ready-pose lean reference (run Standing -> ready this session)"
        elif dl > PRE_LEAN_FWD_DEG:
            r["reason"] = f"pelvis leans {dl:+.1f} deg vs {ref_name} (> +{PRE_LEAN_FWD_DEG:g})"
        else:
            bad = [f"{sd} {v:+.1f}" for sd, v in feet.items() if v is not None and v < -PRE_HEEL_DEG]
            if any(v is None for v in feet.values()):
                r["reason"] = "a leg's servo reading is missing"
            elif bad:
                r["reason"] = f"heel already up ({', '.join(bad)} deg world pitch, < -{PRE_HEEL_DEG:g})"
        r["ok"] = r["reason"] is None
        if r["ok"] and up and lean is not None and mir is None:
            self.slow["up_lean"][up] = lean     # first passing up stage of this side: reference for the other side
        self.slow["precheck"] = {k: (round(v, 2) if isinstance(v, float) else
                                     ({a: (None if b is None else round(b, 2)) for a, b in v.items()} if k in ("feet_deg", "feet_raw_deg") else v))
                                 for k, v in r.items()}
        fs = " / ".join(f"{sd} {'—' if v is None else format(v, '+.1f')}" for sd, v in feet.items())
        self.log(f"slow gait pre-check {name}: {'ok' if r['ok'] else 'REFUSED — ' + r['reason']} (lean "
                 f"{'—' if dl is None else format(dl, '+.1f')} deg vs {ref_name}, feet {fs} deg"
                 + (f" after discounting the {pel:+.1f} deg pelvis offset" if pel else "") + ")"
                 + ("" if r["ok"] else "; settle the robot back onto its rear wheels by hand, or turn the pre-check off"))
        return r["reason"]

    def _slow_assist_set(self, c: dict) -> None:
        A = self.slow["assist"]
        try:
            for k in ("comp", "guard", "pelvis", "land", "precheck", "glide_pelvis", "hip_comp", "down_pelvis", "toe_press", "slow_mid", "slide_slow", "flat_keep", "heel_down", "up_flat", "up_back", "slide_fwd", "lup_back", "ltoe_bias", "rup_back"):
                if k in c:
                    A[k] = bool(c[k])
            for k, (lo, hi) in SLOW_ASSIST_LIMITS.items():
                if c.get(k) is not None:
                    A[k] = max(lo, min(hi, float(c[k])))
        except (TypeError, ValueError):
            self.log("slow gait assists: bad value")
            return
        self.log(f"slow gait assists: hip comp at slide end {'on' if A.get('hip_comp') else 'off'}, glide pelvis hold {'on' if A.get('glide_pelvis') else 'off'}, pre-check before up {'on' if A.get('precheck') else 'off'}, toe landing {'on' if A.get('land') else 'off'}, pelvis-hold IMU loop {'on' if A['pelvis'] else 'off'}, ankle stop-short comp {'on' if A['comp'] else 'off'}, toe hover {A['hover_mm']:g} mm "
                 f"in the up stages, IMU guard {'on, ' + format(A['guard_deg'], 'g') + ' deg' if A['guard'] else 'off'}"
                 + (" (from the next move)" if self.coord and self.coord.get("kind") == "slow" else ""))

    def _assist_off_by_joint(self) -> dict:
        return {f"{sd}_ankle_pitch": v for sd, v in self.slow["adj"]["last_off"].items()}

    def _slow_cont_build(self, c: dict, P: dict, prm: dict) -> dict | None:
        SL = self.slow
        pos0 = SL["pos"]
        lead = 0
        if c.get("from_stand"):
            if P.get("gait") != "glide":
                self.log("continuous gait from standing: glide plan only")
                return None
            if pos0 is not None:
                self.log("continuous glide from standing: the robot is not at the standing pose "
                         "(finish with Ready -> standing first, or run it from this ready pose)")
                return None
            lead, pos0 = 1, 0                      # lead-in = the stand -> ready path (R glides back)
        elif pos0 not in (0, 3):
            self.log("continuous gait: start from a ready pose (Standing -> ready, or after stage 3 / 6)")
            return None
        K = dict(SL["cont"])
        try:
            K["cycles"] = max(0.5, min(SLOW_CONT_MAX_CYCLES, round(float(c.get("cycles", K["cycles"])) * 2) / 2))
            j = float(c.get("junction", K["junction"]))
        except (TypeError, ValueError):
            self.log("continuous gait: bad cycles / junction value")
            return None
        K["junction"] = min(SLOW_CONT_JUNCTIONS, key=lambda v: abs(v - j))
        if c.get("stage_s") is not None:
            lo, hi = SLOW_LIMITS["stage_s"]
            prm["stage_s"] = max(lo, min(hi, float(c["stage_s"])))
        SL["cont"] = K
        n = int(round(K["cycles"] * 6))            # a multiple of 3: ends at a ready pose
        Ts = prm["stage_s"]
        seq = ([("0 R glide", P["ready_L"]["samples"])] if lead else []) + [
            (P["stages"][(pos0 + m) % 6]["name"], P["stages"][(pos0 + m) % 6]["samples"]) for m in range(n)]
        S, u, end_idx, names = [], [], [], []
        for m, (nm, full) in enumerate(seq):
            smp = full if m == 0 else full[1:]   # each stage starts with the previous one's end
            arc = [0.0]
            for a, b in zip(full, full[1:]):
                arc.append(arc[-1] + max(abs(b["q"][sd][i] - a["q"][sd][i]) for sd in "LR" for i in range(3)))
            tot = arc[-1] or 1.0
            fr = [v / tot for v in arc]
            fr = fr if m == 0 else fr[1:]
            S += smp
            u += [m + v for v in fr]
            end_idx.append(len(S) - 1)
            names.append(nm)
        if lead:
            self.slow["adj"] = self._assist_fresh()
        C = self._path_build(f"continuous {'glide' if P.get('gait') == 'glide' else 'slow gait'}: {K['cycles']:g} cycles"
                             + (" from standing" if lead else ""), S, len(seq) * Ts,
                             READY_START_TOL_DEG if lead else READY_BLEND_DEG,
                             "the standing pose (run the stand test first)" if lead else f"the start of stage {names[0]}",
                             off=None if lead else self._assist_off_by_joint())
        if not C:
            return None
        alpha = K["junction"]
        peak_f = max((1 - alpha) * 1.875 + alpha, 1.0)
        stage_deg = []   # joint-path length of each stage (deg, largest joint)
        for nm, st in seq:
            stage_deg.append(sum(max(abs(b["q"][sd][i] - a["q"][sd][i]) for sd in "LR" for i in range(3))
                                 for a, b in zip(st, st[1:])))
        peak = peak_f * max(stage_deg) / Ts
        if peak > READY_MAX_PEAK_DPS:
            self.log(f"continuous gait refused: {Ts:g} s per stage needs {peak:.0f} deg/s peak (> {READY_MAX_PEAK_DPS:.0f})")
            return None
        if lead:
            SL["done"] = []
        C.update(u=u, speed_dps=peak, kind="slow", step=f"continuous {n} stages" + (" from standing" if lead else ""),
                 plan=P, cont={"pos0": pos0, "n": len(seq), "n_end": len(seq), "Ts": Ts, "alpha": alpha,
                               "end_idx": end_idx, "names": names, "k": 0, "stop_requested": False, "lead": lead})
        return C

    def _slow_cont_join(self, C: dict, k: int) -> None:
        """Called once when the continuous run enters stage k (k > previous)."""
        K, SL = C["cont"], self.slow
        ld = K.get("lead", 0)
        for m in range(K["k"], k):
            if m >= ld:
                SL["done"].append(K["names"][m])
        K["k"] = k
        SL["pos"] = (K["pos0"] + k - ld) % 6 if k >= ld else None   # stage now running (display; None on abort)
        SL["state"] = f"moving: continuous, stage {K['names'][k]} ({k + 1}/{K['n_end']})"
        d = self.imu.get("data") if self.imu["ok"] else None
        if d:
            C["g0"] = list(d["acc_g"])    # tilt reference per stage, as in the stage-by-stage mode

    def _slow_cont_stop(self) -> None:
        C = self.coord
        K = C["cont"]
        k = K["k"]
        ld = K.get("lead", 0)
        m = next(m for m in range(max(k + 1, ld), K["n"] + 1) if (K["pos0"] + m - ld) % 3 == 0)
        if m < K["n_end"]:
            K["n_end"], K["stop_requested"] = m, True
            self.log(f"continuous gait: stopping at the ready pose after stage {K['names'][m - 1]} "
                     f"({m}/{K['n']} stages)")
        else:
            self.log("continuous gait: already ending at the next ready pose")

    def _slow_finish(self, C: dict) -> None:
        SL = self.slow
        if C.get("cont"):
            K = C["cont"]
            ld = K.get("lead", 0)
            if K["n_end"] - 1 >= ld:
                SL["done"].append(K["names"][K["n_end"] - 1])
            C["next_pos"] = (K["pos0"] + K["n_end"] - ld) % 6
            SL["pos"] = C["next_pos"]
            SL["state"] = f"holding before stage {C['plan']['stages'][SL['pos']]['name']}"
            self._save_slow(C, "done")
            self._hold_start(C)
            self.log(f"{C['label']}: {K['n_end']} stages done, holding at the ready pose")
            return
        SL["pos"] = C["next_pos"]
        if C["step"].startswith("undo"):
            if SL["done"]:
                SL["done"].pop()
        elif C["step"] not in ("enter", "exit"):
            SL["done"].append(C["step"])
        if C["step"] in ("enter", "exit"):
            SL["lup_back_applied"] = 0.0
            SL["ltoe_bias_applied"] = 0.0
            SL["rup_back_applied"] = 0.0
        if C["step"] == "exit":
            SL["done"] = []
            SL["lean_ready"] = None
            SL["up_lean"] = {}
            SL["up_start"] = None
            SL["up_last"] = {}
        if C["step"] == "enter":                 # lean reference for the pre-check
            SL["lean_ready"] = self._lean_now()
            SL["up_lean"] = {}
            SL["up_start"] = None
            SL["up_last"] = {}
            self.log("slow gait: ready-pose lean " + ("— (IMU not running)" if SL["lean_ready"] is None
                                                      else f"{SL['lean_ready']:+.2f} deg") + " (pre-check reference)")
        SL["state"] = ("standing" if SL["pos"] is None else
                       f"holding before stage {C['plan']['stages'][SL['pos']]['name']}")
        self._save_slow(C, "done")
        self._hold_start(C)
        self.log(f"{C['label']}: done, holding")
        if SL["auto"] > 0 and SL["pos"] is not None:
            SL["next_t"] = time.perf_counter() + SL["params"]["pause_s"]

    def _slow_step(self, t0: float) -> None:
        SL = self.slow
        if SL["next_t"] is not None and t0 >= SL["next_t"] and not self.coord:
            SL["next_t"] = None
            n = SL["auto"]
            self._slow_action({"action": "slow_next", "count": n})

    def _save_slow(self, C: dict, outcome: str) -> None:
        rows = C["rows"]
        per = {}
        for n in JOINT_ORDER:
            e = [abs(r[f"{n}_meas_deg"] - r[f"{n}_target_deg"]) for r in rows if r.get(f"{n}_meas_deg") is not None]
            per[n] = {"max_abs_err_deg": round(max(e), 3) if e else None,
                      "max_temp_C": max((r[f"{n}_temp_C"] or 0 for r in rows), default=None)}
        tilts = [r["imu_tilt_change_deg"] for r in rows if r.get("imu_tilt_change_deg") is not None]
        P = C["plan"]
        out = BENCH / "slow_gait" / f"{stamp()}_{C['step'].replace(' ', '_')}"
        out.mkdir(parents=True, exist_ok=True)
        if rows:
            with open(out / "move.csv", "w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
                w.writeheader()
                w.writerows(rows)
        res = {"step": C["step"], "outcome": outcome, "ran_s": rows[-1]["t_s"] if rows else 0, "duration_s": C["T"],
               "peak_joint_dps": round(C["speed_dps"], 2), "planned_min_margin_mm": min(o["margin_mm"] for o in C["samples"]),
               "joints": per, "max_imu_tilt_change_deg": round(max(tilts), 2) if tilts else None}
        if "guard" in C:
            G = C["guard"]
            def mx(col):
                v = [abs(r[col]) for r in rows if r.get(col) is not None]
                return round(max(v), 3) if v else None
            res["assist"] = {"settings": G["assist"], "toe_lever_mm": TOE_LEVER_MM,
                             "max_abs_comp_deg": {sd: mx(f"{sd}_ankle_pitch_comp_deg") for sd in "LR"},
                             "max_hover_deg": {sd: mx(f"{sd}_ankle_pitch_hover_deg") for sd in "LR"},
                             "max_abs_pelvis_hold_deg": mx("L_ankle_pitch_pelvis_hold_deg"),
                             "max_abs_toe_press_deg": {sd: mx(f"{sd}_ankle_pitch_toe_press_deg") for sd in "LR"},
                             "max_abs_lean_change_deg": round(G["max_abs_lean_change"], 2),
                             "guard_events": G["events"], "paused_s": round(G["paused_s"], 2),
                             "precheck": C.get("precheck"), "lean_ready_deg": self.slow["lean_ready"],
                             "landings": G.get("landings", []),
                             "hip_comp_released": G.get("hip_release", []),
                             "slow_mid_extra_s": round(G.get("slowmo_s", 0.0), 2),
                             "slide_slow_extra_s": round(G.get("slideslow_s", 0.0), 2),
                             "slide_pelvis_fade_from_deg": G.get("slide_fade_from"),
                             "max_flat_keep_deg": {k: round(v, 2) for k, v in G.get("flat_keep_max", {}).items()},
                             "max_heel_down_deg": {k: round(v, 2) for k, v in G.get("heel_down_max", {}).items()},
                             "max_up_flat_deg": {k: round(v, 2) for k, v in G.get("up_flat_max", {}).items()},
                             "up_flat_held_s": round(G.get("up_flat_held_s", 0.0), 2),
                             "max_up_back_deg": G.get("up_back_max", {}),
                             "max_slide_fwd_deg": round(G.get("slide_fwd_max", 0.0), 3),
                             "max_lup_back_deg": round(G.get("lup_back_max", 0.0), 3),
                             "max_ltoe_bias_deg": round(G.get("ltoe_bias_max", 0.0), 3),
                             "max_rup_back_deg": round(G.get("rup_back_max", 0.0), 3),
                             "toe_press_gated_s": round(G.get("press_gated_s", 0.0), 2),
                             "stall_events": G.get("stall_events", []),
                             "measure": {"settings": G.get("measure"), "stops": G.get("measure_events", []),
                                         "frozen_s": round(G.get("measure_s", 0.0), 2)},
                             "down_pelvis_ref": G.get("down_ref"),
                             "link_pauses": G.get("link_pauses", []),
                             "wall_s": rows[-1].get("wall_s") if rows else 0}
            res["max_abs_err_deg_note"] = "error = reading - planned target (the goal sent includes the assist offset)"
        if C.get("cont"):
            K = C["cont"]
            res["continuous"] = {"stages_planned": K["n"], "stages_run_to": K["n_end"], "stage_s": K["Ts"],
                                 "junction_speed": K["alpha"], "start_pos": K["pos0"],
                                 "from_standing": bool(K.get("lead")),
                                 "stage_reached": K["names"][K["k"]], "stopped_early": K["stop_requested"]}
        (out / "summary.json").write_text(json.dumps({
            "date": C["date"], "step": C["step"],
            "conditions": {"supply": "bench PSU via buck module", "servo_pid": "factory (mode 4, P/D 32/40)",
                           "model": "cad/v7 r1 URDF static model (static_model.py, slow_gait.py)",
                           "error": "measured - target of the same loop (target leads by one loop)"},
            "plan": {k: P.get(k) for k in ("gait", "play_model", "D", "theta", "H", "toe_on_axle", "min_margin_mm", "ranges", "max_tau_nm",
                                           "play_deg", "n")},
            "result": res}, indent=2))
        res["path"] = rel(out)
        self.slow["last"] = res
        self.log(f"slow gait log -> {res['path']}")

    def _pose_step(self) -> None:
        if not self.pose_move or self.coord:
            return
        if any(self.cmd[i] is None or self.target[i] is None for i in self.ids):
            self.log(f"{self.pose_move}: stopped (torque off / STOP)")
            self.pose_move = None
        elif all(abs(self.cmd[i] - self.target[i]) < 0.5 for i in self.ids):
            self.log(f"{self.pose_move}: reached, holding")
            self.pose_move = None

    # --- stand test ---
    def _stand_start(self, factor: float = 1.0) -> None:
        if factor not in STAND_SPEED_FACTORS:
            self.log(f"stand test refused: speed must be one of {STAND_SPEED_FACTORS}")
            return
        if self.test and self.test["phase"] in ("moving", "holding"):
            return
        if self.gait_active():
            self.log("stand test refused: gait running")
            return
        if self.v21.active():
            self.log("stand test refused: v21 controller running")
            return
        notcal = [j["name"] for j in self.joints if not self.calibrated(j)]
        missing = [i for i in self.ids if not self.state.get(i, {}).get("ok")]
        if notcal or missing:
            self.log(f"stand test refused: {'not calibrated ' + str(notcal) if notcal else ''}"
                     f"{' no reply ' + str(missing) if missing else ''}")
            return
        for i in self.ids:
            if self.cmd[i] is None:
                self._torque(i, True)
        if any(self.cmd[i] is None for i in self.ids):
            self.log("stand test refused: could not enable torque on all servos")
            return
        goals = {j["name"]: self.stand_deg[j["name"]] for j in self.joints}
        self.pose_move = None
        ramp = STAND_SPEED_DPS * factor
        self.test = {"phase": "moving", "t0": time.perf_counter(), "reached": None, "t_hold": None,
                     "goal_deg": goals, "rows": [], "result": None, "speed_factor": factor, "ramp_dps": ramp,
                     "msg": f"moving to standing pose at {ramp:g} deg/s ({factor:g}x)"}
        self._coord_start("stand test", goals, ramp)

    def _abort_test(self, why: str) -> None:
        if self.test and self.test["phase"] in ("moving", "holding"):
            self._coord_stop()
            self.test["phase"], self.test["msg"] = "aborted", why
            self._save_test()
            self.log(f"stand test aborted: {why}")

    def _test_step(self, t0: float) -> None:
        T = self.test
        if not T or T["phase"] not in ("moving", "holding"):
            return
        if any(self.target[i] is None for i in self.ids):
            return self._abort_test("a servo stopped being driven (torque off / temperature)")
        if any(not self.state.get(i, {}).get("ok") for i in self.ids):
            return self._abort_test("a servo stopped replying")
        if T["phase"] == "moving":
            done = self.coord is None and all(abs(self.cmd[i] - self.target[i]) < 0.5 for i in self.ids)
            if done and T["reached"] is None:
                T["reached"] = t0
            if T["reached"] is not None and t0 - T["reached"] >= 1.0:
                T["phase"], T["t_hold"], T["msg"] = "holding", t0, f"holding {STAND_HOLD_S:.0f} s"
                self.log("stand test: reached, holding")
            elif t0 - T["t0"] > 60 / T["speed_factor"] + (self.coord["T"] if self.coord else 0):
                self._abort_test(f"did not reach the pose within {60 / T['speed_factor']:.0f} s")
            return
        row = {"t_s": round(t0 - T["t_hold"], 4)}
        for j in self.joints:
            st = self.state[j["id"]]
            row[f"{j['name']}_deg"] = round(self.to_deg(j, st["pos"]), 3)
            row[f"{j['name']}_err_deg"] = round(self.to_deg(j, st["pos"]) - self.to_deg(j, self.target[j["id"]]), 3)
            row[f"{j['name']}_temp_C"] = st["temp"]
            row[f"{j['name']}_load_unverified"] = st["load_unverified"]
            row[f"{j['name']}_current_unverified"] = st["current_unverified"]
            row[f"{j['name']}_voltage_V"] = st["voltage"]
        T["rows"].append(row)
        T["msg"] = f"holding {t0 - T['t_hold']:.0f} / {STAND_HOLD_S:.0f} s"
        if t0 - T["t_hold"] >= STAND_HOLD_S:
            T["phase"] = "done"
            self._save_test()

    def _save_test(self) -> None:
        T = self.test
        rows = T["rows"]
        per = {}
        for j in self.joints:
            n = j["name"]
            errs = [abs(r[f"{n}_err_deg"]) for r in rows]
            temps = [r[f"{n}_temp_C"] for r in rows]
            if errs:
                s = sorted(errs)
                per[n] = {"goal_deg": round(T["goal_deg"][n], 2),
                          "mean_err_deg": round(statistics.fmean(r[f"{n}_err_deg"] for r in rows), 3),
                          "p99_abs_err_deg": round(s[min(len(s) - 1, int(0.99 * (len(s) - 1)))], 3),
                          "max_abs_err_deg": round(s[-1], 3), "max_temp_C": max(temps)}
        passed = (T["phase"] == "done" and per and
                  all(p["max_abs_err_deg"] < STAND_PASS_ERR_DEG and p["max_temp_C"] < STAND_PASS_TEMP_C
                      for p in per.values()))
        T["result"] = {"passed": bool(passed), "joints": per, "n_rows": len(rows),
                       "hold_s": rows[-1]["t_s"] if rows else 0}
        out = BENCH / "stand_hold" / stamp()
        out.mkdir(parents=True, exist_ok=True)
        if rows:
            with open(out / "hold.csv", "w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
                w.writeheader()
                w.writerows(rows)
        (out / "summary.json").write_text(json.dumps({
            "date": dt.datetime.now().isoformat(timespec="seconds"), "phase": T["phase"], "msg": T["msg"],
            "conditions": {"robot": "hung, feet off the floor", "supply": "bench PSU via buck module",
                           "ramp_dps": T["ramp_dps"], "speed_factor": T["speed_factor"], "hold_s": STAND_HOLD_S, "loop_hz": round(self.loop_hz, 1),
                           "servo_pid": "factory (mode 4, P/D 32/40)"},
            "pass_criteria": {"max_abs_err_deg_lt": STAND_PASS_ERR_DEG, "max_temp_C_lt": STAND_PASS_TEMP_C},
            "result": T["result"]}, indent=2))
        T["path"] = rel(out)
        if T["phase"] == "done":
            self.log(f"stand test {'PASSED' if passed else 'FAILED'} -> {T['path']}")

    # --- rule-based gait, robot hung ---
    def gait_active(self) -> bool:
        return bool(self.gait) and self.gait["phase"] in ("to_stand", "settle", "running")

    def _gait_start(self, speed: float, duration_s: float, source: str = "rule") -> None:
        if self.gait_active():
            return
        if source not in GAIT_SOURCES:
            self.log(f"gait refused: source must be one of {GAIT_SOURCES}")
            return
        why = self._bench_busy()
        if why and not why.startswith("a pose move"):
            self.log(f"gait refused: {why}")
            return
        play = None
        if source == "rule" and duration_s <= 0:
            duration_s = 60.0
        if source == "playback":
            try:
                if not getattr(self, "play", None):
                    self.play = load_playback()
                play = self.play
            except (OSError, KeyError, ValueError) as e:
                self.log(f"playback refused: cannot read {PLAY_CSV.name}: {e}")
                return
            full = play["n"] / 100.0 / speed
            if duration_s <= 0 or duration_s > full:
                duration_s = full
        if speed not in GAIT_SPEEDS:
            self.log(f"gait refused: speed must be one of {GAIT_SPEEDS}")
            return
        if self.test and self.test["phase"] in ("moving", "holding"):
            self.log("gait refused: stand test running")
            return
        notcal = [j["name"] for j in self.joints if not self.calibrated(j)]
        missing = [i for i in self.ids if not self.state.get(i, {}).get("ok")]
        if notcal or missing or sorted(j["name"] for j in self.joints) != sorted(JOINT_ORDER):
            self.log(f"gait refused: {'not calibrated ' + str(notcal) if notcal else ''}"
                     f"{' no reply ' + str(missing) if missing else ''}")
            return
        self.pose_move = None
        for i in self.ids:
            if self.cmd[i] is None:
                self._torque(i, True)
        if any(self.cmd[i] is None for i in self.ids):
            self.log("gait refused: could not enable torque on all servos")
            return
        start = dict(self.stand_deg) if not play else dict(zip(JOINT_ORDER, play["targets"][0]))
        self._coord_start("gait: to standing pose" if not play else "playback: to row 0 (standing pose)", start,
                          STAND_SPEED_DPS)
        self.gait_ctl.reset()
        self.gait = {"phase": "to_stand", "speed": speed, "source": source, "start_deg": start,
                     "duration_s": max(5.0, min(600.0 if not play else play["n"] / 100.0 / speed, duration_s)),
                     "t0": time.perf_counter(), "t_run": None, "t_reached": None, "tick": 0, "gait_t": 0.0,
                     "info": None, "rows": [], "clamps": {j["name"]: 0 for j in self.joints},
                     "miss": {i: 0 for i in self.ids}, "prev": None, "result": None, "path": None,
                     "msg": "ramping to the standing pose"}

    def _gait_stop(self) -> None:
        G = self.gait
        if not self.gait_active():
            return
        G["phase"], G["msg"] = "stopped", "stopped by user"
        self._save_gait()
        if all(self.cmd[i] is not None for i in self.ids):
            self._coord_start("back to standing pose", dict(self.stand_deg), STAND_SPEED_DPS)
            self.pose_move = "back to standing pose"
        self.log("gait stopped: ramping back to the standing pose")

    def _abort_gait(self, why: str) -> None:
        G = self.gait
        if not self.gait_active():
            return
        G["phase"], G["msg"] = "aborted", why
        self._coord_stop()
        for i in self.ids:            # hold the last goal (no ramping back), torque stays as it is
            if self.cmd[i] is not None:
                self.target[i] = self.cmd[i]
        self._save_gait()
        held = [i for i in self.ids if self.cmd[i] is not None]
        self.log(f"gait aborted: {why}" + (f" (IDs {held} hold their last goal)" if held else " (torque off)"))

    def _gait_step(self, t0: float) -> None:
        """Before the ramp: compute this loop's gait targets from the joints just read."""
        G = self.gait
        if not self.gait_active():
            return
        if any(self.cmd[i] is None or self.target[i] is None for i in self.ids):
            return self._abort_gait("a servo stopped being driven (torque off / temperature)")
        for i in self.ids:
            G["miss"][i] = 0 if self.state.get(i, {}).get("ok") and self.state[i].get("t") == t0 else G["miss"][i] + 1
            if G["miss"][i] >= GAIT_MISS_LIMIT:
                return self._abort_gait(f"ID {i} missed {GAIT_MISS_LIMIT} reads in a row")
        if G["phase"] == "to_stand":
            if self.coord is None and all(abs(self.cmd[i] - self.target[i]) < 0.5 for i in self.ids):
                G["phase"], G["t_reached"], G["msg"] = "settle", t0, "standing pose reached, settling 1 s"
            elif t0 - G["t0"] > 60 + (self.coord["T"] if self.coord else 0):
                self._abort_gait("did not reach the standing pose within 60 s")
            return
        if G["phase"] == "settle":
            if t0 - G["t_reached"] >= 1.0:
                G["phase"], G["t_run"] = "running", t0
                self.log(f"gait {G['speed']}x: running")
            return
        by_name = {j["name"]: j for j in self.joints}
        q = [math.radians(self.to_deg(by_name[n], self.state[by_name[n]["id"]]["pos"])) for n in JOINT_ORDER]
        wall = t0 - G["t_run"]
        if wall >= G["duration_s"]:
            G["phase"], G["msg"] = "done", f"finished {G['duration_s']:.0f} s"
            self._save_gait()
            # a playback ends mid-gait: the ramp back keeps the soles' pitch change smooth (robot hung)
            self._coord_start("back to standing pose", dict(self.stand_deg), STAND_SPEED_DPS)
            self.pose_move = "back to standing pose"
            self.log("gait finished: ramping back to the standing pose")
            return
        tick = int(wall * 100.0 * G["speed"])     # gait clock: 100 ticks per gait second
        P = self.play if G.get("source") == "playback" else None
        if P:
            tick = min(tick, P["n"] - 1)           # open loop: row `tick` of targets_100hz.csv (0.25x: each row 4 loops)
            tgt = list(P["targets"][tick])
        else:
            tgt = [math.degrees(v) for v in self.gait_ctl.targets(tick, q)]
        row = {"t_s": round(wall, 4), "tick": tick, "gait_t_s": round(tick * 0.01, 2)}
        if P and P["sim_q"]:
            for n, v in zip(JOINT_ORDER, P["sim_q"][tick]):
                row[f"{n}_sim_q_deg"] = round(v, 3)
        info = self.gait_ctl.info(tick)
        row["phase"], row["support"] = round(info["phase"], 4), info["support"]
        new = {}
        for n, deg, qr in zip(JOINT_ORDER, tgt, q):
            j = by_name[n]
            lo, hi = j["soft_limit_deg"]
            d = min(hi, max(lo, deg))
            if d != deg:
                G["clamps"][n] += 1
            c = self.to_counts(j, d)
            if abs(c - self.cmd[j["id"]]) * DEG_PER_COUNT > GAIT_MAX_JUMP_DEG:
                return self._abort_gait(f"{n} target jumped {abs(c - self.cmd[j['id']]) * DEG_PER_COUNT:.1f} deg")
            new[j["id"]] = c
            st = self.state[j["id"]]
            row[f"{n}_target_deg"] = round(d, 3)
            row[f"{n}_meas_deg"] = round(math.degrees(qr), 3)
            prev = G["prev"][n] if G["prev"] else None
            row[f"{n}_err_prev_deg"] = None if prev is None else round(math.degrees(qr) - prev, 3)
            row[f"{n}_temp_C"] = st["temp"]
            row[f"{n}_current_unverified"] = st["current_unverified"]
            row[f"{n}_load_unverified"] = st["load_unverified"]
            row[f"{n}_voltage_V"] = st["voltage"]
        imu = self.imu.get("data") if self.imu["ok"] else None
        for k, ax in enumerate("xyz"):
            row[f"imu_acc_{ax}_g"] = round(imu["acc_g"][k], 4) if imu else None
            row[f"imu_gyr_{ax}_dps"] = round(imu["gyr_corr_dps"][k], 3) if imu else None
        for sid, c in new.items():     # no ramp: the gait sets the goal directly
            self.cmd[sid] = self.target[sid] = c
        G["prev"] = {n: row[f"{n}_target_deg"] for n in JOINT_ORDER}
        G["rows"].append(row)
        G["tick"], G["gait_t"], G["info"] = tick, tick * 0.01, info
        G["msg"] = (f"running {wall:.0f} / {G['duration_s']:.0f} s, gait time {tick * 0.01:.1f} s"
                    + (" (start-up)" if tick * 0.01 < GAIT_STEADY_S else ""))

    def _save_gait(self) -> None:
        G = self.gait
        rows = G["rows"]
        per, steady = {}, [r for r in rows if r["gait_t_s"] >= GAIT_STEADY_S]

        def p99(v):
            v = sorted(v)
            return round(v[min(len(v) - 1, int(0.99 * (len(v) - 1)))], 3) if v else None

        for n in JOINT_ORDER:
            e_all = [abs(r[f"{n}_err_prev_deg"]) for r in rows if r[f"{n}_err_prev_deg"] is not None]
            e_st = [abs(r[f"{n}_err_prev_deg"]) for r in steady if r[f"{n}_err_prev_deg"] is not None]
            per[n] = {"p99_abs_err_deg_all": p99(e_all), "p99_abs_err_deg_steady": p99(e_st),
                      "max_abs_err_deg": round(max(e_all), 3) if e_all else None,
                      "max_temp_C": max((r[f"{n}_temp_C"] for r in rows), default=None),
                      "clamped_loops": G["clamps"][n]}
        dts = [b["t_s"] - a["t_s"] for a, b in zip(rows, rows[1:])]
        loop = {"mean_hz": round(len(dts) / sum(dts), 1) if dts and sum(dts) else None,
                "p99_period_ms": p99([d * 1000 for d in dts])}
        if G.get("source") == "playback" and self.play and self.play["sim_q"]:
            # the simulated run's own tracking on the same ticks: sim q one tick later - target (deg)
            T, Q = self.play["targets"], self.play["sim_q"]
            ticks = sorted({r["tick"] for r in steady if r["tick"] + 1 < len(Q)})
            for k, n in enumerate(JOINT_ORDER):
                per[n]["sim_p99_abs_err_deg_same_ticks"] = p99([abs(Q[t + 1][k] - T[t][k]) for t in ticks])
        crit = [p["p99_abs_err_deg_steady"] for p in per.values()]
        passed = (G["speed"] == 1.0 and G["phase"] == "done" and all(c is not None and c < GAIT_PASS_P99_DEG for c in crit)
                  and all((p["max_temp_C"] or 0) < TEMP_CUTOFF_C for p in per.values()))
        G["result"] = {"joints": per, "loop": loop, "n_rows": len(rows), "n_steady": len(steady),
                       "ran_s": rows[-1]["t_s"] if rows else 0, "gait_t_s": rows[-1]["gait_t_s"] if rows else 0,
                       "pass_at_1x": passed if G["speed"] == 1.0 else None}
        src = G.get("source", "rule")
        out = BENCH / ("playback_hung" if src == "playback" else "gait_hung") / f"{stamp()}_{G['speed']}x"
        out.mkdir(parents=True, exist_ok=True)
        if rows:
            with open(out / "gait.csv", "w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
                w.writeheader()
                w.writerows(rows)
        (out / "summary.json").write_text(json.dumps({
            "date": dt.datetime.now().isoformat(timespec="seconds"), "phase": G["phase"], "msg": G["msg"],
            "conditions": {"robot": "hung, feet in the air",
                           "controller": "train/v17 rule-based only (no policy)" if src == "rule" else
                           "open-loop playback of handoff/data/targets_100hz.csv (Q1 run, rule-based + policy, "
                           "computed in the simulation), clamped to the soft limits",
                           "speed": G["speed"], "duration_s": G["duration_s"],
                           "supply": "bench PSU via buck module", "servo_pid": "factory (mode 4, P/D 32/40)",
                           "error": "measured joint - target written the loop before",
                           "steady": f"gait time >= {GAIT_STEADY_S} s"},
            "sim_reference": GAIT_SIM_P99_ERR,
            "pass_criteria_1x": {"p99_abs_err_deg_steady_lt": GAIT_PASS_P99_DEG, "max_temp_C_lt": TEMP_CUTOFF_C},
            "result": G["result"]}, indent=2))
        G["path"] = rel(out)
        self.log(f"gait log -> {G['path']}")

    # --- bus thread ---
    def run(self) -> None:
        for i in self.ids:
            try:
                self.static[i] = self.bus.read_static(i)
            except Exception as e:  # noqa: BLE001
                self.static[i] = {"error": str(e)}
        self._imu_init()
        t_last = time.perf_counter()
        hz_t, hz_n = t_last, 0
        imu_n0 = 0
        while self.running:
            t0 = time.perf_counter()
            dt_s, t_last = t0 - t_last, t0
            try:
                while self.queue:
                    try:
                        self._apply(self.queue.popleft())
                    except (KeyError, ValueError, TypeError, RuntimeError, OSError) as e:
                        self.log(f"command failed: {e}")
                data = self.bus.read_all()
                self.connected = bool(data)
                if not data:
                    self._link_down(t0)
                elif self.link_down_t0 is not None:
                    self._link_resume(t0)
                with self.lock:
                    for sid in self.ids:
                        if sid in data:
                            self.state[sid] = data[sid] | {"t": t0, "ok": True}
                        elif sid in self.state:
                            self.state[sid]["ok"] = False
                # torque switched off outside this program (or never on): stop driving it
                for sid in self.ids:
                    st = self.state.get(sid)
                    if st and st.get("ok") and not st["torque"] and self.cmd[sid] is not None:
                        self.cmd[sid] = self.target[sid] = None
                        self.log(f"ID {sid}: torque is off, stopped driving")
                    if st and st.get("ok") and st["temp"] >= TEMP_CUTOFF_C and st["torque"]:
                        self.bus.write_u8(sid, 40, 0)
                        self.cmd[sid] = self.target[sid] = None
                        self.log(f"ID {sid}: {st['temp']} C >= {TEMP_CUTOFF_C} C, torque OFF")
                self._imu_step(t0)
                self._sag_step(t0)
                self._coord_step(t0)
                self.v21.step(t0)
                self._slow_step(t0)
                self._hold_tick(t0)
                self._msnap_tick(t0)
                self._zero_step()
                self._test_step(t0)
                self._gait_step(t0)
                self._pose_step()
                self._step_step(t0)
                self._fric_step(t0)
                self._kp_step(t0)
                # ramp and write
                speed = self.max_speed_dps
                if self.pose_move or (self.gait and self.gait["phase"] == "to_stand"):
                    speed = min(speed, STAND_SPEED_DPS)
                if self.test and self.test["phase"] == "moving":
                    speed = min(speed, self.test["ramp_dps"])
                step = speed / DEG_PER_COUNT * min(dt_s, 0.05)
                goals = {}
                for sid in self.ids:
                    c, t = self.cmd[sid], self.target[sid]
                    if c is None or t is None:
                        continue
                    c = t if abs(t - c) <= step else c + math.copysign(step, t - c)
                    self.cmd[sid] = c
                    goals[sid] = int(round(c))
                if getattr(self.bus, "combined", False):
                    self.bus.tick(goals)         # Wi-Fi: goals out, next loop's readings back, one round trip
                else:
                    self.bus.write_goals(goals)
            except Exception as e:  # noqa: BLE001
                self.bus_errors += 1
                self.connected = False
                self._link_down(t0)
                if self.bus_errors % 50 == 1:
                    self.log(f"bus error: {e}")
            hz_n += 1
            if t0 - hz_t >= 1.0:
                self.imu["rate_hz"] = (self.imu_n - imu_n0) / (t0 - hz_t)
                imu_n0 = self.imu_n
                self.loop_hz, hz_t, hz_n = hz_n / (t0 - hz_t), t0, 0
            period = GAIT_PERIOD_S if self.gait_active() else self.period
            sleep = period - (time.perf_counter() - t0)
            if sleep > 0:
                time.sleep(sleep)

    # --- link pause (Wi-Fi outage) ---
    def _link_down(self, t0: float) -> None:
        if self.link_down_t0 is None:
            self.link_down_t0 = t0
            C = self.coord
            if C:
                self.log(f"link lost: {C.get('label', 'move')} paused, servos hold their last goal")

    def _link_resume(self, t0: float) -> None:
        gap = t0 - self.link_down_t0
        self.link_down_t0 = None
        C = self.coord
        G = C.get("guard") if C else None
        ev = {"t": time.strftime("%H:%M:%S"), "gap_s": round(gap, 3), "move": C.get("label") if C else None}
        if C:
            C["t0"] += gap                    # progress resumes where it stopped
            if G:
                G["t_prev"] = None            # no dt jump in the assists on the next tick
                G["measure_s"] = G.get("measure_s", 0.0) + gap   # measurement stops count stage seconds only
                if G.get("pause_t") is not None:
                    G["pause_t"] += gap       # a guard pause keeps its own budget
                if G.get("mpause"):
                    G["mpause"]["t"] += gap
                ev.update(stage=G.get("stage"), s=round(G.get("s_prev", 0.0), 4))
                G.setdefault("link_pauses", []).append(dict(ev, wall_s=round(t0 - G["t_wall0"], 3)))
            self.log(f"link back after {gap:.2f} s: {C.get('label', 'move')} resumes where it stopped"
                     + (f" ({ev.get('stage')}, s {ev.get('s')})" if G else ""))
        elif gap >= 0.2:
            self.log(f"link back after {gap:.2f} s (no move running)")
        self.link_outages.append(ev)
        del self.link_outages[:-50]

    # --- step 3 bench: step response (one servo, robot hung) ---
    def _bench_busy(self) -> str | None:
        if self.steptest:
            return "step response running"
        if self.fric:
            return "ankle friction test running"
        if self.kp["seq"] or self.kp["cap"]:
            return "Kp capture running"
        if self.coord or self.pose_move:
            return "a pose move is running"
        if self.test and self.test["phase"] in ("moving", "holding"):
            return "stand test running"
        if self.gait_active():
            return "gait running"
        if self.sag["rec"]:
            return "pose check recording"
        if self.v21.active():
            return "v21 controller running"
        return None

    def _step_check(self, sid: int, amp: int, d: int) -> str | None:
        j, st = self.joint(sid), self.state.get(sid)
        if not self.calibrated(j):
            return f"{j['name']} not calibrated"
        if not st or not st.get("ok") or not st["torque"] or self.cmd[sid] is None or self.target[sid] is None:
            return f"{j['name']}: turn torque on first"
        if abs(self.cmd[sid] - self.target[sid]) > 1 or abs(st["pos"] - self.target[sid]) > 25:
            return f"{j['name']}: still moving to its target, wait"
        lo, hi = self.limits(j)
        other = self.target[sid] + j["sign"] * d * amp
        if not lo <= other <= hi:
            return (f"{j['name']}: {self.to_deg(j, self.target[sid]):+.1f} deg {'+' if d > 0 else '-'} "
                    f"{amp * DEG_PER_COUNT:.1f} deg leaves its soft limits; move it or use the other direction")
        return None

    def _step_start(self, c: dict) -> None:
        why = self._bench_busy()
        if why:
            self.log(f"step response refused: {why}")
            return
        ids = list(self.ids) if c.get("id") == "all" else [int(c["id"])]
        amp = int(max(20, min(400, float(c.get("amp", STEP_AMP_COUNTS)))))
        reps = int(max(1, min(60, float(c.get("reps", STEP_REPS)))))
        d = 1 if float(c.get("dir", 1)) >= 0 else -1
        for sid in ids:
            why = self._step_check(sid, amp, d)
            if why:
                self.log(f"step response refused: {why}")
                return
        self.step_runs = []
        self._step_begin(ids[0], amp, reps, d, ids[1:])

    def _step_begin(self, sid: int, amp: int, reps: int, d: int, queue: list) -> None:
        why = self._step_check(sid, amp, d)
        if why:
            self.log(f"step response stopped: {why}")
            return
        j, st = self.joint(sid), self.state[sid]
        base = float(self.target[sid])
        self.steptest = {"sid": sid, "name": j["name"], "base": base, "other": base + j["sign"] * d * amp, "amp": amp,
                         "dir": d, "reps": reps, "n": 2 * reps, "k": 0, "next_t": time.perf_counter() + 0.5,
                         "rows": [], "steps": [], "queue": queue, "misses": 0, "reads": 0,
                         "regs": {k: st.get(k) for k in ("p", "d", "acc", "goal_speed", "torque_limit")},
                         "voltage0": st.get("voltage"), "temp0": st.get("temp"), "base_deg": self.to_deg(j, base),
                         "date": dt.datetime.now().isoformat(timespec="seconds")}
        if st.get("acc") or st.get("goal_speed"):
            self.log(f"{j['name']}: acceleration / goal-speed register not 0 (acc {st.get('acc')}, speed "
                     f"{st.get('goal_speed')}): the servo's own ramp shapes the step (recorded)")
        self.log(f"step response {j['name']} (ID {sid}): {reps} x {'+' if d > 0 else '-'}{amp} counts "
                 f"({amp * DEG_PER_COUNT:.1f} deg) and back from {self.to_deg(j, base):+.1f} deg, "
                 f"{st.get('voltage')} V")

    def _step_step(self, t0: float) -> None:
        T = self.steptest
        if not T or t0 < T["next_t"]:
            return
        sid = T["sid"]
        st = self.state.get(sid)
        if not st or not st.get("ok") or not st["torque"] or self.cmd[sid] is None:
            return self._step_save("aborted: servo not driven / no reply")
        if st["temp"] >= STEP_MAX_TEMP_C:
            return self._step_save(f"aborted: {st['temp']} C >= {STEP_MAX_TEMP_C} C")
        k = T["k"]
        g = int(round(T["other"] if k % 2 == 0 else T["base"]))
        p0 = float(st["pos"])
        tw = time.perf_counter()
        self.bus.write_goals({sid: g})
        tc = time.perf_counter()
        rows, miss = [], 0
        while True:
            tb = time.perf_counter()
            if tb - tc >= STEP_POLL_S:
                break
            b = self.bus.read_range(sid, 56, 4)
            ta = time.perf_counter()
            if not b or len(b) < 4:
                miss += 1
                continue
            rows.append((((tb + ta) / 2 - tc) * 1000, dec_sm(b[0] | (b[1] << 8)), dec_sm(b[2] | (b[3] << 8)),
                         (ta - tb) * 1000))
        self.cmd[sid] = self.target[sid] = float(g)
        m = bench_tools.step_metrics([r[:3] for r in rows], p0, g, DEG_PER_COUNT)
        m |= {"k": k, "dir": "out" if k % 2 == 0 else "back", "write_ms": (tc - tw) * 1000, "misses": miss,
              "read_ms": statistics.fmean(r[3] for r in rows) if rows else None}
        T["steps"].append(m)
        T["rows"] += [(k, m["dir"], round(r[0], 3), r[1], r[2], round(r[3], 3)) for r in rows]
        T["misses"] += miss
        T["reads"] += len(rows) + miss
        T["k"] += 1
        T["next_t"] = time.perf_counter() + STEP_DWELL_S
        if miss > len(rows):
            return self._step_save(f"aborted: {miss} failed reads in one step")
        if T["k"] >= T["n"]:
            self._step_save("done")

    # --- ankle friction test ---
    def _fric_start(self, c: dict) -> None:
        why = self._bench_busy()
        if why:
            self.log(f"ankle friction test refused: {why}")
            return
        names = [n for n in (c.get("joints") or ["L_ankle_pitch", "R_ankle_pitch"])]
        amp = max(2.0, min(15.0, float(c.get("amp", FRIC_AMP_DEG))))
        spd = max(2.0, min(30.0, float(c.get("speed", FRIC_SPEED_DPS))))
        cyc = int(max(1, min(10, float(c.get("cycles", FRIC_CYCLES)))))
        for n in names:
            j = self.joint_by_name(n)
            sid, st = j["id"], self.state.get(j["id"], {})
            if not st.get("ok") or not st.get("torque") or self.target[sid] is None:
                self.log(f"ankle friction test refused: {n} is not torque on and holding")
                return
            b = self.to_deg(j, self.target[sid])
            lo, hi = j["soft_limit_deg"]
            if b - amp < lo or b + amp > hi:
                self.log(f"ankle friction test refused: {n} at {b:+.1f} deg, +-{amp:g} leaves its range {lo:g}..{hi:g}")
                return
        self.fric = {"queue": names, "cur": None, "results": [], "amp": amp, "speed": spd, "cycles": cyc,
                     "label": str(c.get("label") or "")[:40], "date": dt.datetime.now().isoformat(timespec="seconds")}
        self.log(f"ankle friction test: {', '.join(names)}, +-{amp:g} deg at {spd:g} deg/s, {cyc} cycles each "
                 f"(robot hung, feet free)")
        self._fric_next()

    def _fric_next(self) -> None:
        F = self.fric
        if not F["queue"]:
            return self._fric_finish("done")
        n = F["queue"].pop(0)
        j = self.joint_by_name(n)
        sid = j["id"]
        F["cur"] = {"name": n, "sid": sid, "base": float(self.target[sid]), "base_deg": self.to_deg(j, self.target[sid]),
                    "t0": time.perf_counter() + FRIC_SETTLE_S, "rows": []}

    def _fric_step(self, t0: float) -> None:
        F = self.fric
        if not F or not F.get("cur"):
            return
        cu = F["cur"]
        j, sid = self.joint(cu["sid"]), cu["sid"]
        st = self.state.get(sid, {})
        if not st.get("ok") or not st.get("torque") or self.cmd[sid] is None:
            return self._fric_finish(f"aborted: {cu['name']} not driven / no reply")
        if st.get("temp", 0) >= STEP_MAX_TEMP_C:
            return self._fric_finish(f"aborted: {cu['name']} {st['temp']} C")
        t = t0 - cu["t0"]
        if t < 0:
            return
        amp, spd = F["amp"], F["speed"]
        per = 4 * amp / spd
        total = F["cycles"] * per
        if t >= total + FRIC_SETTLE_S:
            self.target[sid] = cu["base"]
            F["results"].append(self._fric_eval(cu, per))
            F["cur"] = None
            return self._fric_next()
        if t < total:
            ph = (t % per) / per                      # 0 -> +amp -> 0 -> -amp -> 0
            x = amp * (4 * ph if ph < 0.25 else 2 - 4 * ph if ph < 0.75 else 4 * ph - 4)
            dv = 1 if (ph < 0.25 or ph >= 0.75) else -1
            since = min(abs(ph - 0.25), abs(ph - 0.75)) * per
        else:
            x, dv, since = 0.0, 0, 0.0
        goal = cu["base_deg"] + x
        self.target[sid] = self.cmd[sid] = self.to_counts(j, goal)
        c = st.get("current_unverified")
        cs = None if c is None else (-(int(c) & 0x7FFF) if int(c) & 0x8000 else int(c))
        cu["rows"].append([round(t, 3), round(goal, 3), round(self.to_deg(j, st["pos"]), 3), cs, st.get("load_unverified"),
                           dv, round(since, 3), st.get("voltage"), st.get("temp")])

    def _fric_eval(self, cu: dict, per: float) -> dict:
        def med(v):
            v = sorted(v)
            return None if not v else (v[len(v) // 2] if len(v) % 2 else 0.5 * (v[len(v) // 2 - 1] + v[len(v) // 2]))
        out = {"name": cu["name"], "id": cu["sid"], "base_deg": round(cu["base_deg"], 2), "n": len(cu["rows"])}
        for dv, key in ((1, "up"), (-1, "down")):
            rs = [r for r in cu["rows"] if r[5] == dv and r[6] >= FRIC_SKIP_S and r[3] is not None]
            out[f"current_{key}_median"] = med([r[3] for r in rs])
            out[f"abs_current_{key}_median"] = med([abs(r[3]) for r in rs])
            out[f"err_{key}_median_deg"] = None if not rs else round(med([r[2] - r[1] for r in rs]), 3)
        cu_, cd = out["current_up_median"], out["current_down_median"]
        out["current_swing_half"] = None if cu_ is None or cd is None else round(abs(cu_ - cd) / 2, 1)
        eu, ed = out["err_up_median_deg"], out["err_down_median_deg"]
        out["err_swing_half_deg"] = None if eu is None or ed is None else round(abs(eu - ed) / 2, 3)
        moving = [abs(r[3]) for r in cu["rows"] if r[5] and r[6] >= FRIC_SKIP_S and r[3] is not None]
        out["abs_current_moving_median"] = med(moving)
        out["abs_current_moving_max"] = max(moving) if moving else None
        out["rows"] = cu["rows"]
        self.log(f"ankle friction {cu['name']}: |current| while turning median {out['abs_current_moving_median']} "
                 f"(max {out['abs_current_moving_max']}), up {cu_} / down {cd} -> half swing {out['current_swing_half']}; "
                 f"lag up {eu:+.2f} / down {ed:+.2f} deg -> half swing {out['err_swing_half_deg']:.2f} deg"
                 if eu is not None and ed is not None else f"ankle friction {cu['name']}: too few samples")
        return out

    def _fric_finish(self, outcome: str) -> None:
        F, self.fric = self.fric, None
        if not F:
            return
        if F.get("cur"):
            self.target[F["cur"]["sid"]] = F["cur"]["base"]
            F["results"].append(self._fric_eval(F["cur"], 0.0))
        out = BENCH / "ankle_friction" / (stamp() + (f"_{F['label']}" if F["label"] else ""))
        out.mkdir(parents=True, exist_ok=True)
        for r in F["results"]:
            with open(out / f"{r['name']}.csv", "w", newline="") as fh:
                w = csv.writer(fh)
                w.writerow(["t_s", "goal_deg", "meas_deg", "current_signed", "load_unverified", "dir", "since_reversal_s",
                            "voltage_V", "temp_C"])
                w.writerows(r["rows"])
        res = [{k: v for k, v in r.items() if k != "rows"} for r in F["results"]]
        (out / "summary.json").write_text(json.dumps({
            "date": F["date"], "outcome": outcome, "label": F["label"],
            "conditions": {"robot": "hung / held, feet in the air (user setup)", "amp_deg": F["amp"],
                           "speed_dps": F["speed"], "cycles": F["cycles"], "skip_after_reversal_s": FRIC_SKIP_S},
            "definitions": {"up": "joint angle increasing", "down": "joint angle decreasing",
                            "current_signed": "present current register, bit 15 = sign (unverified units)",
                            "current_swing_half": "|median(up) - median(down)| / 2: the direction-dependent part "
                                                  "(friction), gravity on the foot cancels",
                            "err": "reading - goal"},
            "results": res}, indent=2))
        self.fric_last = res
        self.log(f"ankle friction test {outcome} -> {rel(out)}")
        if len(res) == 2 and all(r.get("abs_current_moving_median") is not None for r in res):
            a, b = res
            self.log(f"ankle friction: {a['name']} {a['abs_current_moving_median']} vs {b['name']} "
                     f"{b['abs_current_moving_median']} (|current| while turning, median)")

    def _step_save(self, outcome: str) -> None:
        T, self.steptest = self.steptest, None
        if not T:
            return
        sid = T["sid"]
        st = self.state.get(sid, {})
        out = BENCH / "step_response" / f"{stamp()}_ID{sid}_{T['name']}"
        out.mkdir(parents=True, exist_ok=True)
        with open(out / "samples.csv", "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["step", "dir", "t_ms", "pos_counts", "speed_reg", "read_ms"])
            w.writerows(T["rows"])
        keys = ("latency_ms", "rise_10_90_ms", "t90_ms", "peak_dps", "peak_speed_reg", "overshoot_counts",
                "final_err_counts", "settle_ms", "sample_ms", "read_ms", "write_ms")
        stats = {dr: {k: bench_tools.describe([s.get(k) for s in T["steps"] if s["dir"] == dr]) for k in keys}
                 for dr in ("out", "back")}
        ratio = [s["peak_dps"] / s["peak_speed_reg"] for s in T["steps"] if s.get("peak_speed_reg")]
        summary = {
            "date": T["date"], "outcome": outcome, "servo": {"id": sid, "name": T["name"]},
            "conditions": {"robot": "hung, feet in the air (user setup)", "supply": "bench PSU via buck module, 4.8 V set",
                           "voltage_reg_start": T["voltage0"], "voltage_reg_end": st.get("voltage"),
                           "temp_start_C": T["temp0"], "temp_end_C": st.get("temp"), "regs": T["regs"],
                           "amplitude_counts": T["amp"], "amplitude_deg": round(T["amp"] * DEG_PER_COUNT, 3),
                           "direction": "joint +" if T["dir"] > 0 else "joint -", "base_deg": round(T["base_deg"], 3),
                           "repetitions_each_way": T["reps"], "steps_done": len(T["steps"]),
                           "poll_s": STEP_POLL_S, "dwell_s": STEP_DWELL_S, "failed_reads": T["misses"],
                           "reads": T["reads"]},
            "definitions": {"t_ms": "sample time (midpoint of the read) after the goal write returned",
                            "latency_ms": "first sample > 2 counts from the start", "peak_dps": "max speed over "
                            ">= 5 ms windows of the positions", "out": "base -> base + step", "back": "base + step -> base",
                            "final_err_counts": "mean of the last 50 ms minus the goal, + = past the goal"},
            "stats": stats,
            "speed_reg_deg_s_per_unit": bench_tools.describe(ratio),
            "steps": T["steps"],
        }
        (out / "summary.json").write_text(json.dumps(summary, indent=2))
        brief = {"path": rel(out), "name": T["name"], "id": sid, "outcome": outcome, "n_steps": len(T["steps"]),
                 "voltage": T["voltage0"], "regs": T["regs"], "speed_reg_unit": summary["speed_reg_deg_s_per_unit"],
                 "stats": {dr: {k: v for k, v in s.items() if k in ("latency_ms", "rise_10_90_ms", "peak_dps",
                                                                    "overshoot_counts", "final_err_counts", "settle_ms",
                                                                    "sample_ms")} for dr, s in stats.items()}}
        self.step_last = brief
        self.step_runs = (self.step_runs + [brief])[-6:]
        self.log(f"step response {T['name']} {outcome} -> {rel(out)}")
        if outcome == "done" and T["queue"]:
            self._step_begin(T["queue"][0], T["amp"], T["reps"], T["dir"], T["queue"][1:])

    def _step_snapshot(self) -> dict:
        T = self.steptest
        return {"running": None if not T else {"id": T["sid"], "name": T["name"], "k": T["k"], "n": T["n"],
                                               "queue": T["queue"]},
                "last": self.step_last, "runs": self.step_runs,
                "defaults": {"amp": STEP_AMP_COUNTS, "reps": STEP_REPS, "poll_s": STEP_POLL_S, "dwell_s": STEP_DWELL_S}}

    # --- step 3 bench: Kp from sag (the robot's own weight as the load) ---
    def _kp_capture_start(self, mode: str, label: str, from_seq: bool = False) -> None:
        if mode not in ("hung", "standing"):
            self.log(f"Kp: unknown mode {mode}")
            return
        if not from_seq:
            why = self._bench_busy()
            if why:
                self.log(f"Kp capture refused: {why}")
                return
        bad = [j["name"] for j in self.joints if not self.calibrated(j) or self.cmd[j["id"]] is None
               or not self.state.get(j["id"], {}).get("ok")]
        if bad:
            self.log(f"Kp capture refused: not driven / no reply: {bad}")
            if from_seq:
                self._kp_abort("a servo is not driven")
            return
        names = [j["name"] for j in self.joints]
        self.kp["cap"] = {"mode": mode, "label": re.sub(r"[^A-Za-z0-9 +_.-]+", "_", label)[:40],
                          "t_end": time.perf_counter() + KP_CAP_S, "pos": {n: [] for n in names},
                          "goal": {n: [] for n in names}, "cur": {n: [] for n in names}, "volt": [], "lean": []}

    def _kp_seq_start(self, c: dict) -> None:
        mode = c.get("mode")
        if mode not in KP_SEQ:
            self.log(f"Kp: unknown sequence {mode}")
            return
        why = self._bench_busy()
        if why:
            self.log(f"Kp sequence refused: {why}")
            return
        af = self.sag["acc_f"]
        if mode == "standing" and not af:
            self.log("Kp standing: IMU not running, no tip-over check")
        self.kp["seq"] = {"mode": mode, "poses": KP_SEQ[mode], "i": 0, "phase": "start",
                          "g0": list(af) if af else None}
        n = len(KP_SEQ[mode])
        self.log(f"Kp {mode}: {n} poses, about {n * (4 + KP_SETTLE_S + KP_CAP_S) / 60:.0f} min")

    def _kp_abort(self, why: str) -> None:
        S, C = self.kp["seq"], self.kp["cap"]
        self.kp["seq"] = self.kp["cap"] = None
        if self.pose_move and self.pose_move.startswith("Kp"):
            self._coord_stop()
            self.pose_move = None
        if S or C:
            self.log(f"Kp: {why} ({len(self.kp['caps'])} captures kept; Fit & save still works)")

    def _kp_step(self, t0: float) -> None:
        K = self.kp
        S = K["seq"]
        if S:
            af = self.sag["acc_f"]          # low-passed (~0.1 s): a single jolt must not abort (user 2026-12-25)
            if S["mode"] == "standing" and S["g0"] and af:
                a, g = af, S["g0"]
                c = _dot(_unit(a), _unit(g))
                if math.degrees(math.acos(max(-1.0, min(1.0, c)))) > KP_TILT_ABORT_DEG:
                    return self._kp_abort(f"IMU tilt changed > {KP_TILT_ABORT_DEG:g} deg (tipping?)")
            if S["phase"] == "start":
                if S["i"] >= len(S["poses"]):
                    K["seq"] = None
                    self.log(f"Kp {S['mode']}: sequence done")
                    self._kp_fit_save()
                    return
                label, q = S["poses"][S["i"]]
                self._go_pose(f"Kp {S['mode']}: {label}", q)
                if not self.pose_move:
                    return self._kp_abort("pose move refused")
                S["phase"] = "moving"
            elif S["phase"] == "moving":
                if not self.pose_move and not self.coord:
                    if any(self.cmd[i] is None for i in self.ids):
                        return self._kp_abort("a servo is not driven")
                    S["phase"], S["t_end"] = "settle", t0 + KP_SETTLE_S
            elif S["phase"] == "settle" and t0 >= S["t_end"]:
                self._kp_capture_start(S["mode"], S["poses"][S["i"]][0], from_seq=True)
                S["phase"] = "capture"
            elif S["phase"] == "capture" and not K["cap"]:
                S["i"] += 1
                S["phase"] = "start"
        C = K["cap"]
        if not C:
            return
        for j in self.joints:
            st = self.state.get(j["id"])
            if not st or not st.get("ok") or st.get("t") != t0:
                continue
            if not st["torque"]:
                return self._kp_abort(f"{j['name']} torque off")
            n = j["name"]
            C["pos"][n].append(st["pos"])
            C["goal"][n].append(st["goal"])
            C["cur"][n].append(st.get("current_unverified"))
            C["volt"].append(st.get("voltage"))
        if self.sag["acc_f"] and (self.sag["mount"] or {}).get("pitch_axis"):
            ls = lean_side(self.sag["acc_f"], self.sag["mount"])
            if ls:
                C["lean"].append(ls[0])
        if t0 >= C["t_end"]:
            self._kp_finish_capture()

    def _kp_finish_capture(self) -> None:
        C, self.kp["cap"] = self.kp["cap"], None
        q, goal, sag, spread, cur = {}, {}, {}, {}, {}
        for j in self.joints:
            n = j["name"]
            P, Gl = C["pos"][n], C["goal"][n]
            if len(P) < 5:
                self.log(f"Kp capture '{C['label']}': too few readings of {n}, dropped")
                return
            pm, gm = statistics.fmean(P), statistics.fmean(Gl)
            q[n], goal[n] = self.to_deg(j, pm), self.to_deg(j, gm)
            sag[n], spread[n] = q[n] - goal[n], max(P) - min(P)
            cv = [v for v in C["cur"][n] if v is not None]
            cur[n] = statistics.fmean(cv) if cv else None
        lean = statistics.fmean(C["lean"]) if C["lean"] else None
        pitch = -lean if (C["mode"] == "hung" and lean is not None) else 0.0
        try:
            r = bench_tools.gravity_torques(q, C["mode"], pitch)
        except (ValueError, KeyError, ZeroDivisionError) as e:
            self.log(f"Kp capture '{C['label']}': model failed: {e}")
            return
        vv = [v for v in C["volt"] if v is not None]
        cap = {"label": C["label"], "mode": C["mode"], "time": dt.datetime.now().isoformat(timespec="seconds"),
               "q_deg": q, "goal_deg": goal, "sag_deg": sag, "spread_counts": spread, "G_nm": r["G"],
               "current_unverified": cur, "pelvis_pitch_model_deg": r["pitch_deg"], "lean_imu_deg": lean,
               "voltage": statistics.fmean(vv) if vv else None, "warnings": r["warnings"]}
        self.kp["caps"].append(cap)
        big = max(self.joints, key=lambda j: abs(r["G"][j["name"]]))["name"]
        self.log(f"Kp capture '{C['label']}' ({C['mode']}): largest load {big} {r['G'][big]:+.3f} N*m, "
                 f"sag {sag[big]:+.2f} deg" + (f"; WARNING {r['warnings'][0]}" if r["warnings"] else ""))

    def _kp_fit_save(self) -> None:
        caps = self.kp["caps"]
        if not caps:
            self.log("Kp: no captures to fit")
            return
        names = [j["name"] for j in self.joints]
        pts = lambda cs, n: [(c["G_nm"][n], math.radians(c["sag_deg"][n])) for c in cs]  # noqa: E731
        per_joint = {n: bench_tools.fit_kp(pts(caps, n)) for n in names}
        per_type, per_type_mode = {}, {}
        for t in bench_tools.JOINTS:
            ns = [n for n in names if n.endswith(t)]
            per_type[t] = bench_tools.fit_kp([p for n in ns for p in pts(caps, n)])
            for m in ("hung", "standing"):
                cs = [c for c in caps if c["mode"] == m]
                if cs:
                    per_type_mode[f"{t} ({m})"] = bench_tools.fit_kp([p for n in ns for p in pts(cs, n)])
        out = BENCH / "kp_sag" / stamp()
        out.mkdir(parents=True, exist_ok=True)
        with open(out / "captures.csv", "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["label", "mode", "joint", "q_deg", "goal_deg", "sag_deg", "G_nm", "spread_counts",
                        "current_unverified", "voltage", "lean_imu_deg", "warnings"])
            for c in caps:
                for n in names:
                    w.writerow([c["label"], c["mode"], n, round(c["q_deg"][n], 3), round(c["goal_deg"][n], 3),
                                round(c["sag_deg"][n], 4), round(c["G_nm"][n], 5), c["spread_counts"][n],
                                c["current_unverified"][n], c["voltage"], c["lean_imu_deg"], "; ".join(c["warnings"])])
        regs = {j["name"]: {k: self.state.get(j["id"], {}).get(k) for k in ("p", "d", "acc", "goal_speed")}
                for j in self.joints}
        vv = [c["voltage"] for c in caps if c["voltage"] is not None]
        summary = {
            "date": dt.datetime.now().isoformat(timespec="seconds"), "n_captures": len(caps),
            "conditions": {"supply": "bench PSU via buck module, 4.8 V set",
                           "voltage_reg_mean": statistics.fmean(vv) if vv else None, "servo_regs": regs,
                           "settle_s": KP_SETTLE_S, "capture_s": KP_CAP_S,
                           "model": "cad/v7 r1 URDF + measured electronics (firmware/measurements.yaml)",
                           "hung": "feet in the air; pelvis pitch from the IMU lean when the mount is set, else 0",
                           "standing": "both soles flat, vertical ground reactions under the CoM, split L/R by the CoM x; "
                                       "horizontal forces between the feet (locked wheels) are NOT modelled"},
            "definitions": {"sag_deg": "servo reading - goal (joint convention)", "G_nm": "model gravity (+ ground) "
                            "load on the joint, + pushes toward + angles", "kp_origin": "sag = G / Kp, N*m/rad",
                            "kp_offset_fit": "sag = offset + G / Kp (offset = dead band / zero error)"},
            "per_joint": per_joint, "per_type": per_type, "per_type_mode": per_type_mode, "captures": caps}
        (out / "summary.json").write_text(json.dumps(summary, indent=2))
        self.kp["last"] = {"path": rel(out), "n": len(caps), "per_joint": per_joint, "per_type": per_type,
                           "per_type_mode": per_type_mode}
        self.log(f"Kp fit ({len(caps)} captures) -> {rel(out)}")

    def _kp_snapshot(self) -> dict:
        S, C = self.kp["seq"], self.kp["cap"]
        caps = [{"label": c["label"], "mode": c["mode"], "warnings": c["warnings"],
                 "sag_deg": {n: round(v, 3) for n, v in c["sag_deg"].items()},
                 "G_nm": {n: round(v, 4) for n, v in c["G_nm"].items()}} for c in self.kp["caps"][-30:]]
        return {"seq": None if not S else {"mode": S["mode"], "i": S["i"], "n": len(S["poses"]), "phase": S["phase"],
                                           "label": S["poses"][min(S["i"], len(S["poses"]) - 1)][0]},
                "capturing": C["label"] if C else None, "caps": caps, "n_caps": len(self.kp["caps"]),
                "last": self.kp["last"], "seq_sizes": {m: len(v) for m, v in KP_SEQ.items()}}

    def _slow_snapshot(self) -> dict:
        SL = self.slow
        P = SL["plan"]
        C = self.coord if self.coord and self.coord.get("kind") == "slow" else None
        cur = None
        if C:
            S, s = C["samples"], C["progress"]
            o = S[C["cur_idx"]] if "cur_idx" in C else S[min(len(S) - 1, int(round(s * (len(S) - 1))))]
            cur = {"label": C["label"], "progress": round(s, 3), "T": C["T"], "peak_dps": round(C["speed_dps"], 1),
                   "margin_mm": o["margin_mm"], "contacts": o["contacts"], "tilt_change_deg": self._tilt_change(C)}
            if "guard" in C:
                G, adj = C["guard"], SL["adj"]
                cur["assist"] = {"stage": G["stage"], "lean_change_deg": G["lean_change"], "paused": G["paused"],
                                 "events": len(G["events"]), "paused_s": round(G["paused_s"], 1),
                                 "offset_deg": {k: round(v, 2) for k, v in adj["last_off"].items()},
                                 "comp_deg": {k: round(v, 2) for k, v in adj["comp"].items()},
                                 "press_deg": {k: round(v, 2) for k, v in adj.get("press", {"L": 0.0, "R": 0.0}).items()},
                                 "pelvis_deg": round(adj["pelvis"], 2),
                                 "pelvis_err_deg": None if G.get("pelvis_err") is None else round(G["pelvis_err"], 2),
                                 "landing": bool(G.get("land")) and not G["land"]["done"], "progress_rate": round(G.get("rate_k", 1.0), 2),
                                 "backoff_deg": {k: round(v, 2) for k, v in adj["backoff"].items()}}
            if C.get("cont"):
                K = C["cont"]
                cur["cont"] = {"stage": K["names"][K["k"]], "k": K["k"] + 1, "n_end": K["n_end"], "n": K["n"],
                               "Ts": K["Ts"], "junction": K["alpha"], "stopping": K["stop_requested"]}
        plan = None if not P else {
            "gait": P.get("gait", "moonwalk"), "play_model": P.get("play_model"), "play_deg": P.get("play_deg"), "D": P["D"], "theta": P["theta"], "H": P["H"], "min_margin_mm": P["min_margin_mm"], "ranges": P["ranges"],
            "toe_model": SLOW_TOE_MODELS[{"pad_only": "pad_only", "all": "all", "both": "both", False: "pad", True: "axle"}[P["toe_on_axle"]]],
            "max_tau_nm": P["max_tau_nm"], "back_per_cycle_mm": P["back_per_cycle_mm"],
            "stages": [{"name": st["name"], "slide": st["slide"], "min_margin_mm": st["min_margin_mm"],
                        "max_tau_nm": st["max_tau_nm"]} for st in P["stages"]]}
        fr = C["guard"].get("mpause") if C and "guard" in C else None
        meas = {"settings": SL["measure"], "frozen": None if not fr else {k: v for k, v in fr.items() if k != "t"},
                "snap_busy": bool(SL.get("msnap")), "last_snap": SL.get("msnap_last")}
        return {"measure": meas, "state": SL["state"], "pos": SL["pos"], "auto": SL["auto"], "params": SL["params"],
                "limits": SLOW_LIMITS, "plan": plan, "assist": SL["assist"], "precheck": SL["precheck"], "lean_ready": SL["lean_ready"], "cont": SL["cont"], "junctions": SLOW_CONT_JUNCTIONS, "preview_error": SL["preview_error"], "current": cur,
                "done": SL["done"][-12:], "n_done": len(SL["done"]), "last": SL["last"],
                "waiting_s": None if SL["next_t"] is None else max(0.0, SL["next_t"] - time.perf_counter())}

    def _ready_snapshot(self) -> dict:
        C = self.coord if self.coord and self.coord.get("kind") == "ready" else None
        cur = None
        if C:
            P, s = C["plan"], C["progress"]
            S = P["samples"][::-1] if C["back"] else P["samples"]
            o = S[min(len(S) - 1, int(round(s * (len(S) - 1))))]   # nearest sample by progress (display only)
            cur = {"progress": round(s, 3), "back_mm": o["back_mm"], "theta_deg": o["theta_deg"],
                   "margin_mm": o["margin_mm"], "contacts": o["contacts"], "tilt_change_deg": self._tilt_change(C),
                   "T": C["T"], "peak_dps": round(C["speed_dps"], 1), "label": C["label"]}
        return {"state": self.ready["state"], "params": self.ready["params"], "limits": READY_LIMITS,
                "plan": _plan_summary(self.ready["plan"]), "preview": _plan_summary(self.ready["preview"]),
                "preview_error": self.ready.get("preview_error"), "current": cur, "last": self.ready["last"]}

    def snapshot(self) -> dict:
        with self.lock:
            servos = []
            for j in self.joints:
                sid = j["id"]
                st = dict(self.state.get(sid, {}))
                lo, hi = self.limits(j)
                servos.append({
                    "id": sid, "name": j["name"], "calibrated": self.calibrated(j),
                    "raw_zero": j.get("raw_zero"), "sign": j.get("sign"), "soft_limit_deg": j.get("soft_limit_deg"),
                    "limit_counts": [lo, hi], "driven": self.cmd[sid] is not None,
                    "cmd": self.cmd[sid], "target": self.target[sid], "state": st, "static": self.static.get(sid, {}),
                    "stand_deg": self.stand_deg.get(j["name"]),
                })
            T = self.test
            test = None if not T else {k: T.get(k) for k in ("phase", "msg", "result", "path", "goal_deg")}
            zacc = None if not self.zero_acc else max(0.0, self.zero_acc["t_end"] - time.perf_counter())
            return {"servos": servos, "loop_hz": self.loop_hz, "max_speed_dps": self.max_speed_dps,
                    "connected": self.connected, "bus_errors": self.bus_errors,
                    "link_outages": self.link_outages[-10:],
                    "link": dict(getattr(getattr(self.bus, "br", None), "stats", {}) or {}), "events": list(self.events),
                    "temp_cutoff_c": TEMP_CUTOFF_C,
                    "eeprom": self.eeprom,
                    "zero": {"n": len(self.zero_samples), "need": ZERO_MIN_SAMPLES, "sampling_s_left": zacc,
                             "samples": self.zero_samples, "result": self.zero_result},
                    "test": test, "pose_move": self.pose_move,
                    "gait": None if not self.gait else
                    {k: self.gait.get(k) for k in ("phase", "msg", "speed", "source", "duration_s", "tick", "gait_t", "info",
                                                   "clamps", "result", "path")} | {"speeds": GAIT_SPEEDS},
                    "imu": self.imu | {"zeroing": self.imu_bias_acc is not None},
                    "acc_cal": {"cal": self.acc_cal["cal"], "active": self.acc_cal["active"],
                                "faces": self.acc_cal["faces"], "faces_all": ACC_FACES, "free": self.acc_cal["free"],
                                "fit_min": ACC_FIT_MIN_POINTS,
                                "capturing": self.acc_cal["cap"]["face"] if self.acc_cal["cap"] else None},
                    "ready": self._ready_snapshot(),
                    "steptest": self._step_snapshot(),
                    "fric": {"running": bool(self.fric), "joint": (self.fric or {}).get("cur", {}) and self.fric["cur"]["name"],
                             "last": self.fric_last},
                    "kp": self._kp_snapshot(),
                    "slow": self._slow_snapshot(),
                    "v21": self.v21.snapshot(),
                    "sag": {"mount": self.sag["mount"], "averaging": None if not self.sag["avg"] else self.sag["avg"]["kind"],
                            "live": self._sag_live(), "durations": SAG_DURATIONS, "last": self.sag["last"],
                            "rec": None if not self.sag["rec"] else
                            {"label": self.sag["rec"]["label"], "push": self.sag["rec"]["push"],
                             "duration_s": self.sag["rec"]["duration_s"],
                             "t_s": time.perf_counter() - self.sag["rec"]["t0"]}},
                    "stand": {"speed_dps": STAND_SPEED_DPS, "speed_factors": STAND_SPEED_FACTORS, "hold_s": STAND_HOLD_S,
                              "pass_err_deg": STAND_PASS_ERR_DEG, "pass_temp_c": STAND_PASS_TEMP_C}}


def _plan_summary(P: dict | None) -> dict | None:
    if not P:
        return None
    S = P["samples"]
    ext = {n: [round(min(o["q"][sd][m] for o in S for sd in "LR"), 1), round(max(o["q"][sd][m] for o in S for sd in "LR"), 1)]
           for m, n in enumerate(("hip", "knee", "ankle"))}
    return {k: P[k] for k in ("toe", "back_mm", "theta_deg", "hip_mm", "stand_hip_mm", "switch_deg", "min_margin_mm")} | {
        "joint_range_deg": ext, "end_q": S[-1]["q"], "end_margin_mm": S[-1]["margin_mm"],
        "end_contacts": S[-1]["contacts"], "n": len(S)}


def load_joints() -> list[dict]:
    cal = yaml.safe_load(CALIB.read_text())
    return sorted(({"name": n} | v for n, v in cal["joints"].items()), key=lambda j: j["id"])


def load_stand_deg() -> dict[str, float]:
    p = json.loads(PARAMS.read_text())
    return {n: math.degrees(q) for n, q in zip(p["joint_order"], p["q_stand_rad"])}


def make_handler(ctl: Controller):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, code: int, body: bytes, ctype: str) -> None:
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/api/state":
                return self._send(200, json.dumps(ctl.snapshot()).encode(), "application/json")
            if self.path in ("/", "/index.html"):
                return self._send(200, (STATIC / "index.html").read_bytes(), "text/html; charset=utf-8")
            self._send(404, b"not found", "text/plain")

        def do_POST(self):
            if self.path != "/api/cmd":
                return self._send(404, b"not found", "text/plain")
            n = int(self.headers.get("Content-Length", 0))
            try:
                cmd = json.loads(self.rfile.read(n))
            except json.JSONDecodeError:
                return self._send(400, b"bad json", "text/plain")
            if cmd.get("action") == "slow_plan":                 # plan here, not in the bus thread (~2 s)
                prm = dict(ctl.slow["params"])
                try:
                    for k, (lo, hi) in SLOW_LIMITS.items():
                        if k in cmd:
                            prm[k] = max(lo, min(hi, float(cmd[k])))
                    if cmd.get("toe_model") in SLOW_TOE_MODELS:
                        prm["toe_model"] = cmd["toe_model"]
                    if cmd.get("gait") in ("moonwalk", "glide"):
                        prm["gait"] = cmd["gait"]
                    if cmd.get("play_model") in SLOW_PLAY_MODELS:
                        prm["play_model"] = cmd["play_model"]
                    glide = prm.get("gait") == "glide"
                    pm = prm.get("play_model", SLOW_PLAY_DEFAULT)
                    if pm in SLOW_MIXES and glide:
                        pm = prm["play_model"] = "sym1"   # the glide has no up stages to mix
                    play = SLOW_PLAY_MODELS[pm][0]
                    tm = {"pad_only": "pad_only", "all": "all", "both": "both", "pad": False, "axle": True}[prm["toe_model"]]
                    geom = (prm.get("gait", "moonwalk"), prm["D"], 0.0 if glide else prm["theta"], prm["H"], tm, pm)
                    P = ctl.slow["plan"]
                    if not P or (P.get("gait", "moonwalk"), P["D"], P["theta"], P["H"], P["toe_on_axle"],
                                 P.get("play_model")) != geom:
                        if (ctl.slow["pos"] is not None or ctl.coord) and not P:
                            # 2027-01-02 18:06: Plan pressed on a fresh UI while the stand test's move ran -> P None
                            # crashed the log line below (and would have stored plan=None)
                            ctl.log("slow gait plan refused: a move is running and there is no plan yet; press Plan "
                                    "again when it has finished")
                            return self._send(200, b"{}", "application/json")
                        if ctl.slow["pos"] is not None or ctl.coord:
                            ctl.log("slow gait: the step geometry cannot change mid-gait (go back to standing first); "
                                    "only stage / pause times were updated")
                            if P:
                                prm["D"], prm["theta"], prm["H"] = P["D"], P["theta"], P["H"]
                                prm["toe_model"] = {"pad_only": "pad_only", "all": "all", "both": "both", False: "pad", True: "axle"}[P["toe_on_axle"]]
                                prm["gait"] = P.get("gait", "moonwalk")
                                prm["play_model"] = P.get("play_model", SLOW_PLAY_DEFAULT)
                        else:
                            with PLAN_LOCK:
                                old_play = static_model.PLAY_DEG
                                static_model.PLAY_DEG = play if play is not None else old_play
                                try:
                                    if glide:
                                        P = slow_build_glide_plan(prm["D"], prm["H"], n=SLOW_PLAN_N, toe_on_axle=tm)
                                    elif pm in SLOW_MIXES:
                                        ma, mb = SLOW_MIXES[pm]
                                        mc = SLOW_MIX_R_SLIDE.get(pm)
                                        P = slow_build_mixed_plan(prm["D"], prm["theta"], prm["H"], n=SLOW_PLAN_N,
                                                                  toe_on_axle=tm, play_a=SLOW_PLAY_MODELS[ma][0],
                                                                  play_b=SLOW_PLAY_MODELS[mb][0],
                                                                  r_slide_play=SLOW_PLAY_MODELS[mc][0] if mc else None,
                                                                  r_slide_blend_to=MIX_R_SLIDE_BLEND_TO)
                                    else:
                                        P = slow_build_plan(prm["D"], prm["theta"], prm["H"], n=SLOW_PLAN_N,
                                                            toe_on_axle=tm)
                                finally:
                                    static_model.PLAY_DEG = old_play
                            P.setdefault("gait", "moonwalk")
                            P.update(play_deg=(list(play) if play is not None else
                                               ["R-up half " + ",".join(f"{v:g}" for v in SLOW_PLAY_MODELS[SLOW_MIXES[pm][0]][0]),
                                                "L-up half " + ",".join(f"{v:g}" for v in SLOW_PLAY_MODELS[SLOW_MIXES[pm][1]][0])]
                                               + ([f"3 R slide " + ",".join(f"{v:g}" for v in SLOW_PLAY_MODELS[SLOW_MIX_R_SLIDE[pm]][0])
                                                   + f" (pelvis blended by s {MIX_R_SLIDE_BLEND_TO:g})"] if pm in SLOW_MIX_R_SLIDE else [])),
                                     play_model=pm, n=SLOW_PLAN_N)
                    ctl.slow.update(plan=P, preview_error=None, params=prm)
                    ctl.log(f"slow gait plan ({'GLIDE wheel test, both feet flat' if P.get('gait') == 'glide' else SLOW_TOE_MODELS[prm['toe_model']]}): step {prm['D']:g} mm, "
                            f"toe {0 if P.get('gait') == 'glide' else prm['theta']:g} deg, hip {prm['H']:g} mm, "
                            f"play model {SLOW_PLAY_MODELS[P.get('play_model', SLOW_PLAY_DEFAULT)][1]}, "
                            f"min margin {P['min_margin_mm']:.1f} mm, {prm['stage_s']:g} s per stage")
                except (ValueError, TypeError) as e:
                    ctl.slow.update(preview_error=str(e))
                    ctl.log(f"slow gait plan failed: {e}")
                return self._send(200, b"{}", "application/json")
            if cmd.get("action") in ("ready_preview", "ready_go"):   # plan here, not in the bus thread (~1 s)
                prm = dict(READY_DEFAULT)
                try:
                    for k, (lo, hi) in READY_LIMITS.items():
                        if k in cmd:
                            prm[k] = max(lo, min(hi, float(cmd[k])))
                    if cmd.get("toe") in ("L", "R"):
                        prm["toe"] = cmd["toe"]
                    P = ready_plan(toe=prm["toe"], back_mm=prm["back_mm"], theta_deg=prm["theta_deg"],
                                   hip_mm=prm["hip_mm"], toe_on_axle=False)
                    P["duration_s"] = prm["duration_s"]
                    ctl.ready["preview"], ctl.ready["preview_error"] = P, None
                    cmd["plan"] = P
                except (ValueError, TypeError) as e:
                    ctl.ready["preview"], ctl.ready["preview_error"] = None, str(e)
                    cmd["plan_error"] = str(e)
                ctl.ready["params"] = prm
                cmd["duration_s"] = prm["duration_s"]
                if cmd["action"] == "ready_preview":
                    return self._send(200, b"{}", "application/json")
            ctl.submit(cmd)
            self._send(200, b"{}", "application/json")

    return H


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyACM0", help="USB port, or udp:<ip>[:5006] for the Wi-Fi bridge")
    ap.add_argument("--sim", action="store_true", help="simulated servos, no hardware")
    ap.add_argument("--http", type=int, default=8765)
    args = ap.parse_args()

    if args.sim:  # never touch the real calibration.yaml / bench files from the simulator
        import shutil
        import tempfile
        global CALIB, BENCH
        tmp = pathlib.Path(tempfile.mkdtemp(prefix="servo_ui_sim_"))
        shutil.copy(CALIB, tmp / "calibration.yaml")
        CALIB, BENCH = tmp / "calibration.yaml", tmp / "bench"
        print(f"SIM: calibration and bench files go to {tmp}")
    joints = load_joints()
    ids = [j["id"] for j in joints]
    bus = SimBus(ids) if args.sim else RealBus(args.port, ids)
    ctl = Controller(bus, joints, load_stand_deg())
    th = threading.Thread(target=ctl.run, daemon=True)
    th.start()
    srv = ThreadingHTTPServer(("127.0.0.1", args.http), make_handler(ctl))
    print(f"{'SIM' if args.sim else args.port}: open http://localhost:{args.http}  (Ctrl+C quits; servos keep their state)")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        ctl.running = False
        th.join(timeout=1)
        srv.server_close()


if __name__ == "__main__":
    main()
