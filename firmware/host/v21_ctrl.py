"""train/v21 slow moonwalk controller (SlowCtrl + LeanFilter, 18 deg / 174 mm / 8 s per stage) on the robot.

The controller itself is NOT copied here: it is loaded read-only from train/v21/handoff/slow_ctrl_8s/ (slow_ctrl.py,
params.npz), so the robot runs exactly the files the training computer handed over. It needs numpy: start the UI with
the moonwalk-host conda env (~/miniconda3/envs/moonwalk-host/bin/python servo_ui.py ...). Without numpy the rest of
the UI works and this mode refuses to start.

What this runner does (train/v21/handoff/slow_ctrl_8s/README.md, "How to call it" and "Suggested order"):
  - replaces the mix4 plan and EVERY slow-gait assist (comp, hover, land, toe_press, ...): none of them run here;
  - blend: min-jerk from the commanded pose to the table's t = 0 pose (L on its toe, ankle bias, no feedback);
  - hold: t frozen at 0 while step() is called (feedback balancing) for hold_s;
  - run: t advances through the requested number of stages, stages back to back (no pauses between them);
  - end hold: t frozen at the end, step() still called, until End (or an abort);
  - IMU guard as in the slow gait (pause = freeze t at guard_deg lean change from the stage start, resume when settled,
    abort at 8 deg or after 15 s paused), IMU tilt abort (20 deg), ankle stall guard (goal held <= 2 deg beyond the
    reading), soft limits, jump check, missed-read abort; temperature cut-off and torque-off are handled by the main
    loop (a servo that stops being driven aborts this mode);
  - link pause: t frozen while the bus is down; step() resumes when it answers again;
  - logs every loop to bench/v21_ctrl/<stamp>_<label>/move.csv + summary.json (t, lean, rate, u as asked).
Lean fed to the controller: LeanFilter(accelerometer lean of the CALIBRATED reading, gyro rate), rate =
-(gyr_corr . pitch_axis). The guard uses the same low-passed lean_deg as the slow gait, so guard numbers compare.
"""
from __future__ import annotations

import csv
import datetime as dt
import hashlib
import importlib.util
import json
import math
import pathlib
import time

V21_DIR = pathlib.Path(__file__).resolve().parents[2] / "train" / "v21" / "handoff" / "slow_ctrl_8s"
V21_DEFAULT = {"feedback": True, "hold_s": 3.0, "stages": 6, "blend_s": 3.0, "label": "", "slow_up": False,
               "slow_slide": False}
# slow t (robot side, user 2027-01-02 15:2x; NOT in the handoff, whose README says no slow-down windows): the gait time
# t runs slower in these windows, the controller itself is unchanged (its feedback still runs in wall time).
#   slow_up:    "2 L up" / "2 R up" from s 0.55 to the stage end, SLOW_UP_FACTOR x slower (both toe-pad snaps: the pad
#               rear edge touches at s ~0.66, the pad face seats at s ~0.93; 4/4 floor runs snapped forward at s 0.66-0.69)
#   slow_slide: every slide stage SLOW_SLIDE_FACTOR x slower (as the slow gait's slide_slow)
# ramped in / out over SLOW_RAMP of the stage (s = quintic progress inside the stage, as ctrl.where gives it).
SLOW_UP_WINDOW = (0.55, 1.0)
SLOW_UP_FACTOR = 3.0
SLOW_SLIDE_FACTOR = 2.5
SLOW_RAMP = 0.05
V21_LIMITS = {"hold_s": (0.0, 600.0), "stages": (1, 18), "blend_s": (2.0, 20.0)}
V21_MOUNT_DATE = "2027-01-01T15:31"   # lean_ref -0.92 deg belongs to this IMU mount calibration (handoff README)
V21_START_TOL_DEG = 6.0          # commanded pose must be this close to the t = 0 pose (v1: mix4 ready_L within ~1 deg;
#                                  v2 2027-01-02 17:15: its t = 0 pose is 2.6 / 3.2 deg from v1 at the L knee / ankle)
V21_BLEND_MAX_DPS = 10.0         # blend slower if a joint would need more than this (min-jerk peak)
STAGES = ("1 L down", "2 R up", "3 L slide", "1 R down", "2 L up", "3 R slide")
ORDER = ("L_hip_pitch", "L_knee_pitch", "L_ankle_pitch", "R_hip_pitch", "R_knee_pitch", "R_ankle_pitch")


class V21Runner:
    def __init__(self, ctl, lean_side, bench: pathlib.Path, rel, stamp, K: dict):
        self.ctl, self.lean_side, self.bench, self.rel, self.stamp, self.K = ctl, lean_side, bench, rel, stamp, K
        self.settings = dict(V21_DEFAULT)
        self.run: dict | None = None
        self.last: dict | None = None
        self.mod = None
        self.load_error: str | None = None

    # ---------- helpers ----------
    def active(self) -> bool:
        return self.run is not None

    def _load(self):
        if self.mod is not None:
            return self.mod
        try:
            import numpy  # noqa: F401
        except ImportError:
            self.load_error = ("numpy is not installed in this Python: start the UI with "
                               "~/miniconda3/envs/moonwalk-host/bin/python servo_ui.py ...")
            return None
        src = V21_DIR / "slow_ctrl.py"
        if not src.exists() or not (V21_DIR / "params.npz").exists():
            self.load_error = f"controller files not found in {V21_DIR}"
            return None
        spec = importlib.util.spec_from_file_location("v21_slow_ctrl", src)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        self.mod, self.load_error = mod, None
        return mod

    @staticmethod
    def _sha(p: pathlib.Path) -> str:
        return hashlib.sha256(p.read_bytes()).hexdigest()[:16]

    def _enc(self) -> list | None:
        c = self.ctl
        out = []
        for n in ORDER:
            j = c.joint_by_name(n)
            st = c.state.get(j["id"], {})
            if not st.get("ok"):
                return None
            out.append(c.to_deg(j, st["pos"]))
        return out

    def _cmd_deg(self) -> list:
        c = self.ctl
        return [c.to_deg(c.joint_by_name(n), c.cmd[c.joint_by_name(n)["id"]]) for n in ORDER]

    def _pose0(self, ctrl) -> list:
        """t = 0 pose of the table: planned hip / knee, ankle = phi - (hip - knee) + bias, no feedback."""
        hl, kl, hr, kr, pl, pr = (float(v) for v in ctrl.tab[0, 0])
        b = ctrl.bias[:, 5]      # where(0) -> stage 0, s = 0: the bias is the previous stage's (index 5)
        return [hl, kl, pl - (hl - kl) + float(b[0]), hr, kr, pr - (hr - kr) + float(b[1])]

    def _busy(self) -> str | None:
        c = self.ctl
        if c.coord or c.pose_move:
            return "a pose move / slow-gait stage is running"
        if c.gait_active():
            return "gait running"
        if c.test and c.test.get("phase") in ("moving", "holding"):
            return "stand test running"
        if c.steptest or c.fric or c.kp["seq"] or c.kp["cap"]:
            return "a bench test is running"
        if c.sag["rec"]:
            return "pose check recording"
        if c.slow.get("next_t") is not None or c.slow.get("auto"):
            return "slow gait auto-continue is queued (Stop auto first)"
        return None

    # ---------- actions ----------
    def action(self, cmd: dict) -> None:
        act = cmd.get("action")
        if act == "v21_set":
            return self._set(cmd)
        if act == "v21_start":
            self._set(cmd)
            return self.start()
        if act == "v21_stop":
            return self.stop()
        if act == "v21_end":
            return self.end()
        self.ctl.log(f"unknown v21 action {act}")

    def _set(self, cmd: dict) -> None:
        S = self.settings
        for k, (lo, hi) in V21_LIMITS.items():
            if k in cmd:
                try:
                    v = float(cmd[k])
                except (TypeError, ValueError):
                    continue
                S[k] = int(max(lo, min(hi, round(v)))) if k == "stages" else max(lo, min(hi, v))
        for k in ("feedback", "slow_up", "slow_slide"):
            if k in cmd:
                S[k] = bool(cmd[k])
        if "label" in cmd:
            S["label"] = "".join(ch for ch in str(cmd["label"])[:40] if ch.isalnum() or ch in "-_")

    def start(self) -> None:
        c = self.ctl
        if self.run:
            return c.log("v21 controller: already running")
        why = self._busy()
        if why:
            return c.log(f"v21 controller refused: {why}")
        if any(not c.calibrated(j) for j in c.joints) or any(
                c.cmd[i] is None or not c.state.get(i, {}).get("ok") for i in c.ids):
            return c.log("v21 controller refused: all 6 servos must be calibrated, on and driven here")
        m = c.sag["mount"] or {}
        if not c.imu["ok"] or not c.imu.get("data") or not m.get("pitch_axis") or not m.get("level_g"):
            return c.log("v21 controller refused: IMU not running or no IMU mount calibration (pitch axis)")
        sim = (c.imu.get("info") or {}).get("chip") == "sim"
        if not c.acc_cal["active"] and not sim:
            return c.log("v21 controller refused: accelerometer calibration not active (lean_ref assumes it)")
        if not sim and not str(m.get("date", "")).startswith(V21_MOUNT_DATE):
            c.log(f"v21 controller WARNING: IMU mount calibration is from {m.get('date')}, the controller's lean_ref was "
                  f"fitted with the one of {V21_MOUNT_DATE}; check it hung first")
        mod = self._load()
        if mod is None:
            return c.log(f"v21 controller refused: {self.load_error}")
        ctrl, filt = mod.SlowCtrl(V21_DIR / "params.npz"), mod.LeanFilter()
        S = dict(self.settings)
        if not S["feedback"]:
            ctrl.kp = ctrl.kd = ctrl.ki = 0.0
        pose0 = self._pose0(ctrl)
        start = self._cmd_deg()
        gap = max(abs(a - b) for a, b in zip(start, pose0))
        if gap > V21_START_TOL_DEG:
            worst = ORDER[max(range(6), key=lambda i: abs(start[i] - pose0[i]))]
            return c.log(f"v21 controller refused: commanded pose is {gap:.1f} deg from its t = 0 pose ({worst}); go to "
                         "the L-toe ready pose first (slow gait: Standing -> ready)")
        for n, v in zip(ORDER, pose0):
            lo, hi = c.joint_by_name(n)["soft_limit_deg"]
            if not lo <= v <= hi:
                return c.log(f"v21 controller refused: t = 0 pose {n} {v:.1f} deg outside the soft limits")
        T = [float(x) for x in ctrl.T]
        n = int(S["stages"])
        t_end = sum(T[k % 6] for k in range(n))
        blend_T = max(S["blend_s"], 1.875 * gap / V21_BLEND_MAX_DPS)
        t0 = time.perf_counter()
        d = c.imu["data"]
        if c.slow.get("hold"):
            c._hold_save()
        self.run = {
            "ctrl": ctrl, "filt": filt, "S": S, "pose0": pose0, "start": start, "blend_T": blend_T,
            "phase": "blend", "t0": t0, "t_phase": t0, "t_prev": None, "gait_t": 0.0, "t_end": t_end, "n": n, "T": T,
            "g0": list(d["acc_g"]), "date": dt.datetime.now().isoformat(timespec="seconds"),
            "slow_pos0": c.slow.get("pos"), "miss": {i: 0 for i in c.ids}, "rows": [],
            "guard": {"stage": None, "lean0": None, "trigger": None, "paused": False, "pause_t": None, "calm_s": 0.0,
                      "hist": [], "events": [], "paused_s": 0.0, "max_abs": {}},
            "stall": {sd: {"ref_t": t0, "ref_m": None, "ref_g": None, "dir": 0.0, "hold": 0.0, "t": None} for sd in "LR"},
            "stall_events": [], "link": None, "link_pauses": [], "lean": None, "rate": None, "lean_acc": None,
            "stage": "blend", "s": 0.0, "goal": None, "sent": None, "outcome": None,
        }
        c.slow.update(state="v21 controller running", pos=None, auto=0, next_t=None)
        c.log(f"v21 controller: start ({'feedback ON' if S['feedback'] else 'feedback OFF (kp = kd = ki = 0)'}), "
              f"blend {gap:.1f} deg in {blend_T:.1f} s, hold {S['hold_s']:g} s at t = 0, then {n} stage(s) = "
              f"{t_end:.0f} s at plan speed"
              + (f"; slow t: up s {SLOW_UP_WINDOW[0]:g}-{SLOW_UP_WINDOW[1]:g} {SLOW_UP_FACTOR:g}x" if S["slow_up"] else "")
              + (f"; slow t: slides {SLOW_SLIDE_FACTOR:g}x" if S["slow_slide"] else "") + f"; guard {'on ' + str(c.slow['assist'].get('guard_deg')) + ' deg' if c.slow['assist'].get('guard') else 'OFF'}; "
              "every slow-gait assist is off in this mode")

    def stop(self) -> None:
        """Freeze t where it is and keep balancing (end hold). During the blend: end at once (servos hold)."""
        R = self.run
        if not R:
            return
        if R["phase"] == "blend":
            return self._finish("stopped during the blend", held=True)
        if R["phase"] in ("hold", "run"):
            R["stopped_at"] = round(R["gait_t"], 3)
            R["t_end"] = R["gait_t"]
            self._phase("end_hold", time.perf_counter())
            self.ctl.log(f"v21 controller: stopped at t {R['gait_t']:.1f} s ({R['stage']}); t frozen, feedback still "
                         "balancing; press End to release")

    def end(self) -> None:
        R = self.run
        if not R:
            return
        self._finish("ended by user" if R["phase"] == "end_hold" else f"ended by user during {R['phase']}", held=True)

    def abort(self, why: str) -> None:
        if self.run:
            self._finish(f"aborted: {why}", held=any(self.ctl.cmd[i] is not None for i in self.ctl.ids))

    # ---------- loop ----------
    def _phase(self, name: str, t0: float) -> None:
        R = self.run
        R["phase"], R["t_phase"] = name, t0
        G = R["guard"]
        G.update(stage=None, paused=False)     # new lean reference at the next tick

    def step(self, t0: float) -> None:
        R = self.run
        if not R:
            return
        c, K = self.ctl, self.K
        if any(c.cmd[i] is None for i in c.ids):
            return self.abort("a servo stopped being driven (torque off / temperature / STOP)")
        if c.link_down_t0 is not None:          # link pause: t frozen, servos hold their last goal
            if R["link"] is None:
                R["link"] = {"t": t0, "phase": R["phase"], "gait_t": round(R["gait_t"], 3), "stage": R["stage"]}
            R["t_prev"] = t0
            return
        if R["link"] is not None:
            L = R.pop("link")
            R["link"] = None
            L["gap_s"] = round(t0 - L.pop("t"), 3)
            R["link_pauses"].append(L)
            R["t_phase"] += L["gap_s"]          # blend / hold clocks resume where they stopped
            if R["guard"].get("pause_t") is not None:
                R["guard"]["pause_t"] += L["gap_s"]
            c.log(f"v21 controller: link back after {L['gap_s']:.2f} s, resumes at t {R['gait_t']:.1f} s")
        dt_ = 0.0 if R["t_prev"] is None else max(0.0, min(0.1, t0 - R["t_prev"]))
        R["t_prev"] = t0
        for i in c.ids:
            st = c.state.get(i, {})
            R["miss"][i] = 0 if st.get("ok") and st.get("t") == t0 else R["miss"][i] + 1
            if R["miss"][i] >= K["READY_MISS_LIMIT"]:
                return self.abort(f"ID {i} missed {K['READY_MISS_LIMIT']} reads in a row")
        d = c.imu.get("data") if c.imu["ok"] else None
        m = c.sag["mount"] or {}
        if not d or not m.get("pitch_axis"):
            return self.abort("IMU lost")
        tilt = self._tilt(R["g0"], d["acc_g"])
        if tilt is not None and tilt > K["READY_TILT_ABORT_DEG"]:
            return self.abort(f"IMU tilt changed {tilt:.1f} deg (> {K['READY_TILT_ABORT_DEG']:g})")
        enc = self._enc()
        if enc is None:
            return                              # a read missed this loop (counted above): hold
        ax = m["pitch_axis"]
        rate = -sum(g * a for g, a in zip(d["gyr_corr_dps"], ax))
        ls = self.lean_side(d["acc_g"], m)
        if ls is None:
            return self.abort("accelerometer lean not usable")
        lean = R["filt"].step(ls[0], rate, dt_)
        R.update(lean=lean, rate=rate, lean_acc=ls[0], side=ls[1])
        ctrl = R["ctrl"]
        ph = R["phase"]
        # ----- phase logic -----
        if ph == "blend":
            x = min(1.0, (t0 - R["t_phase"]) / R["blend_T"])
            s = x * x * x * (10 - 15 * x + 6 * x * x)
            goal = [a + (b - a) * s for a, b in zip(R["start"], R["pose0"])]
            R["stage"], R["s"] = "blend", x
            if x >= 1.0:
                ctrl.reset()
                self._phase("hold", t0)
                c.log(f"v21 controller: at the t = 0 pose, holding {R['S']['hold_s']:g} s with "
                      f"{'feedback' if R['S']['feedback'] else 'no feedback'}")
        else:
            if ph == "hold" and t0 - R["t_phase"] >= R["S"]["hold_s"]:
                self._phase("run", t0)
                ph = "run"
                c.log(f"v21 controller: gait starts ({R['n']} stage(s), {R['t_end']:.0f} s)")
            if ph == "run":
                name = STAGES[ctrl.where(R["gait_t"])[0]] if R["gait_t"] < R["t_end"] else None
                if not self._guard(R, t0, dt_, name):
                    return
                kk, ss = ctrl.where(R["gait_t"])
                R["rate_k"] = self._rate_k(R["S"], STAGES[kk], ss)
                if not R["guard"]["paused"]:
                    R["gait_t"] = min(R["t_end"], R["gait_t"] + dt_ * R["rate_k"])
                if R["gait_t"] >= R["t_end"] - 1e-9:
                    self._phase("end_hold", t0)
                    c.log(f"v21 controller: {R['n']} stage(s) done at t {R['gait_t']:.1f} s; holding with feedback, "
                          "press End to release")
            else:   # hold / end_hold: abort-only guard against the phase-start lean
                if not self._guard(R, t0, dt_, None):
                    return
            k, s = ctrl.where(R["gait_t"])
            if R["phase"] == "end_hold" and R["gait_t"] > 0 and abs(s) < 1e-9 and R["gait_t"] == R["t_end"]:
                R["stage"] = f"end ({STAGES[(k - 1) % 6]} done)"
            else:
                R["stage"] = STAGES[k] if R["phase"] == "run" else R["phase"]
            R["s"] = s
            goal = [float(v) for v in ctrl.step(R["gait_t"], enc, lean, rate, max(dt_, 1e-3))]
        R["goal"] = goal
        # ----- stall guard (ankles) and limits -----
        sent = list(goal)
        for sd, ia in (("L", 2), ("R", 5)):
            sent[ia] = goal[ia] + self._stall(R, sd, t0, dt_, goal[ia], enc[ia])
        row = {"t_s": round(t0 - R["t0"], 4), "phase": R["phase"], "gait_t": round(R["gait_t"], 4),
               "stage": R["stage"], "s": round(R["s"], 5)}
        for n, g, v in zip(ORDER, goal, sent):
            j = c.joint_by_name(n)
            v = c._clamp_deg(n, v)
            if not math.isfinite(v):
                return self.abort(f"non-finite goal for {n}")
            cnt = c.to_counts(j, v)
            if abs(cnt - c.cmd[j["id"]]) * K["DEG_PER_COUNT"] > K["GAIT_MAX_JUMP_DEG"]:
                return self.abort(f"{n} goal jumped {abs(cnt - c.cmd[j['id']]) * K['DEG_PER_COUNT']:.1f} deg")
            c.cmd[j["id"]] = c.target[j["id"]] = cnt
            st = c.state.get(j["id"], {})
            row[f"{n}_ctrl_goal_deg"] = round(g, 3)
            row[f"{n}_goal_sent_deg"] = round(v, 3)
            row[f"{n}_meas_deg"] = round(c.to_deg(j, st["pos"]), 3) if st.get("ok") else None
            row[f"{n}_temp_C"] = st.get("temp")
            row[f"{n}_current_unverified"] = st.get("current_unverified")
            row[f"{n}_voltage_V"] = st.get("voltage")
        R["sent"] = [round(c.to_deg(c.joint_by_name(n), c.cmd[c.joint_by_name(n)["id"]]), 2) for n in ORDER]
        G = R["guard"]
        lg = c._lean_now()
        sh = self._share(ctrl, R["gait_t"])
        R["share"] = [round(float(sh[0]), 2), round(float(sh[1]), 2)]
        row.update({
            "lean_filt_deg": round(lean, 4), "lean_acc_deg": round(ls[0], 4), "side_deg": round(ls[1], 4),
            "lean_deg": None if lg is None else round(lg, 4), "rate_dps": round(rate, 4),
            "u_deg": round(ctrl.u, 4), "L_fb_share": round(float(sh[0]), 3), "R_fb_share": round(float(sh[1]), 3),
            "L_u_applied_deg": round(ctrl.u * float(sh[0]), 4), "R_u_applied_deg": round(ctrl.u * float(sh[1]), 4),
            "I_deg": round(ctrl.I, 4), "lean_lp_deg": None if ctrl.lp is None else round(ctrl.lp, 4),
            "guard_paused": int(G["paused"]), "lean_change_deg": None if G.get("dl") is None else round(G["dl"], 3),
            "imu_tilt_change_deg": None if tilt is None else round(tilt, 3),
            "L_stall_hold_deg": round(R["stall"]["L"]["hold"], 3), "R_stall_hold_deg": round(R["stall"]["R"]["hold"], 3),
            "dt_s": round(dt_, 4), "rate_k": round(R.get("rate_k", 1.0), 4)})
        for k3, a in enumerate("xyz"):
            row[f"imu_acc_{a}_g"] = round(d["acc_g"][k3], 5)
            row[f"imu_acc_raw_{a}_g"] = round(d["acc_raw_g"][k3], 5) if d.get("acc_raw_g") else None
            row[f"imu_gyr_{a}_dps"] = round(d["gyr_corr_dps"][k3], 4)
        for sd, (ih, ik, ia) in (("L", (0, 1, 2)), ("R", (3, 4, 5))):
            row[f"{sd}_foot_world_pitch_deg"] = round(-lean + enc[ih] - enc[ik] + enc[ia], 3)
        R["rows"].append(row)

    @staticmethod
    def _share(ctrl, t: float):
        """Per-foot share of u (L, R) at gait time t: version 2's `share` table, (1, 1) for version 1."""
        sh = getattr(ctrl, "share", None)
        if sh is None:
            return (1.0, 1.0)
        k, s = ctrl.where(t)
        return sh[k, int(round(s * (ctrl.tab.shape[1] - 1)))]

    @staticmethod
    def _rate_k(S: dict, name: str, s: float) -> float:
        """Gait-time rate (1 = plan speed) of the slow-t options at stage progress s."""
        sm = lambda v: (lambda y: y * y * (3 - 2 * y))(max(0.0, min(1.0, v)))  # noqa: E731
        k = 1.0
        if S.get("slow_up") and name.endswith(" up"):
            a, b = SLOW_UP_WINDOW
            w = sm((s - a) / SLOW_RAMP) if b >= 1.0 else min(sm((s - a) / SLOW_RAMP), sm((b - s) / SLOW_RAMP))
            k *= 1.0 - (1.0 - 1.0 / SLOW_UP_FACTOR) * w
        if S.get("slow_slide") and name.endswith(" slide"):
            w = min(sm(s / SLOW_RAMP), sm((1.0 - s) / SLOW_RAMP))
            k *= 1.0 - (1.0 - 1.0 / SLOW_SLIDE_FACTOR) * w
        return k

    @staticmethod
    def _tilt(g0, a) -> float | None:
        na, n0 = math.sqrt(sum(v * v for v in a)), math.sqrt(sum(v * v for v in g0))
        if na < 0.3 or n0 < 0.3:
            return None
        cc = sum(x * y for x, y in zip(a, g0)) / (na * n0)
        return math.degrees(math.acos(max(-1.0, min(1.0, cc))))

    def _guard(self, R: dict, t0: float, dt_: float, stage: str | None) -> bool:
        """Slow-gait IMU guard on the low-passed lean_deg. Run phase: pause (t frozen) / resume / abort per stage.
        Hold phases: abort only, against the lean at the phase start. Returns False if aborted."""
        c, K = self.ctl, self.K
        G, A = R["guard"], c.slow["assist"]
        lean = c._lean_now()
        key = stage or R["phase"]
        if key != G["stage"]:
            G.update(stage=key, lean0=lean, trigger=A.get("guard_deg", 3.0), hist=[], paused=False, calm_s=0.0)
        if G["lean0"] is None:
            G["lean0"] = lean
        dl = None if lean is None or G["lean0"] is None else lean - G["lean0"]
        G["dl"] = dl
        if dl is not None:
            G["max_abs"][key] = round(max(G["max_abs"].get(key, 0.0), abs(dl)), 3)
        if not A.get("guard") or dl is None:
            return True
        if abs(dl) > K["GUARD_ABORT_DEG"]:
            self.abort(f"IMU guard: lean change {dl:+.1f} deg (> {K['GUARD_ABORT_DEG']:g}) in {key}")
            return False
        if stage is None:
            return True
        H = G["hist"]
        H.append((t0, lean))
        while len(H) > 2 and H[1][0] <= t0 - K["GUARD_RATE_WINDOW_S"]:
            H.pop(0)
        lr = ((H[-1][1] - H[0][1]) / (H[-1][0] - H[0][0])
              if len(H) >= 2 and H[-1][0] - H[0][0] >= 0.8 * K["GUARD_RATE_WINDOW_S"] else None)
        if G["paused"]:
            G["paused_s"] += dt_
            G["calm_s"] = G["calm_s"] + dt_ if lr is not None and abs(lr) < K["GUARD_STEADY_DPS"] else 0.0
            if G["calm_s"] >= K["GUARD_STEADY_S"]:
                G["paused"] = False
                G["trigger"] = max(G["trigger"], abs(dl) + K["GUARD_RETRIGGER_DEG"])
                c.log(f"v21 guard: lean settled at {dl:+.1f} deg, {stage} resumes (next pause beyond {G['trigger']:.1f} deg)")
            elif t0 - G["pause_t"] > K["GUARD_MAX_PAUSE_S"]:
                self.abort(f"IMU guard: lean still changing after {K['GUARD_MAX_PAUSE_S']:g} s paused ({dl:+.1f} deg)")
                return False
        elif abs(dl) > G["trigger"]:
            G.update(paused=True, pause_t=t0, calm_s=0.0, trigger=abs(dl) + K["GUARD_RETRIGGER_DEG"])
            G["events"].append({"stage": stage, "gait_t": round(R["gait_t"], 2), "t_s": round(t0 - R["t0"], 2),
                                "lean_change_deg": round(dl, 2)})
            c.log(f"v21 guard: {stage} paused at t {R['gait_t']:.1f} s, lean changed {dl:+.1f} deg (feedback keeps balancing)")
        return True

    def _stall(self, R: dict, sd: str, t0: float, dt_: float, want: float, meas: float) -> float:
        """Ankle stall guard (as the slow gait's): the goal ran >= 1 deg further away within 1 s while the ankle stood
        still (< 0.3 deg) at current >= 220 -> hold the goal at most 2 deg beyond the reading until it comes back."""
        K, S = self.K, R["stall"][sd]
        st = self.ctl.state.get(self.ctl.joint_by_name(f"{sd}_ankle_pitch")["id"], {})
        cu = st.get("current_unverified")
        cur = (int(cu) & 0x7FFF) if isinstance(cu, (int, float)) else None
        if S["ref_m"] is None or abs(meas - S["ref_m"]) > K["STALL_MOVE_DEG"] or R["guard"]["paused"]:
            S.update(ref_t=t0, ref_m=meas, ref_g=want)
        e = want - meas
        if (not S["dir"] and R["phase"] == "run" and cur is not None and cur >= K["STALL_CURRENT"]
                and abs(e) > K["COMP_DEADBAND_DEG"] and t0 - S["ref_t"] >= K["STALL_WINDOW_S"]
                and (want - S["ref_g"]) * math.copysign(1.0, e) >= K["STALL_GOAL_MOVE_DEG"]):
            S["dir"], S["t"] = math.copysign(1.0, e), t0
            R["stall_events"].append({"stage": R["stage"], "gait_t": round(R["gait_t"], 2), "side": sd,
                                      "meas_deg": round(meas, 2), "err_deg": round(e, 2), "current": cur})
            self.ctl.log(f"v21: {sd} ankle stalled at {meas:+.1f} deg in {R['stage']} (current {cur}); goal held <= "
                         f"{K['STALL_HOLD_ERR_DEG']:g} deg beyond the reading")
        tgt = 0.0
        if S["dir"]:
            x = (meas + S["dir"] * K["STALL_HOLD_ERR_DEG"]) - want
            if x * S["dir"] < 0:
                tgt = x
        r = K["STALL_HOLD_IN_DPS"] if tgt else K["STALL_HOLD_OUT_DPS"]
        S["hold"] += max(-r * dt_, min(r * dt_, tgt - S["hold"]))
        if S["dir"] and not tgt and abs(S["hold"]) < 1e-3 and t0 - S["t"] > K["STALL_WINDOW_S"]:
            S["hold"], S["dir"] = 0.0, 0.0
        return S["hold"]

    # ---------- end and log ----------
    def _finish(self, outcome: str, held: bool) -> None:
        c, R = self.ctl, self.run
        self.run = None
        R["outcome"] = outcome
        cyc = sum(R["T"])
        at_ready = (R["gait_t"] > 0 and abs(R["gait_t"] / cyc - round(R["gait_t"] / cyc)) < 1e-6) or R["phase"] in ("blend", "hold") \
            or (R["phase"] == "end_hold" and R["gait_t"] == 0.0)
        if outcome.startswith("aborted"):
            c.slow.update(state="aborted (v21 controller)", pos=None)
        elif at_ready and R["slow_pos0"] == 0 and c.slow.get("plan"):
            # hand the ankle difference (feedback u + bias) to the slow gait as its carried assist offset: the next
            # path (e.g. Ready -> standing) fades it out over its first ASSIST_CARRY_S, as after a mix4 stage
            adj = c._assist_fresh()
            q0 = c.slow["plan"]["ready_L"]["samples"][-1]["q"]
            for sd in "LR":
                j = c.joint_by_name(f"{sd}_ankle_pitch")
                if c.cmd[j["id"]] is not None:
                    adj["last_off"][sd] = c.to_deg(j, c.cmd[j["id"]]) - q0[sd][2]
            c.slow.update(state="holding at the L-toe ready pose (after the v21 controller)", pos=0, adj=adj)
            c.log("v21 controller: at the L-toe ready pose; ankle offsets handed to the slow gait "
                  f"(L {adj['last_off']['L']:+.2f} / R {adj['last_off']['R']:+.2f} deg, faded out by the next move)")
        else:
            c.slow.update(state=f"v21 controller ended at {R['stage']} — not a ready pose: recover by hand, then stand test",
                          pos=None)
        self._save(R)
        c.log(f"v21 controller {outcome} at t {R['gait_t']:.1f} s ({R['stage']})"
              + (" (servos hold where they were)" if held else " (torque off)"))

    def _save(self, R: dict) -> None:
        rows = R["rows"]
        lab = R["S"].get("label") or ("fb" if R["S"]["feedback"] else "nofb")
        out = self.bench / "v21_ctrl" / f"{self.stamp()}_{lab}"
        out.mkdir(parents=True, exist_ok=True)
        if rows:
            keys = list(rows[0].keys())
            for r in rows:
                for k in r:
                    if k not in keys:
                        keys.append(k)
            with open(out / "move.csv", "w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=keys)
                w.writeheader()
                w.writerows(rows)

        def col(k, rs=rows):
            return [r[k] for r in rs if r.get(k) is not None]
        stages = []
        run_rows = [r for r in rows if r["phase"] == "run"]
        cur, seg = None, []
        for r in run_rows + [None]:
            key = None if r is None else r["stage"]
            if key != cur and seg:
                lf, lg, u = col("lean_filt_deg", seg), col("lean_deg", seg), col("u_deg", seg)
                stages.append({"stage": seg[0]["stage"], "gait_t0": seg[0]["gait_t"], "gait_t1": seg[-1]["gait_t"],
                               "wall_s": round(seg[-1]["t_s"] - seg[0]["t_s"], 2),
                               "lean_filt_p2p_deg": round(max(lf) - min(lf), 3) if lf else None,
                               "lean_deg_p2p": round(max(lg) - min(lg), 3) if lg else None,
                               "lean_change_deg": round(lg[-1] - lg[0], 3) if lg else None,
                               "u_range_deg": [round(min(u), 3), round(max(u), 3)] if u else None,
                               "guard_paused_s": round(sum(r_["dt_s"] for r_ in seg if r_["guard_paused"]), 2)})
                seg = []
            cur = key
            if r is not None:
                seg.append(r)
        per = {}
        for n in ORDER:
            e = [abs(r[f"{n}_meas_deg"] - r[f"{n}_goal_sent_deg"]) for r in rows if r.get(f"{n}_meas_deg") is not None]
            per[n] = {"max_abs_err_deg": round(max(e), 3) if e else None,
                      "max_temp_C": max(col(f"{n}_temp_C") or [None], key=lambda v: -1 if v is None else v)}
        ctrl = R["ctrl"]
        res = {"outcome": R["outcome"], "phase_at_end": R["phase"], "gait_t_reached_s": round(R["gait_t"], 3),
               "stages_requested": R["n"], "stages_completed": sum(1 for k in range(R["n"]) if R["gait_t"] >= sum(R["T"][i % 6] for i in range(k + 1)) - 1e-6),
               "stopped_at_s": R.get("stopped_at"), "wall_s": rows[-1]["t_s"] if rows else 0,
               "stages": stages, "joints": per,
               "guard": {"events": R["guard"]["events"], "paused_s": round(R["guard"]["paused_s"], 2),
                         "max_abs_lean_change_deg": R["guard"]["max_abs"]},
               "stall_events": R["stall_events"], "link_pauses": R["link_pauses"],
               "u_range_deg": (lambda u: [min(u), max(u)] if u else None)(col("u_deg")),
               "max_imu_tilt_change_deg": max(col("imu_tilt_change_deg") or [None], key=lambda v: -1 if v is None else v)}
        summ = {"date": R["date"], "controller": {
                    "source": "train/v21/handoff/slow_ctrl_8s (loaded read-only)",
                    "slow_ctrl_py_sha256_16": self._sha(V21_DIR / "slow_ctrl.py"),
                    "params_npz_sha256_16": self._sha(V21_DIR / "params.npz"),
                    "per_foot_share": getattr(ctrl, "share", None) is not None,
                    "kp": ctrl.kp, "kd": ctrl.kd, "ki": ctrl.ki, "lean_ref_deg": ctrl.ref, "u_max": ctrl.u_max,
                    "u_rate": ctrl.u_rate, "T_s": R["T"], "t0_pose_deg": dict(zip(ORDER, [round(v, 3) for v in R["pose0"]]))},
                "settings": R["S"], "blend_s": round(R["blend_T"], 2),
                "slow_t": {"up_window_s": SLOW_UP_WINDOW, "up_factor": SLOW_UP_FACTOR, "slide_factor": SLOW_SLIDE_FACTOR,
                           "ramp": SLOW_RAMP, "note": "gait time t runs 1/factor in the window; controller unchanged"},
                "conditions": {"supply": "2S LiPo -> buck 4.8 V (epoch C)", "link": "Wi-Fi UDP", "loop": "~50 Hz",
                               "assists": "all slow-gait assists OFF (this mode does not run them)",
                               "kept": "IMU guard (slow-gait guard settings), tilt abort, ankle stall guard, soft limits, "
                                       "jump check, temperature cut-off, missed-read abort",
                               "lean_fed": "LeanFilter(lean_side(calibrated acc), rate = -(gyr_corr . pitch_axis))",
                               "guard_lean": "lean_deg (acc low-pass, as the slow gait)",
                               "guard_settings": {k: self.ctl.slow["assist"].get(k) for k in ("guard", "guard_deg")}},
                "result": res}
        (out / "summary.json").write_text(json.dumps(summ, indent=2, default=float))
        res["path"] = self.rel(out)
        self.last = {k: res[k] for k in ("outcome", "gait_t_reached_s", "stages_completed", "wall_s", "path")} | {
            "guard_events": len(res["guard"]["events"]), "u_range_deg": res["u_range_deg"]}
        self.ctl.log(f"v21 controller log -> {res['path']}")

    # ---------- UI ----------
    def snapshot(self) -> dict:
        R = self.run
        cur = None
        if R:
            ctrl, G = R["ctrl"], R["guard"]
            f = lambda v, n=2: None if v is None else round(v, n)  # noqa: E731
            cur = {"phase": R["phase"], "stage": R["stage"], "s": f(R["s"], 3), "gait_t": f(R["gait_t"], 1),
                   "t_end": R["t_end"], "lean": f(R["lean"]), "lean_acc": f(R["lean_acc"]), "rate": f(R["rate"]),
                   "u": f(ctrl.u), "I": f(ctrl.I), "share": R.get("share"), "lean_ref": f(ctrl.ref), "paused": G["paused"],
                   "lean_change": f(G.get("dl")), "guard_events": len(G["events"]), "stall_events": len(R["stall_events"]),
                   "goal": None if R["goal"] is None else [round(v, 2) for v in R["goal"]], "sent": R["sent"],
                   "hold_left": (max(0.0, R["S"]["hold_s"] - (time.perf_counter() - R["t_phase"]))
                                 if R["phase"] == "hold" else None),
                   "feedback": R["S"]["feedback"], "link_down": R["link"] is not None,
                   "rate_k": round(R.get("rate_k", 1.0), 2)}
        return {"settings": self.settings, "limits": V21_LIMITS, "current": cur, "last": self.last,
                "available": self.load_error is None, "error": self.load_error, "dir": str(V21_DIR)}
