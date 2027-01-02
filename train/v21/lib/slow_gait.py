"""v18: the 8.0 s static moonwalk (plan/<name>.json from tools/plan_slow.py) with the GaitFSM interface, so the
rule-based controller (lib/controller.py), the reference table (lib/ref_table.py) and the tools run it unchanged.

Half cycle (T/2 = 4.0 s): rise (rear foot B rocks onto its toe) -> slide (front foot A, flat, rolls back 2D past B)
-> lower (B, now in front, lowers to flat) -> flat (both feet flat while the pelvis moves forward over the new
front foot). The next half swaps L / R and shifts by -D. Foot motion inside each stage
follows a minimum-jerk time law; the pelvis y follows the planned samples on the same stage parameter.
GaitFSM naming: 'support' = the toe-raised leg (B), 'slider' = the flat leg that rolls back (A).

Start-up (t < t_startup = 2.0 s): hold the gait.yaml standing pose 0.3 s, then move in 1.7 s (minimum jerk, every
channel) to the cycle start: both feet flat, L at y = 0, R at -D, pelvis at the plan's first sample, hip height H.
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .kinematics import Foot, Leg

VD = Path(__file__).resolve().parents[1]


def minjerk(u: float) -> float:
    u = min(1.0, max(0.0, u))
    return u ** 3 * (10 - 15 * u + 6 * u * u)


def soft_u(stage: str, lin: float, soft) -> float:
    """v18 optimisation: toe-angle stage parameter with a soft switch-over contact. soft = (switch_deg, delta_deg,
    toe_deg) or None. Rise (0 -> toe) and lower (toe -> 0) become two min-jerk segments that meet, at rest, delta deg
    before the switch-over angle (rise: sw - delta, lower: sw + delta), so the toe pad (rise) and the front wheels
    (lower) touch the floor at low ankle speed instead of near the profile's peak speed. Returns u in [0, 1] as
    used by _feet_half / stage_feet (rise: theta = toe * u, lower: theta = toe * (1 - u)); other stages minjerk."""
    if not soft or stage not in (soft[3] if len(soft) > 3 else ("rise", "lower")):
        return minjerk(lin)
    sw, dl, th = soft[:3]
    m = (sw - dl) / th if stage == "rise" else 1.0 - (sw + dl) / th
    m = min(0.95, max(0.05, m))
    lin = min(1.0, max(0.0, lin))
    if lin < m:
        return m * minjerk(lin / m)
    return m + (1.0 - m) * minjerk((lin - m) / (1.0 - m))


@dataclass
class _Key:
    name: str
    t: float


class SlowGait:
    def __init__(self, robot: dict, gait: dict, plan: str = "slow8", t_hold: float = 0.3, t_move: float = 1.7):
        g = robot["geometry"]
        self.foot = Foot.from_robot(robot, "wheel")
        self.leg = Leg(g["thigh"], g["shank"])
        self.plan = json.loads((VD / "plan" / f"{plan}.json").read_text())
        p = self.plan
        from .foot_variant import active as foot_active
        fa = (foot_active() or {}).get("name")
        if p.get("foot") != fa:       # v18 foot sweep: a plan is valid only for the foot it was planned on
            raise RuntimeError(f"plan {plan} was planned for foot {p.get('foot')!r}, but MOONWALK_FOOT gives {fa!r}")
        self.name = p["name"]
        self.D, self.H, self.toe = p["D_mm"], p["H_mm"], p["toe_deg"] * math.pi / 180
        self.stages = [(s, d) for s, d in p["stages"]]
        self.T = p["cycle_s"]
        self.s = 2 * self.D                       # step per cycle (mm), as GaitFSM.s
        self.dt_plan = p["sample_dt_s"]
        self.pel = np.array(p["pelvis_y"])        # samples every dt_plan s over the half cycle
        st = gait["standing"]
        self.H0, self.py0 = st["hip_height"]["wheel"], st["pelvis_y"]["wheel"]
        self.t_hold, self.t_move = t_hold, t_move
        self.t_startup = t_hold + t_move
        self.slide_lead = 0.0
        self.interp = "slow"
        acc, self.half = 0.0, []
        for s, d in self.stages:
            self.half.append(_Key(s, acc))
            acc += d
        self.startup = [_Key("stand", 0.0), _Key("move", t_hold), _Key("ready", self.t_startup)]
        self.pelvis_start = None
        sf = p.get("soft_switch")              # v18 optimisation: [switch_deg, delta_deg] or None (plan_slow --soft-switch)
        self.soft = (sf[0], sf[1], p["toe_deg"], tuple(p.get("soft_stages") or ("rise", "lower"))) if sf else None

    # ------------------------------------------------------------------ time
    ramp = 0.0     # v18 toe-gait search: cycle-clock ease-in after the start-up (s), the GaitFSM formula; 0 = off

    toe_boost = None   # v18 optimisation: (extra_deg, fade_tc[, h0]): support-foot toe angle + extra_deg * (1 - tc / fade_tc)
    # (clipped at 0) during the start-up halves, so the first toe stances sit further past the switch-over; with h0 the boost
    # is constant within a half, starts at half h0 and steps down by T/2 / fade_tc per half (the toe is 0 at each half's
    # start and end, so per-half steps are continuous); None = off
    flat_ramp = None   # v18 optimisation: (v0, n_flat, r0): clock rate v0 from the start (eased in from 0 over r0 s),
    # raised to 1 only inside the 'flat' stages (both feet flat, the widest support) over n_flat of them, so that
    # every rise / slide / lower runs at a constant clock rate; None = off (then `ramp` applies)

    def _flat_ramp_table(self):
        v0, n, r0 = self.flat_ramp
        acc, f0, f1 = 0.0, None, None
        for s_, d in self.stages:
            if s_ == "flat":
                f0, f1 = acc, acc + d
            acc += d
        Th, dt = self.T / 2, 1e-3
        tcs, tc, tp = [0.0], 0.0, 0.0
        while tp < 400.0:
            k, tau = divmod(tc, Th)
            fr = 0.0 if f0 is None else (1.0 if tau >= f1 else (minjerk((tau - f0) / (f1 - f0)) if tau >= f0 else 0.0))
            v = v0 + (1.0 - v0) * min(1.0, (k + fr) / max(n, 1e-9))
            ease = minjerk(tp / r0) if r0 > 0 else 1.0
            tc += dt * v * ease
            tp += dt
            tcs.append(tc)
        self._fr_tab = np.array(tcs)

    def cycle_time(self, time_s: float) -> float:
        tp = time_s - self.t_startup
        if self.flat_ramp is not None:
            if tp <= 0:
                return tp
            if getattr(self, "_fr_tab", None) is None:
                self._flat_ramp_table()
            tab = self._fr_tab
            x = tp / 1e-3
            i = int(x)
            if i + 1 >= len(tab):
                return float(tab[-1] + (x - len(tab) + 1) * 1e-3)
            return float(tab[i] + (x - i) * (tab[i + 1] - tab[i]))
        R = self.ramp
        if R > 0 and tp > 0:
            # rate rises 0 -> 1 over R; the clock then lags by R/2 (use R = 2 x half cycle to keep the half grid)
            tp = R * ((tp / R) ** 3 - 0.5 * (tp / R) ** 4) if tp < R else tp - 0.5 * R
        return tp

    def _stage(self, tau: float):
        acc = 0.0
        for i, (s, d) in enumerate(self.stages):
            if tau < acc + d or i == len(self.stages) - 1:
                return i, s, min(1.0, max(0.0, (tau - acc) / d))
            acc += d

    def _pelvis_half(self, tau: float) -> float:
        """planned pelvis y of the first half at half-cycle time tau (cubic Hermite between the samples, Catmull-Rom
        slopes; wraps into the neighbouring halves with the -D shift)."""
        x = tau / self.dt_plan
        N = len(self.pel)
        k = int(math.floor(x))
        w = x - k

        def P(i):
            if i < 0:
                return self.pel[i + N] + self.D
            if i >= N:
                return self.pel[i - N] - self.D
            return self.pel[i]
        p0, p1, p2, p3 = P(k - 1), P(k), P(k + 1), P(k + 2)
        m1, m2 = 0.5 * (p2 - p0), 0.5 * (p3 - p1)
        h00, h10, h01, h11 = 2 * w**3 - 3 * w**2 + 1, w**3 - 2 * w**2 + w, -2 * w**3 + 3 * w**2, w**3 - w**2
        return h00 * p1 + h10 * m1 + h01 * p2 + h11 * m2

    @staticmethod
    def _feet_half(stage: str, u: float, D: float, th: float):
        """(A, B) = ((y_flat, theta) of the front / sliding foot, of the rear / toe foot) in the half's frame."""
        if stage == "rise":
            return (0.0, 0.0), (-D, th * u)
        if stage == "slide":
            return (-2 * D * u, 0.0), (-D, th)
        if stage == "lower":
            return (-2 * D, 0.0), (-D, th * (1 - u))
        return (-2 * D, 0.0), (-D, 0.0)                     # flat (both feet flat, pelvis moves)

    def state(self, time_s: float):
        """World feet {side: (y_flat, theta)}, pelvis y, H, info."""
        if time_s < self.t_startup:
            v = minjerk((time_s - self.t_hold) / self.t_move) if time_s > self.t_hold else 0.0
            feet = {"L": (0.0, 0.0), "R": (-self.D * v, 0.0)}
            pel = self.py0 + (self.pel[0] - self.py0) * v
            H = self.H0 + (self.H - self.H0) * v
            return feet, pel, H, {"startup": True, "half": 0, "stage": "startup", "u": v, "tc": None,
                                  "A": "L", "B": "R"}
        tc = self.cycle_time(time_s)
        half = int(math.floor(tc / (self.T / 2)))
        tau = tc - half * self.T / 2
        i, stage, lin = self._stage(tau)
        u = minjerk(lin)
        A, B = ("L", "R") if half % 2 == 0 else ("R", "L")
        th = self.toe
        if self.toe_boost:
            tb = self.toe_boost
            if len(tb) > 2:    # per-half form: halves >= h0 get deg * (1 - (half - h0) * T/2 / fade), constant in a half
                k = half - int(tb[2])
                if k >= 0:
                    th += math.radians(tb[0]) * max(0.0, 1.0 - k * (self.T / 2) / tb[1])
            else:
                th += math.radians(tb[0]) * max(0.0, 1.0 - tc / tb[1])
        fa, fb = self._feet_half(stage, soft_u(stage, lin, self.soft), self.D, th)
        sh = -self.D * half
        feet = {A: (fa[0] + sh, fa[1]), B: (fb[0] + sh, fb[1])}
        pel = self._pelvis_half(tau) + sh
        return feet, pel, self.H, {"startup": False, "half": half, "stage": stage, "u": u, "tc": tc, "A": A, "B": B}

    def phase(self, time_s: float):
        f, p, H, info = self.state(time_s)
        tau = 0.0 if info["tc"] is None else info["tc"] - info["half"] * self.T / 2
        return info["half"], tau, None, info["startup"]

    # ------------------------------------------------------------------ GaitFSM interface
    def reference(self, time_s: float):
        feet, pel, H, info = self.state(time_s)
        out, theta = {}, {}
        for s, (y, th) in feet.items():
            (ay, az), pitch = self.foot.pose(y, th)
            out[s] = (ay - pel, az - H, pitch)
            theta[s] = th
        vy = {"L": 0.0, "R": 0.0}
        if not info["startup"]:
            for s in "LR":
                f2, _, _, _ = self.state(time_s + 1e-3)
                f1, _, _, _ = self.state(time_s - 1e-3)
                vy[s] = (f2[s][0] - f1[s][0]) / 2e-3
        sup, sli = info["B"], info["A"]
        return out, {"support": sup, "slider": sli, "phase": info["stage"], "startup": info["startup"],
                     "half": info["half"], "theta_A": theta[sup], "theta_B": theta[sli], "theta_L": theta["L"],
                     "theta_R": theta["R"], "tc": info["tc"], "sliding": info["stage"] == "slide",
                     "keyframes": [(k.name, k.t / (self.T / 2)) for k in self.half], "slide_lead_s": 0.0,
                     "vy_plan": vy, "pelvis_y": pel, "feet": feet, "H": H}

    def ik(self, ref: dict) -> dict:
        q = {}
        for side, (dy, dz, _) in ref.items():
            reach = math.hypot(dy, dz)
            if reach > 0.995 * (self.leg.L1 + self.leg.L2):
                raise ValueError(f"{side}: target out of reach ({reach:.1f} mm)")
            q[side] = self.leg.ik(dy, dz)
        return q
