"""Four-phase moonwalk state machine (train/CLAUDE.md "Gait") from snapshot/gait.yaml keyframes.

Half cycle (gait.yaml half_cycle.<variant>): leg A is the toe-raised support leg (stays), leg B slides back.
Second half: same keyframes with A and B swapped. Each keyframe gives the foot states (flat / switch / toe),
B's flat position relative to A (units of step_length) and the pelvis y relative to A; the feet roll without slipping
between states (kinematics.Foot.pose). Joint targets come from leg IK (the ankle in controller.py, hard rule 12).

Interpolation between keyframes (v2):
  'pchip'  (v2 default) every channel is expressed in WORLD coordinates per physical leg — flat position y_L, y_R,
           plantarflexion theta_L, theta_R, pelvis y — and interpolated with a monotone cubic (PCHIP, Fritsch–Carlson)
           through the keyframes of the neighbouring half cycles. The velocity is continuous everywhere and only
           drops to zero where a channel has a plateau or turns around, so the slider no longer stops at 'slide_mid'
           (v1 smoothstep stopped every channel at every keyframe). Monotone: no overshoot of the keyframe values, so
           foot states never pass beyond flat / toe. Exception: the plantarflexion of a foot comes to rest when it
           passes the switch angle, where its rolling pivot jumps from the axle to the pad edge (otherwise the ankle
           path has a kink: a velocity jump of ~100 deg/s per control step in the joint targets).
  'smooth' (v1) smoothstep per keyframe segment in the A/B frame; 'linear' (v1 option). Kept to reproduce v1 as a
           baseline with v2's tools.

Start-up (not in gait.yaml): from the standing pose (both feet 'switch' side by side for the wheel foot, flat for
PTFE) to the cycle's 'slide_mid' keyframe (feet side by side, A toe-raised, B flat) in 1.5 s after a 0.5 s hold.
In 'pchip' mode the cycle clock then ramps in over `ramp_s` (cycle time advances at a smoothstep-rising rate), so the
slider starts from rest instead of jumping to the 'slide_mid' velocity. Stated with every result.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from .kinematics import Foot, Leg

SIDES = ("L", "R")


@dataclass
class Key:
    t: float               # seconds from the start of the sequence
    A: str
    B: str
    By: float              # mm, B flat position relative to A
    py: float              # mm, pelvis y relative to A
    H: float               # mm, hip height
    name: str


def pchip_eval(xs: list[float], ys: list[float], x: float, stop_at: tuple = ()) -> float:
    """Monotone cubic Hermite (Fritsch–Carlson) through (xs, ys) evaluated at x (xs strictly increasing).
    Knots whose value is in `stop_at` get zero slope (the curve comes to rest there)."""
    n = len(xs)
    h = [xs[k + 1] - xs[k] for k in range(n - 1)]
    dl = [(ys[k + 1] - ys[k]) / h[k] for k in range(n - 1)]
    d = [0.0] * n
    for k in range(1, n - 1):
        if dl[k - 1] * dl[k] > 0:
            w1, w2 = 2 * h[k] + h[k - 1], h[k] + 2 * h[k - 1]
            d[k] = (w1 + w2) / (w1 / dl[k - 1] + w2 / dl[k])
        if any(abs(ys[k] - v) < 1e-12 for v in stop_at):
            d[k] = 0.0
    d[0], d[-1] = 0.0, 0.0             # ends are outside the evaluated window (neighbouring halves pad it)
    k = max(0, min(n - 2, next((i for i in range(n - 1) if x < xs[i + 1]), n - 2)))
    u = (x - xs[k]) / h[k]
    h00, h10, h01, h11 = 2 * u**3 - 3 * u**2 + 1, u**3 - 2 * u**2 + u, -2 * u**3 + 3 * u**2, u**3 - u**2
    return h00 * ys[k] + h10 * h[k] * d[k] + h01 * ys[k + 1] + h11 * h[k] * d[k + 1]


class GaitFSM:
    def __init__(self, robot: dict, gait: dict, variant: str, cycle_time: float | None = None,
                 startup: bool = True, interp: str = "pchip", ramp_s: float = 1.0,
                 timing: dict | None = None, slide_lead_s: float = 0.0, pelvis_start: float | None = None,
                 step_mm: float | None = None, plan_timing: str | None = None):
        g = robot["geometry"]
        assert interp in ("pchip", "smooth", "linear"), interp
        self.interp = interp
        self.smooth = interp == "smooth"
        self.foot = Foot.from_robot(robot, variant)
        self.leg = Leg(g["thigh"], g["shank"])
        self.variant = variant
        self.T = cycle_time or gait["cycle_time"]
        # v5: step length override (mm per cycle; gait.yaml = 40). Longer steps = faster backward travel at the same
        # cycle time, which is what keeps the pelvis velocity away from zero through the swap (see README).
        self.s = float(step_mm) if step_mm else gait["step_length"]
        self.H = gait["hip_height"][variant]
        kf = [dict(k) for k in gait["half_cycle"][variant]]
        if step_mm:
            # v8: hip height that goes with the step (lib/stepping.py). v11: the cad/v4 tempo plan of this step, cycle
            # and swap timing; a planned timing (plan_timing) also brings its own keyframes (times and foot states,
            # e.g. the toe-first swap), so no timing.py override is applied on top of it
            from .stepping import DEFAULT_TIMING, plan
            pl = plan(self.s, self.T, plan_timing or DEFAULT_TIMING)
            self.H = pl["H"]
            if plan_timing:
                assert not timing, "a planned timing carries its own keyframe times"
                kf = [dict(k) for k in pl["half_cycle"]]
        p0 = kf[0]["pelvis_y"]
        # v3: keyframe timing override (fractions of the half cycle). Positions, foot states and pelvis y are the
        # gait.yaml (phase-1) values; only WHEN each keyframe is reached changes. A keyframe set to None is dropped
        # (e.g. 'raise': the old support foot then goes switch -> flat while the new one goes switch -> toe).
        self.timing = dict(timing or {})
        if self.timing:
            assert interp == "pchip", "timing override is a v3 option of the pchip interpolation"
            for k in kf:
                v = self.timing.get(k["name"])
                if isinstance(v, (tuple, list)):            # (t, "no_pelvis"): keep the foot states, let the pelvis
                    k["t"], k["skip_pelvis"] = float(v[0]), v[1] == "no_pelvis"   # interpolate through this time
                elif v is not None:
                    k["t"] = float(v)
            kf = [k for k in kf if not (k["name"] in self.timing and self.timing[k["name"]] is None)]
            ts_ = [k["t"] for k in kf]
            assert all(a < b for a, b in zip(ts_[:-1], ts_[1:])) and ts_[-1] == 1.0, f"bad timing {ts_}"
        self.slide_lead = slide_lead_s
        # v4: constant-speed pelvis. pelvis_start = pelvis y (mm) relative to the support foot's flat position at
        # slide_start; the pelvis then moves back at step_length / cycle_time in world coordinates, never stopping
        # (gait.yaml's phase-1 pelvis keyframes are ignored). None = the gait.yaml keyframes (v3 behaviour).
        self.pelvis_start = pelvis_start
        # one half cycle in seconds
        self.half = [Key(k["t"] * self.T / 2, k["A"], k["B"], k["B_y"] * self.s,
                         k.get("pelvis_y", p0 - self.s / 2), self.H, k["name"]) for k in kf]
        self.skip_pelvis = {k["name"] for k in kf if k.get("skip_pelvis")}
        # Start-up: standing pose -> the cycle's 'slide_mid' keyframe (feet side by side, A toe-raised, B flat), whose
        # static margin phase 1 verified (v1 README decision 8).
        self.entry = [k for k in self.half if k.name == "slide_mid"][0]
        st = gait["standing"]
        stand_state = st["foot_state"][variant]
        Hs, pys = st["hip_height"][variant], st["pelvis_y"][variant]
        e = self.entry
        self.startup = [
            Key(0.0, stand_state, stand_state, 0.0, pys, Hs, "stand"),
            Key(0.5, stand_state, stand_state, 0.0, pys, Hs, "stand_hold"),
            Key(2.0, e.A, e.B, e.By, e.py if pelvis_start is None else pelvis_start - (self.s / 2) * e.t / (self.T / 2),
                e.H, "startup_to_slide_mid"),
        ] if startup else []
        self.t_startup = self.startup[-1].t if startup else 0.0
        self.t_entry_in_half = e.t
        self.ramp = ramp_s if (interp == "pchip" and startup) else 0.0

    # ------------------------------------------------------------------ clocks
    def cycle_time(self, time_s: float) -> float:
        """Cycle clock tc (s): 0 = slide_start of the first half (left leg = A). Start-up excluded."""
        tp = time_s - self.t_startup
        R = self.ramp
        if R > 0:
            tp = R * ((tp / R) ** 3 - 0.5 * (tp / R) ** 4) if tp < R else tp - 0.5 * R
        return tp + self.t_entry_in_half

    def phase(self, time_s: float):
        """(half index, time within the half, None, in start-up?)"""
        if time_s < self.t_startup:
            return 0, time_s, None, True
        tc = self.cycle_time(time_s)
        half = int(tc // (self.T / 2))
        return half, tc - half * (self.T / 2), None, False

    # ------------------------------------------------------------------ v1 interpolation (A/B frame)
    def _interp(self, keys: list[Key], t: float, smooth: bool):
        for a, b in zip(keys[:-1], keys[1:]):
            if a.t <= t <= b.t:
                u = 0.0 if b.t == a.t else (t - a.t) / (b.t - a.t)
                if smooth:
                    u = u * u * (3.0 - 2.0 * u)          # smoothstep: zero velocity at every keyframe
                th = lambda s1, s2: self.foot.theta(s1) + u * (self.foot.theta(s2) - self.foot.theta(s1))
                return (th(a.A, b.A), th(a.B, b.B), a.By + u * (b.By - a.By), a.py + u * (b.py - a.py),
                        a.H + u * (b.H - a.H), a.name)
        k = keys[-1]
        return self.foot.theta(k.A), self.foot.theta(k.B), k.By, k.py, k.H, k.name

    # ------------------------------------------------------------------ v2 interpolation (world frame, PCHIP)
    def _world_knots(self, half: int):
        """Keyframe knots of halves half-1 .. half+2 in world coordinates (mm, rad, s on the cycle clock)."""
        T2 = self.T / 2
        ts, yL, yR, thL, thR, pel, tyL, tyR, tp = [], [], [], [], [], [], [], [], []
        slide_keys = ("slide_start", "slide_acc", "slide_mid", "slide_dec", "slide_end")   # v13: + acc / dec
        for h in range(half - 1, half + 3):
            Ay = -(self.s / 2) * h                     # A's flat position: each half moves the support back s/2
            A_is_L = h % 2 == 0
            for k in self.half[:-1]:                   # the last keyframe = the next half's first, roles swapped
                By = Ay + k.By
                ts.append(h * T2 + k.t)
                # v3 slide lead: the slider's position knots of its slide come `slide_lead` s early, so the next slide
                # starts while that foot finishes going flat (overlap of the role swap with the slide)
                lead = self.slide_lead if k.name in slide_keys else 0.0
                tyL.append(h * T2 + k.t - (0.0 if A_is_L else lead))
                tyR.append(h * T2 + k.t - (lead if A_is_L else 0.0))
                yL.append(Ay if A_is_L else By)
                yR.append(By if A_is_L else Ay)
                thL.append(self.foot.theta(k.A if A_is_L else k.B))
                thR.append(self.foot.theta(k.B if A_is_L else k.A))
                if self.pelvis_start is not None:              # v4: on the straight line p0 - s * tc / T
                    pel.append(self.pelvis_start - (self.s / 2) * (h + k.t / T2))
                    tp.append(h * T2 + k.t)
                elif k.name not in self.skip_pelvis:
                    pel.append(Ay + k.py)
                    tp.append(h * T2 + k.t)
        return ts, yL, yR, thL, thR, pel, tyL, tyR, tp

    def reference(self, time_s: float):
        """Per side: (ankle dy, dz relative to the hip, mm; desired foot pitch, rad); plus info dict."""
        half, th, _, start = self.phase(time_s)
        support = "L" if half % 2 == 0 else "R"                     # leg A
        slider = "R" if support == "L" else "L"
        name = next((k.name for k in reversed(self.half) if k.t <= th + 1e-9), self.half[0].name)
        out, theta, vy_plan = {}, {}, {"L": 0.0, "R": 0.0}
        if start or self.interp != "pchip":
            keys = self.startup if start else self.half
            thA, thB, By, py, H, nm = self._interp(keys, th, self.smooth)
            name = nm
            for side, yflat, t_ in ((support, 0.0, thA), (slider, By, thB)):
                (ay, az), pitch = self.foot.pose(yflat, t_)
                out[side] = (ay - py, az - H, pitch)
                theta[side] = t_
            tc = None if start else self.cycle_time(time_s)
        else:
            tc = self.cycle_time(time_s)
            ts, yL, yR, thL, thR, pel, tyL, tyR, tp = self._world_knots(half)
            p = pchip_eval(tp, pel, tc)
            H = self.H
            for side, ys, thv, tys in (("L", yL, thL, tyL), ("R", yR, thR, tyR)):
                # the foot comes to rest at the switch angle: its rolling pivot changes there (axle -> pad edge),
                # so a non-zero plantarflexion rate would put a kink in the ankle path (velocity jump)
                t_ = max(0.0, pchip_eval(ts, thv, tc, stop_at=(self.foot.switch,)))
                (ay, az), pitch = self.foot.pose(pchip_eval(tys, ys, tc) - p, t_)
                out[side] = (ay, az - H, pitch)
                theta[side] = t_
                # v14: planned world fore-aft speed of the foot's flat position (mm per s of cycle clock)
                vy_plan[side] = (pchip_eval(tys, ys, tc + 1e-3) - pchip_eval(tys, ys, tc - 1e-3)) / 2e-3
            thA, thB, By, py = theta[support], theta[slider], None, None
        # v13: + slide_acc / slide_dec (trapezoidal slide keyframes of the S2T plans)
        sliding = (not start and name in ("slide_start", "slide_acc", "slide_mid", "slide_dec"))
        return out, {"support": support, "slider": slider, "phase": name, "startup": start, "half": half,
                     "theta_A": theta[support], "theta_B": theta[slider], "theta_L": theta["L"],
                     "theta_R": theta["R"], "tc": tc, "sliding": sliding,
                     "keyframes": [(k.name, k.t / (self.T / 2)) for k in self.half], "slide_lead_s": self.slide_lead,
                     "vy_plan": vy_plan}

    def ik(self, ref: dict) -> dict:
        """Planned hip and knee {side: (qh, qk)} for a reference() result."""
        q = {}
        for side, (dy, dz, _) in ref.items():
            reach = math.hypot(dy, dz)
            if reach > 0.995 * (self.leg.L1 + self.leg.L2):
                raise ValueError(f"{side}: target out of reach ({reach:.1f} mm)")
            q[side] = self.leg.ik(dy, dz)
        return q
