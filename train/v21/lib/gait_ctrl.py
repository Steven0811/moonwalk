"""v21 slow-moonwalk controller, batched (torch). One row = one robot.

Plan: the feet of the 18 deg / 174 mm stage plan (step D); the pelvis track is mix4's plus an offset given at 3 nodes per
stage (s = 1/3, 2/3, 1; periodic, smoothstep between nodes). Ankle command as on the robot: phi(s) - (measured hip - knee)
+ offset. Offset = per-foot bias (given at the stage ends, linear in between) + lean feedback, the same on both ankles:
  e = lean_ref - lean;  u = clip(kp e - kd rate + ki int(e), +-u_max), rate-limited   (lean fwd > 0, dorsiflexion > 0)
lean = IMU lean, low-passed (0.1 s) like on the robot. Runs at 50 Hz. Everything here is table look-up and arithmetic, so the
robot side can run it with numpy.
"""
import math
import sys

import numpy as np
import torch

from .snapshot import VDIR

sys.path.insert(0, str(VDIR / "snapshot" / "fw" / "firmware" / "host"))
import ready_pose as rp  # noqa: E402
import slow_gait as sg  # noqa: E402

D2R = math.pi / 180
STAGES = list(sg.STAGE_NAMES)
NG = 101                                 # plan samples per stage
NODES = [f"y{k}_{n}" for k in range(6) for n in range(3)]
BIAS = [f"b{s}{k}" for s in "LR" for k in range(6)]
FB = ["kp", "kd", "ki", "lean_ref"]
ZN = {"zR_up": (1, 1), "zR_sl": (1, 2), "zL_up": (0, 4), "zL_sl": (0, 5)}   # toe foot lowered (mm) at the end of that stage: (foot, stage)
EXTRA = {"w_back": (1.0, -1.0, 1.0), **{k: (0.0, -1.0, 4.0) for k in ZN}, "w_backR": (1.0, -1.0, 1.0)}   # w_back: L is the rear foot, w_backR: R is         # optional parameters: default, low, high (older parameter files do not have them)
NAMES = NODES + BIAS + FB + list(EXTRA)


def base_table():
    """(6, NG) arrays: ankle y / z and foot pitch per side, pelvis y of mix4. World mm, floor z = 0."""
    P = sg.build_mixed_plan(D=40, theta=18, H=174, n=20, toe_on_axle="both", play_a=(0, 1, 2), play_b=(-2, -1, 0),
                            r_slide_play=(0, 1, 2), r_slide_blend_to=0.35)
    ss = np.linspace(0, 1, NG)
    foot = np.zeros((6, NG, 2, 3))
    pel = np.zeros((6, NG))
    for k, st in enumerate(P["stages"]):
        u = np.linspace(0, 1, len(st["samples"]))
        pel[k] = np.interp(ss, u, [o["pelvis_y_mm"] for o in st["samples"]])
        for c, sd in enumerate("LR"):
            y = np.interp(ss, [0, 1], [st["samples"][0]["feet"][sd][0], st["samples"][-1]["feet"][sd][0]])
            th = np.interp(ss, [0, 1], [st["samples"][0]["feet"][sd][1], st["samples"][-1]["feet"][sd][1]])
            for i in range(NG):
                (ay, az), af = rp.foot_place(float(th[i]), float(y[i]))
                foot[k, i, c] = ay, az, af
    return foot, pel


class GaitCtrl:
    def __init__(self, params, T_stage, device, H=174.0, u_max=3.0, u_rate=12.0, learn=None, lead=0.3):
        """params (N, len(NAMES)); T_stage (6,) s."""
        self.dev, self.N = device, len(params)
        foot, pel = base_table()
        t = lambda a: torch.tensor(np.asarray(a), dtype=torch.float32, device=device)
        self.foot, self.pel = t(foot), t(pel)
        p = t(params)
        self.y = p[:, :18]                                         # node values, node j at stage position (j + 1) / 3
        self.bias = p[:, 18:30].reshape(-1, 2, 6)                  # value at the END of stage k
        self.kp, self.kd, self.ki, self.ref = p[:, 30], p[:, 31], p[:, 32], p[:, 33]
        # share of the lean feedback that the foot with the rear contact gets (real runs 2027-01-02: once the L toe pad bears behind
        # the R wheel, toe down on L turns the body FORWARD, so w_back = 1 is positive feedback there). Contact = front wheel, or pad
        # past 10 deg toe down; full effect when the contacts are > 8 mm apart, none below 2 mm.
        self.wb = p[:, [34, 39]]
        self.zoff = torch.zeros(self.N, 2, 6, device=device)
        for j, (c, k) in enumerate(ZN.values()):
            self.zoff[:, c, k] = p[:, 35 + j]
        yc = self.foot[..., 0] + torch.where(self.foot[..., 2] < -10.0, 28.0, 8.0)
        d = yc[..., 0] - yc[..., 1]                                # L contact ahead of R contact, mm
        r = lambda x: ((x - 2.0) / 6.0).clamp(0, 1)
        self.back = torch.stack([r(-d), r(d)], -1)                 # (6, NG, 2): how much L / R is the rear foot
        self.H, self.u_max, self.u_rate = H, u_max, u_rate
        self.T = list(map(float, T_stage))
        self.I = torch.zeros(self.N, device=device)
        self.u = torch.zeros(self.N, device=device)
        self.lp = None
        self.L1, self.L2 = rp.THIGH, rp.SHANK
        # cycle-to-cycle learning (off unless learn is given, one gain per row): a feed-forward ankle offset per 1/12 stage,
        # corrected after every cycle by gain x the smoothed lean error seen `lead` s later
        self.learn = None if learn is None else t(learn)
        self.nb = 72
        self.ff = torch.zeros(self.nb, self.N, device=device)
        self.es, self.en = torch.zeros(self.nb, self.N, device=device), torch.zeros(self.nb, device=device)
        self.lead, self.cyc = lead, 0

    def duration(self):
        return sum(self.T)

    def where(self, t):
        t = t % self.duration()
        k = 0
        while t >= self.T[k] and k < 5:
            t -= self.T[k]
            k += 1
        x = min(1.0, t / self.T[k])
        return k, x * x * x * (10 - 15 * x + 6 * x * x)

    def plan(self, k, s):
        """hip, knee (N, 2) and phi (2,) in deg."""
        i = min(int(s * (NG - 1)), NG - 2)
        w = s * (NG - 1) - i
        f = self.foot[k, i] * (1 - w) + self.foot[k, i + 1] * w
        n = (3 * k + 3 * s)
        j = min(int(n), 17)
        v = n - j
        v = v * v * (3 - 2 * v)
        py = self.pel[k, i] * (1 - w) + self.pel[k, i + 1] * w + self.y[:, (j - 1) % 18] * (1 - v) + self.y[:, j] * v
        zo = self.zoff[:, :, (k - 1) % 6] * (1 - s) + self.zoff[:, :, k] * s
        dy, dz = f[:, 0][None] - py[:, None], f[:, 1][None] - self.H - zo
        c = ((dy * dy + dz * dz - self.L1 ** 2 - self.L2 ** 2) / (2 * self.L1 * self.L2)).clamp(-1, 1)
        kn = torch.acos(c)
        h = torch.atan2(dy, -dz) + torch.atan2(self.L2 * torch.sin(kn), self.L1 + self.L2 * torch.cos(kn))
        return h / D2R, kn / D2R, f[:, 2]

    def _learn(self, t, e):
        """Feed-forward (N,) at gait time t; collects e and updates the table when a new cycle starts."""
        Tc = self.duration()
        edges = np.cumsum([0.0] + self.T)
        ph = lambda x: (lambda k: 12 * k + 12 * (x - edges[k]) / self.T[k])(min(5, int(np.searchsorted(edges, x, "right")) - 1))
        if int(t // Tc) > self.cyc:
            self.cyc = int(t // Tc)
            m = self.es / self.en.clamp(min=1)[:, None]
            for _ in range(2):
                m = 0.25 * m.roll(1, 0) + 0.5 * m + 0.25 * m.roll(-1, 0)
            mid = [edges[j // 12] + (j % 12 + 0.5) / 12 * self.T[j // 12] for j in range(self.nb)]
            src = [int(ph((x + self.lead) % Tc)) % self.nb for x in mid]
            self.ff = (self.ff + self.learn[None] * m[src]).clamp(-2.5, 2.5)
            self.es.zero_(), self.en.zero_()
        x = ph(t % Tc)
        if t > 0:
            self.es[int(x) % self.nb] += e
            self.en[int(x) % self.nb] += 1
        x -= 0.5
        i = math.floor(x)
        return self.ff[i % self.nb] * (1 - x + i) + self.ff[(i + 1) % self.nb] * (x - i)

    def command(self, t, enc, lean, rate, dt=0.02, active=True):
        """enc (N, 6) deg (hip, knee, ankle L then R), lean deg, rate deg/s (forward > 0) -> targets (N, 6) deg."""
        k, s = self.where(t)
        h, kn, phi = self.plan(k, s)
        self.lp = lean.clone() if self.lp is None else self.lp + (lean - self.lp) * min(1.0, dt / 0.1)
        if active:
            e = self.ref - self.lp
            self.I = (self.I + self.ki * e * dt).clamp(-2.0, 2.0)
            u = (self.kp * e - self.kd * rate + self.I).clamp(-self.u_max, self.u_max)
            self.u = self.u + (u - self.u).clamp(-self.u_rate * dt, self.u_rate * dt)
        b = self.bias[:, :, (k - 1) % 6] * (1 - s) + self.bias[:, :, k] * s
        a = phi[None] - (enc[:, [0, 3]] - enc[:, [1, 4]]) + b + self.u[:, None] * (1 - (1 - self.wb) * self.back[k, int(round(s * (NG - 1)))][None])
        if self.learn is not None and active:
            a = a + self._learn(t, self.ref - self.lp)[:, None]
        a = a.clamp(-33.0, 28.0)
        return torch.stack([h[:, 0], kn[:, 0], a[:, 0], h[:, 1], kn[:, 1], a[:, 1]], 1), k, s
