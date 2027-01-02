"""Slow moonwalk controller from train/v21, numpy only.

    c = SlowCtrl("slow_ctrl_<name>.npz"); c.reset()
    goal = c.step(t, enc, lean, gyro_rate, dt)     # every host loop (~50 Hz)

t: gait time in s from the L-toe ready pose (freeze it while the guard pauses or the link is down). enc: the six measured
joints (deg), order L hip, L knee, L ankle, R hip, R knee, R ankle. lean: LeanFilter output (forward > 0); a further 0.1 s
low-pass is inside. rate: d(lean)/dt from the gyro (deg/s, forward
> 0). dt: time since the last call (s). Returns the six goal angles (deg). Cycle: 1 L down, 2 R up, 3 L slide, 1 R down,
2 L up, 3 R slide, T[k] seconds each, quintic progress inside each stage.
This replaces the plan AND every ankle / hip assist of servo_ui.py (comp, hover, land, toe_press, ...); guard stays on.
"""
import numpy as np


class LeanFilter:
    """Pelvis lean from gyro + accelerometer (complementary, 1 s). lean_acc: accelerometer lean (deg, forward > 0, NOT
    low-passed); rate: forward lean rate (deg/s). MEASURED on the robot's logs: rate = -(gyr_corr . pitch_axis)."""

    def __init__(self, tc=1.0):
        self.tc, self.est = tc, None

    def step(self, lean_acc, rate, dt):
        if self.est is None:
            self.est = lean_acc
        self.est += rate * dt
        self.est += (lean_acc - self.est) * min(1.0, dt / self.tc)
        return self.est


class SlowCtrl:
    def __init__(self, path):
        d = np.load(path)
        self.tab, self.bias, self.T = d["table"], d["bias"], d["T"]
        self.kp, self.kd, self.ki, self.ref = (float(d[k]) for k in ("kp", "kd", "ki", "lean_ref"))
        self.u_max, self.u_rate = float(d["u_max"]), float(d["u_rate"])
        self.share = d["share"] if "share" in d.files else np.ones((*self.tab.shape[:2], 2))      # feedback share of L / R foot
        self.tau = 0.1
        self.reset()

    def reset(self):
        self.I = self.u = 0.0
        self.lp = None

    def where(self, t):
        t = t % self.T.sum()
        k = 0
        while t >= self.T[k] and k < 5:
            t -= self.T[k]
            k += 1
        x = min(1.0, t / self.T[k])
        return k, x ** 3 * (10 - 15 * x + 6 * x * x)

    def step(self, t, enc, lean, rate, dt):
        k, s = self.where(t)
        n = self.tab.shape[1] - 1
        i = min(int(s * n), n - 1)
        w = s * n - i
        hl, kl, hr, kr, pl, pr = self.tab[k, i] * (1 - w) + self.tab[k, i + 1] * w
        self.lp = lean if self.lp is None or self.tau <= 0 else self.lp + (lean - self.lp) * min(1.0, dt / self.tau)
        e = self.ref - self.lp
        self.I = float(np.clip(self.I + self.ki * e * dt, -2.0, 2.0))
        u = float(np.clip(self.kp * e - self.kd * rate + self.I, -self.u_max, self.u_max))
        self.u += float(np.clip(u - self.u, -self.u_rate * dt, self.u_rate * dt))
        b = self.bias[:, (k - 1) % 6] * (1 - s) + self.bias[:, k] * s
        m = self.share[k, int(round(s * n))]         # the foot with the rear contact gets its own share of u (can be < 0)
        al = pl - (enc[0] - enc[1]) + b[0] + self.u * m[0]
        ar = pr - (enc[3] - enc[4]) + b[1] + self.u * m[1]
        return np.array([hl, kl, np.clip(al, -33, 28), hr, kr, np.clip(ar, -33, 28)])
