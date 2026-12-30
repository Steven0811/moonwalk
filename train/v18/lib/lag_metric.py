"""v18: effective lag between a joint target series and the measured (or simulated) joint angle.

Definition (firmware/HANDBACK.md §3.12): the shift of the target that best fits the measured angle, rms minimised
over whole 10 ms loops, refined with a parabola through the three rms values around the minimum.

    rms(s) = rms_k( q[k] - target[k - s] ),  k over the steady part (gait time >= t_steady)

Both series are on the same 100 Hz ticks; q[k] is the angle read in loop k (real: read at the start of loop k,
target[k] written at its end; sim reference_log: q after the control step that applied target[k]). Pure numpy.
"""
from __future__ import annotations

import numpy as np


def effective_lag(target: np.ndarray, q: np.ndarray, steady: np.ndarray, dt: float = 0.01, max_shift: int = 15):
    """target, q: (T,) degrees; steady: (T,) bool. Returns (lag_s, rms_at_lag_deg, rms curve)."""
    idx = np.nonzero(steady)[0]
    idx = idx[idx >= max_shift]
    rms = np.array([np.sqrt(np.mean((q[idx] - target[idx - s]) ** 2)) for s in range(max_shift + 1)])
    s0 = int(np.argmin(rms))
    frac = 0.0
    if 0 < s0 < max_shift:
        a, b, c = rms[s0 - 1], rms[s0], rms[s0 + 1]
        den = a - 2 * b + c
        frac = 0.5 * (a - c) / den if den > 0 else 0.0
    # rms at the refined lag: linear interpolation of the shifted target
    s = s0 + frac
    lo = int(np.floor(s)); w = s - lo
    tgt = (1 - w) * target[idx - lo] + w * target[idx - lo - 1] if lo + 1 <= max_shift else target[idx - lo]
    r = float(np.sqrt(np.mean((q[idx] - tgt) ** 2)))
    return s * dt, r, rms


def lag_table(targets: np.ndarray, q: np.ndarray, steady: np.ndarray, names, dt=0.01):
    out = {}
    for j, n in enumerate(names):
        lag, r, _ = effective_lag(targets[:, j], q[:, j], steady, dt)
        out[n] = {"lag_ms": round(lag * 1000, 1), "rms_deg": round(r, 2)}
    return out
