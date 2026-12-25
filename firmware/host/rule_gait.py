"""Rule-based part of the train/v17 moonwalk controller in pure Python (no numpy), for the real robot.

Port of `Moonwalk.base_targets` in firmware/handoff/reference/moonwalk_ref.py, without the PPO residual policy.
Hip and knee follow the planned reference table; the ankle target is computed from the MEASURED hip and knee so the
foot keeps the planned pitch (phi). With params.json flat_ground (ki = 0, psi_w = 0) the integrator stays 0 and the
pelvis pitch has no effect, so no IMU is needed.

Joint order: L hip, L knee, L ankle, R hip, R knee, R ankle; radians; robot.yaml signs.

    python3 rule_gait.py     # acceptance test: feed the simulated run's measured q, compare with its base targets
"""

from __future__ import annotations

import array
import ast
import json
import math
import pathlib
import sys
import zipfile

DATA = pathlib.Path(__file__).resolve().parents[1] / "handoff" / "data"
JOINT_ORDER = ["L_hip_pitch", "L_knee_pitch", "L_ankle_pitch", "R_hip_pitch", "R_knee_pitch", "R_ankle_pitch"]


def load_npz(path: pathlib.Path) -> dict[str, tuple[tuple, list]]:
    """Minimal .npz reader for little-endian f4/f8/i8/b1, C order: {name: (shape, flat list)}."""
    out = {}
    codes = {"<f4": "f", "<f8": "d", "<i8": "q", "|b1": "B"}
    with zipfile.ZipFile(path) as z:
        for n in z.namelist():
            b = z.read(n)
            if b[:6] != b"\x93NUMPY":
                raise ValueError(f"{n}: not a .npy file")
            if b[6] == 1:
                hl, off = int.from_bytes(b[8:10], "little"), 10
            else:
                hl, off = int.from_bytes(b[8:12], "little"), 12
            hdr = ast.literal_eval(b[off:off + hl].decode("latin1"))
            if hdr["fortran_order"] or hdr["descr"] not in codes:
                raise ValueError(f"{n}: unsupported {hdr}")
            a = array.array(codes[hdr["descr"]])
            a.frombytes(b[off + hl:])
            if sys.byteorder != "little":
                a.byteswap()
            out[n.removesuffix(".npy")] = (tuple(hdr["shape"]), a.tolist())
    return out


def rows(entry: tuple[tuple, list]) -> list:
    shape, flat = entry
    if len(shape) == 1:
        return flat
    w = shape[1]
    return [flat[i * w:(i + 1) * w] for i in range(shape[0])]


def clip(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else hi if x > hi else x


class RuleGait:
    K_PERIODIC = 800  # table is exactly periodic from tick 800 with one cycle (200 ticks)

    def __init__(self, data: pathlib.Path = DATA):
        self.p = p = json.loads((data / "params.json").read_text())
        if p["joint_order"] != JOINT_ORDER:
            raise ValueError(f"unexpected joint order {p['joint_order']}")
        t = load_npz(data / "ref_table.npz")
        self.hk, self.phi, self.theta = rows(t["hk_plan"]), rows(t["phi"]), rows(t["theta"])
        self.phase, self.support = rows(t["phase"]), rows(t["support"])
        self.startup = [bool(v) for v in rows(t["startup"])]
        self.K = len(self.phase)
        self.dt = p["dt"]
        self.P = int(round(p["cycle_s"] / self.dt))
        self.lo, self.hi = p["q_lo_rad"], p["q_hi_rad"]
        self.q_stand = p["q_stand_rad"]
        self.I = [0.0, 0.0]

    def reset(self) -> None:
        self.I = [0.0, 0.0]

    def idx(self, k: int) -> int:
        k = max(int(k), 0)
        return k if k < self.K else self.K_PERIODIC + (k - self.K_PERIODIC) % self.P

    def base_targets(self, tick: int, q: list[float], pelvis_pitch: float = 0.0) -> list[float]:
        p = self.p
        k0 = self.idx(tick)
        k = self.idx(tick + p["preview_ticks"]) if (p["preview_ticks"] and not self.startup[k0]) else k0
        hk, phi, th = self.hk[k], self.phi[k], self.theta[k]
        after = 0.0 if self.startup[k] else 1.0
        tgt = [0.0] * 6
        for s in range(2):
            ih, ik, ia = 3 * s, 3 * s + 1, 3 * s + 2
            w = clip((p["flat_off_rad"] - th[s]) / (p["flat_off_rad"] - p["flat_on_rad"]), 0.0, 1.0)
            wl = clip((th[s] - p["load_on_rad"]) / (p["load_full_rad"] - p["load_on_rad"]), 0.0, 1.0) * after
            tgt[ih], tgt[ik] = hk[2 * s], hk[2 * s + 1]
            hk_m = q[ih] - q[ik]                          # MEASURED hip - knee
            err = phi[s] - (pelvis_pitch + hk_m + q[ia])
            self.I[s] = clip(self.I[s] + self.dt * p["ki"] * w * err, -p["i_limit_rad"], p["i_limit_rad"])
            tgt[ia] = phi[s] - p["psi_w"] * w * pelvis_pitch - hk_m + w * self.I[s] + wl * p["sag_ff_rad"]
        return tgt

    def targets(self, tick: int, q: list[float], pelvis_pitch: float = 0.0) -> list[float]:
        """Rule-based targets clipped to the simulated joint ranges (params.json q_lo / q_hi), rad."""
        return [clip(v, lo, hi) for v, lo, hi in zip(self.base_targets(tick, q, pelvis_pitch), self.lo, self.hi)]

    def info(self, tick: int) -> dict:
        k = self.idx(tick)
        return {"phase": self.phase[k], "support": self.support[k], "startup": self.startup[k]}


def replay_check(data: pathlib.Path = DATA) -> float:
    """Max |this port - simulation| of the base targets over the simulated run (rad)."""
    log = load_npz(data / "reference_log.npz")
    ticks, q, pitch, base = rows(log["tick"]), rows(log["q"]), rows(log["pitch"]), rows(log["base"])
    g = RuleGait(data)
    worst = 0.0
    for i in range(len(ticks)):
        raw = g.base_targets(int(ticks[i]), q[i], float(pitch[i]))
        for a, b in zip(raw, base[i]):
            worst = max(worst, abs(a - b))
    return worst


if __name__ == "__main__":
    w = replay_check()
    print(f"max |port - simulation| of rule-based targets: {w:.2e} rad ({math.degrees(w):.2e} deg)")
    sys.exit(0 if w < 1e-4 else 1)
