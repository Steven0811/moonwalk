"""Pure-numpy reference of the train/v18 8 s rule-based controller (no Isaac, no torch, no policy), for the real robot.

Exported by `train/v18/tools/run_gait.py --export` into ../data/. Same files and the same `Moonwalk.step()` call as
the v17 hand-off, so the robot-side tools run unchanged; what changed is inside `base_targets` (params.json
"mode": "shankloop") and that the policy is off (actor.npz holds zeros, the residual gate never opens).

One control step (100 Hz) at tick k, measured state in (q = servo ENCODER positions, pelvis_pitch = IMU):

    hip, knee   target = plan + Ie,   Ie += dt * k_enc * (plan - q)                    |Ie| <= enc_limit
                (servo dead-band compensation: the HD-1910 stops 0.5-1.5 deg short of its target)
    flat ankle  target = phi - (hip_plan - knee_plan) + S,
                S += dt * k_shank * w * ((pelvis_pitch + q_hip - q_knee) - (hip_plan - knee_plan))   |S| <= shank_limit
                (shank world pitch back to the plan; sees the ~2 deg ankle play the encoder cannot)
    toe ankle   target = phi - (q_hip - q_knee) + wl * sag_ff, then + (1 - w) * Ie_ankle with the same
                encoder-error integrator as hip / knee (if params "ankle_enc")
    w  = flat weight from the planned plantarflexion theta (1 below flat_on, 0 above flat_off)
    wl = load weight (0 below load_on, 1 above load_full), only after the start-up
    targets = clip(base, q_lo, q_hi)

SIGN of pelvis_pitch: rotation about +X (robot's right), nose up > 0 (HANDBACK: IMU lean back < 0 is nose up > 0,
check it on the robot before walking: tip the robot back by hand, pelvis_pitch must grow). A wrong sign turns the
shank loop into positive feedback (train/v10: tipped over in 0.9 s).

Joint order: L hip, L knee, L ankle, R hip, R knee, R ankle; radians; joint signs of cad/v7 robot.yaml
(hip + = leg forward, knee + = flexion, ankle + = dorsiflexion).

`python3 moonwalk_ref.py` replays the simulated run in ../data/reference_log.npz through this code and prints the
largest differences (the acceptance test for any port: base / targets must match to ~1e-4 rad; the simulation
computes in float32).
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

DATA = Path(__file__).resolve().parents[1] / "data"


class Moonwalk:
    def __init__(self, data: Path = DATA):
        self.p = json.loads((data / "params.json").read_text())
        t = np.load(data / "ref_table.npz")
        self.hk, self.phi, self.theta = t["hk_plan"], t["phi"], t["theta"]
        self.phase, self.startup = t["phase"], t["startup"].astype(bool)
        self.K = len(self.phase)
        a = np.load(data / "actor.npz")
        self.mean, self.std = a["obs_mean"], a["obs_std"]
        self.W = [a[f"W{i}"] for i in range(4)]
        self.b = [a[f"b{i}"] for i in range(4)]
        p = self.p
        self.dt, self.t_startup = p["dt"], p["t_startup"]
        self.K_PERIODIC = int(p.get("k_periodic", 800))
        self.scale = np.array(p["action_scale_rad"])
        self.lo, self.hi = np.array(p["q_lo_rad"]), np.array(p["q_hi_rad"])
        assert self.check_periodic() < 1e-9, "reference table is not periodic from k_periodic: re-export"
        self.reset()

    def reset(self):
        """State at the start of the gait (robot in the standing pose, params.json q_stand_rad)."""
        self.base = np.array(self.p["q_stand_rad"])
        self.act = np.zeros(6)
        self.I = np.zeros(2)                       # v17 flat-loop integrator (unused in shankloop)
        self.S = np.zeros(2)                       # v18 shank-pitch integrators, L, R
        self.Ie = np.zeros(6)                      # v18 encoder-error integrators per joint

    # the table is exactly periodic from k_periodic (v18: 2 s start-up + one 8 s cycle = tick 1000) with one cycle
    # = cycle_s / dt ticks (checked at load); past its end the tick wraps, so the robot can walk as long as it likes
    def idx(self, k: int) -> int:
        k = max(int(k), 0)
        if k < self.K:
            return k
        P = int(round(self.p["cycle_s"] / self.dt))
        return self.K_PERIODIC + (k - self.K_PERIODIC) % P

    def check_periodic(self) -> float:
        P = int(round(self.p["cycle_s"] / self.dt))
        k0 = self.K_PERIODIC
        return float(max(np.abs(self.hk[k0:-P] - self.hk[k0 + P:]).max(),
                         np.abs(self.phi[k0:-P] - self.phi[k0 + P:]).max(),
                         np.abs(self.theta[k0:-P] - self.theta[k0 + P:]).max()))

    # ---------------------------------------------------------------- rule-based base targets
    def base_targets(self, tick: int, q: np.ndarray, pelvis_pitch: float = 0.0) -> np.ndarray:
        p = self.p
        if p.get("mode") == "shankloop":
            return self._shankloop(tick, q, pelvis_pitch)
        k0 = self.idx(tick)                         # v17 flat_ground rule (kept for old exports)
        k = self.idx(tick + p["preview_ticks"]) if (p["preview_ticks"] and not self.startup[k0]) else k0
        hk, phi, th = self.hk[k], self.phi[k], self.theta[k]
        after = 0.0 if self.startup[k] else 1.0
        w = np.clip((p["flat_off_rad"] - th) / (p["flat_off_rad"] - p["flat_on_rad"]), 0.0, 1.0)
        wl = np.clip((th - p["load_on_rad"]) / (p["load_full_rad"] - p["load_on_rad"]), 0.0, 1.0) * after
        tgt = np.empty(6)
        for s in range(2):
            ih, ik, ia = 3 * s, 3 * s + 1, 3 * s + 2
            tgt[ih], tgt[ik] = hk[2 * s], hk[2 * s + 1]
            hk_m = q[ih] - q[ik]
            err = phi[s] - (pelvis_pitch + hk_m + q[ia])
            self.I[s] = np.clip(self.I[s] + self.dt * p["ki"] * w[s] * err, -p["i_limit_rad"], p["i_limit_rad"])
            tgt[ia] = phi[s] - p["psi_w"] * w[s] * pelvis_pitch - hk_m + w[s] * self.I[s] + wl[s] * p["sag_ff_rad"]
        return tgt

    def _shankloop(self, tick: int, q: np.ndarray, psi: float) -> np.ndarray:
        p, dt = self.p, self.dt
        k = self.idx(tick)
        hk, phi, th = self.hk[k], self.phi[k], self.theta[k]
        after = tick * dt >= self.t_startup
        elim, slim = p["enc_limit_rad"], p["shank_limit_rad"]
        tgt = np.empty(6)
        for s in range(2):
            ih, ik, ia = 3 * s, 3 * s + 1, 3 * s + 2
            qh, qk = hk[2 * s], hk[2 * s + 1]
            for j, qp in ((ih, qh), (ik, qk)):
                self.Ie[j] = np.clip(self.Ie[j] + dt * p["k_enc"] * (qp - q[j]), -elim, elim)
                tgt[j] = qp + self.Ie[j]
            w = float(np.clip((p["flat_off_rad"] - th[s]) / (p["flat_off_rad"] - p["flat_on_rad"]), 0.0, 1.0))
            hk_plan, hk_m = qh - qk, q[ih] - q[ik]
            if w > 0:
                self.S[s] = np.clip(self.S[s] + dt * p["k_shank"] * w * ((psi + hk_m) - hk_plan), -slim, slim)
            tgt[ia] = phi[s] - (w * hk_plan + (1.0 - w) * hk_m) + w * self.S[s]
            if p["sag_ff_rad"] and after:
                wl = float(np.clip((th[s] - p["load_on_rad"]) / (p["load_full_rad"] - p["load_on_rad"]), 0.0, 1.0))
                tgt[ia] += wl * p["sag_ff_rad"]
            if p.get("ankle_enc") and w < 1.0:
                self.Ie[ia] = np.clip(self.Ie[ia] + dt * p["k_enc"] * (1.0 - w) * (tgt[ia] - q[ia]), -elim, elim)
                tgt[ia] += (1.0 - w) * self.Ie[ia]
        return tgt

    # ---------------------------------------------------------------- policy (off in v18: zero weights, gate shut)
    def observation(self, tick: int, q, qd, grav_body, angvel_body) -> np.ndarray:
        ph = 2 * np.pi * self.phase[self.idx(tick)]
        st = np.clip(tick * self.dt / self.t_startup, 0.0, 1.0)
        integ = self.S if self.p.get("mode") == "shankloop" else self.I
        return np.concatenate([[np.sin(ph), np.cos(ph), st], q, 0.1 * np.asarray(qd), self.base, self.act,
                               grav_body, angvel_body, integ / np.deg2rad(3.0)])

    def actor(self, obs: np.ndarray) -> np.ndarray:
        x = (obs - self.mean) / (self.std + 0.01)
        for i in range(4):
            x = self.W[i] @ x + self.b[i]
            if i < 3:
                x = np.where(x > 0, x, np.expm1(np.minimum(x, 0.0)))   # ELU
        return x

    def gate(self, tick: int) -> float:
        g0, g1 = self.p["gate_s"]
        return float(np.clip((tick * self.dt - g0) / (g1 - g0), 0.0, 1.0))

    def step(self, tick: int, q, qd, grav_body, angvel_body, pelvis_pitch: float = 0.0):
        """One 100 Hz step: measured state in, servo targets out (rad). Returns (targets, info)."""
        obs = self.observation(tick, q, qd, grav_body, angvel_body)
        raw = self.actor(obs)
        act = np.clip(raw, -1.0, 1.0)
        base = self.base_targets(tick, np.asarray(q), pelvis_pitch)
        tgt = np.clip(base + self.gate(tick) * self.scale * act, self.lo, self.hi)
        self.base, self.act = base, act
        return tgt, {"obs": obs, "act_raw": raw, "act": act, "base": base}


def replay_check(data: Path = DATA) -> dict:
    """Feed the simulated run's measured state through this code; compare with what the simulation computed."""
    log = np.load(data / "reference_log.npz")
    m = Moonwalk(data)
    worst = {"base": 0.0, "targets": 0.0}
    if "obs" in log.files:
        worst.update(obs=0.0, act_raw=0.0)
    for i in range(len(log["tick"])):
        tgt, info = m.step(int(log["tick"][i]), log["q"][i], log["qd"][i], log["grav"][i], log["angvel"][i],
                           float(log["pitch"][i]))
        if "obs" in log.files:
            worst["obs"] = max(worst["obs"], float(np.abs(info["obs"] - log["obs"][i]).max()))
            worst["act_raw"] = max(worst["act_raw"], float(np.abs(info["act_raw"] - log["act_raw"][i]).max()))
        worst["base"] = max(worst["base"], float(np.abs(info["base"] - log["base"][i]).max()))
        worst["targets"] = max(worst["targets"], float(np.abs(tgt - log["targets"][i]).max()))
    return worst


if __name__ == "__main__":
    w = replay_check()
    print("max |numpy - simulation| over the whole reference run:")
    for k, v in w.items():
        print(f"  {k:8s} {v:.2e}" + ("" if k in ("obs", "act_raw") else f"  ({np.rad2deg(v):.2e} deg)"))
