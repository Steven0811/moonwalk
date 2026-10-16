"""v5 RL: the rule-based controller (lib/controller.py, v5 defaults) vectorized over environments with a clock per
environment, read from a RefTable.

Same equations as MoonwalkController.step for ankle_mode 'flatloop', no feedback filters, no toe loop, no preview,
no ILC, no pitch damping (the v5 rule-based defaults):

    hip, knee  = planned IK
    ankle      = phi - w * psi - (hip_meas - knee_meas) + w * I + wl * sag_ff          (sag only after start-up)
    I         += dt * ki * w * (phi - (psi + hip_meas - knee_meas + ankle_meas)),  |I| <= i_limit

w = flat-loop weight (1 below `flat_on_deg` desired plantarflexion, 0 above `flat_off_deg`), wl = load weight of
the sag feedforward (0 at `load_on_deg`, 1 at `load_full_deg`). tools/play_rl.py --zero-policy runs this through
the RL environment; with the same latency it must reproduce tools/run_gait.py (hard rule 3, vectorized = single).
"""
from __future__ import annotations

import math

import torch

from .controller import pelvis_pitch
from .ref_table import RefTable

D2R = math.pi / 180.0


class VecController:
    def __init__(self, table: RefTable, num_envs: int, device, ki: float = 5.0, flat_on_deg: float = 1.0,
                 flat_off_deg: float = 4.0, i_limit_deg: float = 3.0, sag_ff_deg: float = -0.6,
                 load_on_deg: float = 10.0, load_full_deg: float = 14.0, dt: float = 0.01):
        self.tab, self.dt, self.ki = table, dt, ki
        self.on, self.off, self.ilim = flat_on_deg * D2R, flat_off_deg * D2R, i_limit_deg * D2R
        self.sag, self.lon, self.lfull = sag_ff_deg * D2R, load_on_deg * D2R, load_full_deg * D2R
        self.I = torch.zeros(num_envs, 2, device=device)          # flat-loop integrator, L, R

    def reset(self, env_ids):
        self.I[env_ids] = 0.0

    def step(self, tick: torch.Tensor, q: torch.Tensor, quat: torch.Tensor):
        """Base targets (N, 6) in ACTIVE_JOINTS order (L hip, knee, ankle, R hip, knee, ankle) for each env's own
        tick, from measured joints q (N, 6) and root quaternions (N, 4, x y z w)."""
        k = self.tab.idx(tick)
        hk = self.tab.hk_plan[k]                                   # (N, 4)
        phi, th = self.tab.phi[k], self.tab.theta[k]               # (N, 2)
        after = ~self.tab.startup[k]
        psi = pelvis_pitch(quat)
        tgt = torch.empty_like(q)
        w = ((self.off - th) / (self.off - self.on)).clamp(0.0, 1.0)
        wl = ((th - self.lon) / (self.lfull - self.lon)).clamp(0.0, 1.0) * after.unsqueeze(-1)
        for s in range(2):
            ih, ik, ia = 3 * s, 3 * s + 1, 3 * s + 2
            qh, qk = hk[:, 2 * s], hk[:, 2 * s + 1]
            tgt[:, ih], tgt[:, ik] = qh, qk
            hk_m = q[:, ih] - q[:, ik]
            err = phi[:, s] - (psi + hk_m + q[:, ia])
            self.I[:, s] = (self.I[:, s] + self.dt * self.ki * w[:, s] * err).clamp(-self.ilim, self.ilim)
            tgt[:, ia] = phi[:, s] - w[:, s] * psi - hk_m + w[:, s] * self.I[:, s] + wl[:, s] * self.sag
        return tgt, {"w": w, "wl": wl, "theta": th, "psi": psi}
