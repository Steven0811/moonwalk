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

v6: reference preview (`preview_ticks`, as MoonwalkController's preview_s): after the start-up the reference (planned
hip/knee, desired foot pitch and plantarflexion) is read that many ticks ahead, so the commanded targets lead the plan
by the servo's latency + lag; the ankle correction still uses the joints measured now. The info dict also returns
`tgt_now`, the same targets from the reference at the current tick (no preview, integrator not stepped again): the
plan the joints should be on now, which tracking error is measured against. preview_ticks = 0 gives v5 exactly.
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
                 load_on_deg: float = 10.0, load_full_deg: float = 14.0, dt: float = 0.01, preview_ticks: int = 0,
                 flat_ground: bool = False):
        # v10 `flat_ground`: a flat foot stands on TWO axles (cad/v4), so the floor sets its pitch. The flat loop's
        # pelvis term and integrator then act through the ground as positive feedback (measured: r1 tipped over
        # backward in the start-up, pelvis pitch 1.4 -> 35° in 0.9 s, the ankles following it), as v1's 'full' mode did.
        # With flat_ground the flat foot's ankle uses the 'hipknee' rule (ankle = phi - (hip - knee) measured): the
        # ground-held foot then holds the pelvis pitch at the plan. v1-v9 feet (one axle) keep the loop.
        if flat_ground:
            ki = 0.0
        self.psi_w = 0.0 if flat_ground else 1.0
        self.tab, self.dt, self.ki = table, dt, ki
        self.preview = int(preview_ticks)
        self.on, self.off, self.ilim = flat_on_deg * D2R, flat_off_deg * D2R, i_limit_deg * D2R
        self.sag, self.lon, self.lfull = sag_ff_deg * D2R, load_on_deg * D2R, load_full_deg * D2R
        self.I = torch.zeros(num_envs, 2, device=device)          # flat-loop integrator, L, R

    def reset(self, env_ids):
        self.I[env_ids] = 0.0

    def step(self, tick: torch.Tensor, q: torch.Tensor, quat: torch.Tensor):
        """Base targets (N, 6) in ACTIVE_JOINTS order (L hip, knee, ankle, R hip, knee, ankle) for each env's own
        tick, from measured joints q (N, 6) and root quaternions (N, 4, x y z w)."""
        k0 = self.tab.idx(tick)
        after0 = ~self.tab.startup[k0]
        k = self.tab.idx(tick + self.preview * after0.long()) if self.preview else k0
        psi = pelvis_pitch(quat)
        tgt, w, wl, th = self._targets(k, q, psi, step_integrator=True)
        tgt_now = tgt if self.preview == 0 else self._targets(k0, q, psi, step_integrator=False)[0]
        return tgt, {"w": w, "wl": wl, "theta": th, "psi": psi, "tgt_now": tgt_now}

    def _targets(self, k, q, psi, step_integrator: bool):
        hk = self.tab.hk_plan[k]                                   # (N, 4)
        phi, th = self.tab.phi[k], self.tab.theta[k]               # (N, 2)
        after = ~self.tab.startup[k]
        tgt = torch.empty_like(q)
        w = ((self.off - th) / (self.off - self.on)).clamp(0.0, 1.0)
        wl = ((th - self.lon) / (self.lfull - self.lon)).clamp(0.0, 1.0) * after.unsqueeze(-1)
        for s in range(2):
            ih, ik, ia = 3 * s, 3 * s + 1, 3 * s + 2
            qh, qk = hk[:, 2 * s], hk[:, 2 * s + 1]
            tgt[:, ih], tgt[:, ik] = qh, qk
            hk_m = q[:, ih] - q[:, ik]
            if step_integrator:
                err = phi[:, s] - (psi + hk_m + q[:, ia])
                self.I[:, s] = (self.I[:, s] + self.dt * self.ki * w[:, s] * err).clamp(-self.ilim, self.ilim)
            tgt[:, ia] = phi[:, s] - self.psi_w * w[:, s] * psi - hk_m + w[:, s] * self.I[:, s] + wl[:, s] * self.sag
        return tgt, w, wl, th
