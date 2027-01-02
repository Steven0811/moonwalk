"""v5 RL: the rule-based gait reference precomputed per control tick, so every environment can run its own clock.

GaitFSM.reference(t) is the same function of time for every environment, but environments reset at different
times during training. The table holds, for ticks k = 0 .. K-1 (t = k * 0.01 s, start-up included):

    hk_plan  (K, 4)  planned hip, knee of L then R (rad)          = fsm.ik(fsm.reference(t))
    phi      (K, 2)  desired foot world pitch L, R (rad)
    theta    (K, 2)  desired plantarflexion L, R (rad)
    tc       (K,)    cycle clock (s), NaN during start-up
    support  (K,)    0 = left is the toe support (leg A), 1 = right
    startup  (K,)    True during the 2 s start-up
    vy       (K, 2)  v14: planned world fore-aft speed of the L, R foot (mm per s of cycle clock; 0 in the start-up)

Built once on the CPU from the same GaitFSM the rule-based tools use, so tick k of the table equals
GaitFSM.reference(k * 0.01) exactly.
"""
from __future__ import annotations

import math

import numpy as np
import torch

from .gait_fsm import GaitFSM


class RefTable:
    def __init__(self, fsm: GaitFSM, seconds: float, device, dt: float = 0.01):
        K = int(math.ceil(seconds / dt)) + 1
        hk, phi, th, tc, sup, st = (np.zeros((K, 4)), np.zeros((K, 2)), np.zeros((K, 2)), np.full(K, np.nan),
                                    np.zeros(K, dtype=np.int64), np.zeros(K, dtype=bool))
        vy = np.zeros((K, 2))
        for k in range(K):
            ref, info = fsm.reference(k * dt)
            plan = fsm.ik(ref)
            hk[k] = [plan["L"][0], plan["L"][1], plan["R"][0], plan["R"][1]]
            phi[k] = [ref["L"][2], ref["R"][2]]
            th[k] = [info["theta_L"], info["theta_R"]]
            tc[k] = np.nan if info["tc"] is None else info["tc"]
            sup[k] = 0 if info["support"] == "L" else 1
            st[k] = info["startup"]
            v = info.get("vy_plan", {"L": 0.0, "R": 0.0})
            vy[k] = [v["L"], v["R"]]
        f = lambda a, dt_=torch.float32: torch.as_tensor(a, dtype=dt_, device=device)
        self.K, self.dt, self.T, self.t_startup = K, dt, fsm.T, fsm.t_startup
        self.hk_plan, self.phi, self.theta = f(hk), f(phi), f(th)
        self.vy = f(vy)
        self.tc = f(np.nan_to_num(tc, nan=0.0))
        self.support, self.startup = f(sup, torch.long), f(st, torch.bool)
        # v6: planned cycle-clock speed d tc / dt (0 during start-up, < 1 during the ease-in, 1 after)
        spd = np.where(st, 0.0, np.gradient(np.nan_to_num(tc, nan=0.0), dt))
        spd[~st] = np.clip(spd[~st], 0.0, 1.0)
        self.clock_speed = f(spd)
        # gait phase on the cycle clock (0..1); 0 during start-up
        self.phase = torch.where(self.startup, torch.zeros_like(self.tc), torch.remainder(self.tc / self.T, 1.0))

    def idx(self, tick: torch.Tensor) -> torch.Tensor:
        return tick.clamp(0, self.K - 1)
