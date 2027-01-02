"""v21: replay many real stages at once: one environment = one logged stage x one parameter set (Isaac Sim PhysX, 1 kHz,
100 Hz control, no harness). Each stage starts on its own from the logged pose, so one sim fall does not spoil later stages.

Parameters (dict per set): servo keys of lib/servo_grid.py, crr, batt_x/y/z (mm), and
  lean_zero  true lean = logged lean - lean_zero (deg): zero error of the IMU mount
  off_L / off_R  ankle encoder offset (deg): encoder = joint + offset
"""
import math
import sys
import time

import numpy as np
import torch
import warp as wp

from .controller import pelvis_pitch
from .env import MoonwalkEnv
from .env_cfg import ACTIVE_JOINTS, MoonwalkEnvCfg
from .servo_grid import apply_grid
from .snapshot import VDIR
from .stage_data import DT

sys.path.insert(0, str(VDIR / "snapshot" / "fw" / "firmware" / "host"))
import static_model as sm  # noqa: E402

D = math.pi / 180


def make_cfg(num_envs, latency_max=20):
    cfg = MoonwalkEnvCfg()
    cfg.scene.num_envs = num_envs
    cfg.scene.env_spacing = 1.0
    cfg.latency_ms = (0, latency_max)
    cfg.episode_length_s = 1e6
    cfg.wheel_crr = 0.02
    cfg.fall_tilt_deg = 1000.0
    cfg.fall_height = -1.0
    cfg.finalize()
    return cfg


def side_tilt(q):
    """Roll (deg) from root quaternions (x, y, z, w) like the robot's side_deg: negative = right side down."""
    x, y, z, w = q.unbind(-1)
    return torch.asin((2 * (x * z - y * w)).clamp(-1, 1)) / D


class BatchReplay:
    def __init__(self, cfg, stages, n_sets):
        self.env = env = MoonwalkEnv(cfg)
        env.reset()
        self.stages, self.n_sets = stages, n_sets
        self.N = len(stages) * n_sets
        assert self.N == env.num_envs
        self.T = max(s["n"] for s in stages)
        pad = lambda a: np.concatenate([a, np.repeat(a[-1:], self.T - len(a), 0)])
        self.cmd = torch.tensor(np.stack([pad(s["cmd"]) for s in stages], 1), dtype=torch.float32, device=env.device)
        view = env.robot.root_view
        self.com0 = wp.to_torch(view.get_coms()).clone()
        self.ib = env.robot.body_names.index("base_link")
        self.mb = float(wp.to_torch(view.get_masses())[0, self.ib])
        self.batt = env.robot_yaml["electronics"]["battery"]
        self.order = torch.tensor([env.servo.joint_names.index(j) for j in ACTIVE_JOINTS], device=env.device)
        self.fs = [env.feet.find_sensors(f"{s}_foot")[0][0] for s in ("L", "R")]
        self.ws = [[env.wheels.find_sensors(f"{s}_{k}")[0][0] for k in ("wheel", "rear_wheel")] for s in ("L", "R")]

    def start(self, sets):
        """Environments stage-major: env = i_stage * n_sets + i_set."""
        self.start_each([sets[k % self.n_sets] for k in range(self.N)])

    def start_each(self, grid):
        """grid: one parameter dict per environment; env k starts from self.stages[k // self.n_sets]."""
        env, r, dev, N = self.env, self.env.robot, self.env.device, self.N
        env.reset()
        apply_grid(env, grid)
        env.crr_env = torch.tensor([float(g.get("crr", 0.02)) for g in grid], device=dev)
        com = self.com0.clone()
        want = torch.tensor([[float(g.get(f"batt_{k}", self.batt["position"][i])) for i, k in enumerate("xyz")] for g in grid])
        com[:, self.ib, :3] += (want - torch.tensor(self.batt["position"])) * 1e-3 * (self.batt["mass"] * 1e-3) / self.mb
        r.root_view.set_coms(wp.from_torch(com.contiguous(), dtype=wp.float32),
                             wp.from_torch(torch.arange(N, dtype=torch.int32), dtype=wp.int32))
        off = np.zeros((N, 6))
        q, th, z, lean = np.zeros((N, 6)), np.zeros((N, 6)), np.zeros(N), np.zeros(N)
        for k, g in enumerate(grid):
            s = self.stages[k // self.n_sets]
            off[k, 2], off[k, 5] = g.get("off_L", 0.0), g.get("off_R", 0.0)
            off[k, 1], off[k, 4] = g.get("off_kL", 0.0), g.get("off_kR", 0.0)     # knee zero error ~ leg length error (0.4 mm/deg)
            lean[k] = s["lean0"] - g.get("lean_zero", 0.0)
            th[k] = s["meas0"] - off[k]
            q[k] = th[k]
            zs = []
            for c, (a, b) in enumerate(((0, "L"), (3, "R"))):
                if abs(s["fp"][0, c]) < 6.0:                                  # a flat foot is set flat on the floor
                    q[k, a + 2] = lean[k] - q[k, a] + q[k, a + 1]
                zs += [p[1] for p in sm.leg_fk(q[k, a], q[k, a + 1], q[k, a + 2], pitch=-lean[k])["pts"].values()]
            z[k] = -min(zs) * 1e-3 + 2e-4
        T = lambda a: torch.tensor(a, dtype=torch.float32, device=dev)
        ids = torch.arange(N, device=dev)
        jp = r.data.default_joint_pos.torch.clone()
        jp[:, env.active_ids] = T(q * D)
        pose = r.data.default_root_pose.torch.clone()
        pose[:, :3] = env.scene.env_origins
        pose[:, 2] += T(z)
        h = T(-lean * D / 2)
        pose[:, 3:7] = torch.stack([torch.sin(h), 0 * h, 0 * h, torch.cos(h)], 1)
        r.write_root_pose_to_sim_index(root_pose=pose, env_ids=ids)
        r.write_root_velocity_to_sim_index(root_velocity=torch.zeros(N, 6, device=dev), env_ids=ids)
        r.write_joint_position_to_sim_index(position=jp, env_ids=ids)
        r.write_joint_velocity_to_sim_index(velocity=torch.zeros_like(jp), env_ids=ids)
        env.clutch.reset(ids)
        sv = env.servo
        qq, tt = T(q * D), T(th * D)
        ph = sv.play_half[:, self.order]
        tt = torch.maximum(torch.minimum(tt, qq + ph), qq - ph)
        sv.theta_m[:, self.order] = tt
        sv._theta_prev[:, self.order] = tt
        sv._tau_f[:] = 0
        sv._z[:] = 0
        sv._state_ok[:] = True
        sv._filled[:] = False
        self.off = T(off * D)
        self.lean_zero = T(np.array([g.get("lean_zero", 0.0) for g in grid]))

    def run(self, sets, settle=1.0, forces=False):
        self.start(sets)
        env, sub = self.env, int(round(DT / 0.01))
        idx = torch.arange(len(self.stages), device=env.device).repeat_interleave(self.n_sets)
        L, E, F, RO, t0 = [], [], [], [], time.time()
        rz = torch.tensor([float(sets[k % self.n_sets].get("roll_zero", 0.0)) for k in range(self.N)], device=env.device)

        def sample():
            d = env.robot.data
            L.append((-pelvis_pitch(d.root_link_quat_w.torch) / D + self.lean_zero).clone())     # as the real IMU reads it
            RO.append((side_tilt(d.root_link_quat_w.torch) + rz).clone())
            E.append(((env.servo.encoder_pos[:, self.order] + self.off) / D).clone())
            if forces:
                fn, wn = env.feet.data.net_normal_forces_w.torch, env.wheels.data.net_normal_forces_w.torch
                F.append(torch.stack([fn[:, self.fs[0]].norm(dim=-1), fn[:, self.fs[1]].norm(dim=-1),
                                      *(wn[:, k].norm(dim=-1) for p in self.ws for k in p)], 1))
        for _ in range(int(round(settle / 0.01))):
            env.step(self.cmd[0][idx] * D - self.off)
        for i in range(self.T):
            sample()
            c = self.cmd[i][idx] * D - self.off
            for _ in range(sub):
                env.step(c)
        sh = (self.T, len(self.stages), self.n_sets)
        out = {"lean": torch.stack(L).cpu().numpy().reshape(sh), "enc": torch.stack(E).cpu().numpy().reshape(*sh, 6),
               "side": torch.stack(RO).cpu().numpy().reshape(sh), "wall": time.time() - t0}
        if forces:
            out["force"] = torch.stack(F).cpu().numpy().reshape(*sh, 6)   # N: L pad, R pad, L front, L rear, R front, R rear
        return out


def score(stages, out):
    """Per stage and set: cost and its parts (all deg)."""
    from .stage_data import snap
    S = out["lean"].shape[2]
    rows = []
    for i, s in enumerate(stages):
        n = s["n"]
        ln, e = out["lean"][:n, i], out["enc"][:n, i]
        fp = np.stack([-ln + e[..., 0] - e[..., 1] + e[..., 2], -ln + e[..., 3] - e[..., 4] + e[..., 5]], -1)
        clip = lambda x: np.clip(np.nan_to_num(x, nan=20.0), -10, 10)
        dl = clip((ln - ln[0]) - (s["lean"] - s["lean"][0])[:, None])
        df = clip(fp - s["fp"][:, None])
        fell = np.abs(ln - ln[0]).max(0) > 8.0
        real_fell = s["outcome"] != "done"
        sn, at = snap(ln)
        rs, ra = snap(s["lean"])
        rr = lambda x: np.sqrt((np.gradient(x, 0.02, axis=0) ** 2).mean(0))                  # lean rate rms: rocking in the slides
        rough, rough_real = np.clip(rr(ln), 0, 30), float(np.sqrt((s["rate"] ** 2).mean())) if "rate" in s else 0.0
        sd = np.full(S, 0.0)
        if "side" in s and "side" in out:
            lp = lambda x: np.stack([np.convolve(np.pad(c, 7, mode="edge"), np.ones(15) / 15, "valid") for c in np.atleast_2d(x.T)], 1)
            sd = np.sqrt((np.clip(lp(out["side"][:n, i]) - lp(s["side"]), -8, 8) ** 2).mean(0))
        rows.append({"side": sd, "rough": rough, "real_rough": np.full(S, rough_real), "dlean": np.sqrt((dl ** 2).mean(0)), "fp": np.sqrt((df ** 2).mean((0, 2))),
                     "lean0": np.abs(ln[0] - s["lean"][0]), "end": np.abs(clip((ln[-1] - s["lean"][-1]))), "fell": fell,
                     "real_fell": np.full(S, real_fell), "snap": sn, "snap_s": s["s"][np.clip(at, 0, n - 1)],
                     "real_snap": np.full(S, rs), "real_snap_s": np.full(S, s["s"][ra])})
    R = {k: np.stack([r[k] for r in rows]) for k in rows[0]}
    up = np.array(["up" in s["step"] for s in stages])
    R["cost"] = (R["dlean"] + 0.5 * R["fp"] + 0.25 * R["lean0"] + 0.25 * R["end"]
                 + 3.0 * (R["fell"] & ~R["real_fell"]) + 2.0 * (~R["fell"] & R["real_fell"])
                 + 0.5 * R["side"] + 0.1 * np.where(R["real_rough"] > 0, np.abs(R["rough"] - R["real_rough"]).clip(0, 10), 0.0)
                 + 0.3 * np.where(up[:, None], np.abs(R["snap"] - R["real_snap"]).clip(0, 6), 0.0))
    return R
