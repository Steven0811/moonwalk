"""v5 RL environment: residual policy on top of the v5 rule-based controller (wheel foot).

Action (6, in [-1, 1]): joint-target residual added to the rule-based targets,
    target = rule_based(state, own clock) + gate(t) * action_scale * action,   clipped to the joint ranges.
A zero action is exactly the v5 rule-based gait (O4n timing, constant-speed pelvis, sag feedforward -0.6 deg), so
training starts inside a statically stable moonwalk (hard rule 7) and needs no behaviour cloning (hard rules 9, 11).
gate ramps 0 -> 1 after the first half cycle (v6 default, = v5's final 3.9-4.9 s at a 4 s cycle), so the policy
cannot disturb the stand, the start-up or the first role swap.
v6: the cycle time is a config option (cycle_s); speed target, stall threshold, hold and gate follow from it.

Each environment has its own clock (RefTable tick) and a random hold of 0 .. one cycle in the standing pose before
its start-up, so the environments are spread over the whole gait cycle and one PPO batch does not see only one
instant of the cycle.

Observations
  policy (on-board signals only: joint encoders, IMU, the controller's own state):
      gait clock sin/cos, start-up progress (3) | joint pos (6) | joint vel (6) | rule-based targets (6) |
      previous action (6) | projected gravity (3) | body angular velocity (3) | flat-loop integrators (2)    = 35
  critic (privileged, simulation only): policy obs + pelvis world velocity (3) + filtered backward speed (1) +
      lateral offset, yaw (2) + foot / wheel normal forces (4) + static margins back/front/left/right (4) +
      servo latency, mean backlash (2)                                                                        = 51

Rewards: see `RewardCfg` (every term is logged per step under extras["log"]).
"""
from __future__ import annotations

import math

import numpy as np
import torch

from isaaclab.utils import configclass

from .env import MoonwalkEnv
from .env_cfg import ACTIVE_JOINTS, MoonwalkEnvCfg
from .gait_fsm import GaitFSM
from .contact import FootContacts
from .controller import pelvis_pitch
from .margin_vec import VecMargins, quat_rotate
from .ref_table import RefTable
from .snapshot import gait as load_gait, robot as load_robot
from .stepping import resolve
from .timing import preset
from .vec_controller import VecController

D2R = math.pi / 180.0


ZC_N, ZC_C = 17, 8          # v11b: centred ZMP window (control steps) and the evaluated step (index from the oldest)


def _centred_acc_kernel(dt: float) -> np.ndarray:
    """Weights w (ZC_N,) with acc[ZC_C] = sum_k w_k x_k for tools/zmp_margin.py's filter chain (5-sample moving average,
    central difference, moving average, central difference, moving average) away from the series ends."""
    ma = lambda x: np.convolve(x, np.ones(5) / 5, "same")
    w = np.zeros(ZC_N)
    for k in range(ZC_N):
        e = np.zeros(ZC_N + 20); e[k + 10] = 1.0
        w[k] = ma(np.gradient(ma(np.gradient(ma(e), dt)), dt))[ZC_C + 10]
    return w


@configclass
class RewardCfg:
    # v6: None = derived from the cycle (v_plan = step / cycle): target v_plan, sigma 0.8 v_plan, v_min 0.4 v_plan;
    #     at the v5 cycle (4 s, 40 mm) that is exactly v5's 10 / 8 / 4 mm/s
    v_target_mm_s: float | None = None  # planned pelvis speed
    v_sigma_mm_s: float | None = None   # width of the speed bell (v5: spans the -15 .. +45 mm/s the rule-based gait visits)
    v_min_mm_s: float | None = None     # below this the pelvis counts as stopping; penalty grows linearly below it
    v_filter_s: float = 0.05          # EMA on the pelvis speed used by the reward (vibration > 5 Hz is not motion)
    margin_min_mm: float = 12.0       # margin below this is penalised (acceptance needs >= 10)
    margin_kind: str = "zmp"          # v11: "zmp" = the measured ZMP margin (LIPM from the filtered CoM acceleration,
                                      #   as tools/zmp_margin.py; the acceptance criterion since cad/v3); "static" = v10
    zmp_filter_s: float = 0.025       # v11: EMA time constant of the CoM velocity and acceleration filters
    # v11b: "zmp_c" = the ZMP margin exactly as tools/zmp_margin.py (centred 50 ms moving averages around two central
    #   differences of the 100 Hz CoM, 17 control steps wide), evaluated 8 steps (80 ms) in the past with the polygon of
    #   that step; the causal EMA of "zmp" lags the swap's deceleration peak and read ~3 mm high there (fine-tune 1:
    #   env 11.2 / tool 9.1 mm minimum on r1)
    w_track: float = 1.0              # exp(-((v - v_target) / sigma)^2)
    w_stall: float = 3.0              # - relu(v_min - v) / 10 mm/s
    w_pitch_rate: float = 0.3         # - (pelvis pitch rate / 10 deg/s)^2
    w_margin: float = 1.0             # - relu(margin_min - min(fore-aft, lateral)) / 5 mm
    w_slip: float = 0.5               # - relu(|v_toe_pad| - 2 mm/s) / 10 mm/s   (toe-raised support foot only; velocity
                                      #   of the toe-pad centre, so rolling on the pad is not counted as slip)
    w_action: float = 0.1             # - mean(a^2)          (stay near the rule-based gait)
    w_rate: float = 0.5               # - mean((a - a_prev)^2)
    w_torque: float = 0.05            # - mean((tau / 0.216 N·m)^2)
    w_lateral: float = 0.3            # - (lateral offset / 10 mm)^2 - (yaw / 2 deg)^2
    lateral_huber: bool = False       # v14: Huber form of the lateral term (linear past 15 mm / 3 deg, no cap)
    w_jspeed: float = 0.0             # v7: - mean((relu(|joint speed| - jspeed_free) / 50 deg/s)^2); 0 = off (v6)
    jspeed_free_deg_s: float = 260.0  # v7: speed allowed for free (85 % of the 307 deg/s acceptance limit)
    # v10 (cad/v4 requirements, user 2026-11-01): the sliding foot's whole sole parallel to the floor, no forward lean
    w_sole: float = 0.5               # - relu(|flat foot pitch| - 0.5 deg) / 1 deg   (feet planned flat only)
    w_lean: float = 0.5               # - relu(|pelvis y - mean ankle y| - lean_free_mm) / 5 mm
    lean_free_mm: float = 12.0        # ~4 deg at the hip heights of r1 … r5 (cad/v4 phase-1 criterion)
    w_pitch: float = 0.3              # - (pelvis pitch / 3 deg)^2
    # v11: left-right slide symmetry; at the end of each slide (the foot leaves the slider state) the slide length is
    # compared with the other foot's last slide: - relu(|d - d_other| - sym_free_mm) / 2 mm, once per slide; 0 = off
    w_sym: float = 0.0
    sym_free_mm: float = 1.5
    # v14 (human video: the slider moves at an even speed from ~10 % of the slide; train/v13 measured 0.9x the mean at
    # phi 0.1-0.3 and 1.6x at 0.4-0.75, i.e. not the planned trapezoid): the sliding foot's world fore-aft speed tracks
    # the plan's: - relu(|v_foot - v_plan| - vslide_free) / vslide_scale, sliding foot only; 0 = off (v13)
    w_vslide: float = 0.0
    vslide_free_mm_s: float = 10.0
    vslide_scale_mm_s: float = 20.0
    # v17 (user 2026-11-17: less pelvis sway). Measured on the v13 policy, cad/v7, 60 s 1 env 7 ms (v16 baseL7): the
    # sway is a 4 mm per-cycle bob (pelvis drops ~2.5 mm at every swap), a 2 deg pitch rocking with a 0.5 Hz part
    # (the two halves pitch differently) and fore-aft speed jitter (35 % of the speed variance above 2.5 Hz); roll
    # is 0.1 deg. Each term is a deviation from a slow EMA of the same signal, so it needs no absolute reference:
    #   bob    - ((z - EMA_2s(z)) / bob_scale)^2
    #   posc   - ((pitch - EMA_2s(pitch)) / posc_scale)^2
    #   vjit   - ((v_back_50ms - v_back_150ms) / vjit_scale)^2       (the 1 Hz speed modulation mostly passes)
    # scales = ~1.2 x the v13 RMS (1.28 mm, 0.53 deg, 4.0 mm/s) so each term is ~0.7 per step for the v13 policy;
    # judged from sway_on_s after the start-up (the 2 s EMAs settle from the standing height first); 0 = off
    w_bob: float = 0.0
    bob_scale_mm: float = 1.5
    w_posc: float = 0.0
    posc_scale_deg: float = 0.6
    w_vjit: float = 0.0
    vjit_scale_mm_s: float = 5.0
    sway_ema_s: float = 2.0
    vjit_slow_s: float = 0.15
    sway_on_s: float = 2.0
    w_alive: float = 0.5
    sq_cap: float = 5.0               # cap of the squared terms (pitch rate, lateral): rare spikes must not swamp V
    fall_penalty: float = 50.0


@configclass
class MoonwalkRLEnvCfg(MoonwalkEnvCfg):
    episode_length_s: float = 26.0            # <= 4 s hold + 2 s start-up + >= 20 s of gait (5 cycles at 4 s)
    cycle_s: float | None = None              # v6: gait cycle time (s); None = gait.yaml (4 s, as v5)
    ramp_s: float = 1.0                       # v6: cycle-clock ease-in after the start-up (s); 1.0 = v5. A longer
                                              #   ease-in runs the first role swap(s) at a slower pace
    action_space: int = 6
    observation_space: int = 35
    state_space: int = 0
    action_scale_deg: tuple = (4.0, 4.0, 4.0, 4.0, 4.0, 4.0)
    gate_s: tuple | None = None               # residual ramps in over this span of gait time (s); v6 None = from the end
                                              #   of the first half cycle + 0.05 s, rounded up to 0.1 s, then 1 s long
                                              #   (4 s cycle: 3.9-4.9 s = v5's final gate)
    hold_max_s: float | None = None           # random standing hold before the start-up, per reset; None = one cycle
    timing: str = "O4n"
    step_mm: float = 40.0
    sag_ff_deg: float = -0.6
    preview_ms: float = 0.0                   # v6: command the rule-based reference this far ahead (servo lag lead)
    flat_ground: bool = True                  # v10: flat feet on two axles: no pelvis term / integrator (vec_controller)
    pelvis_shift_mm: float = 0.0              # v10: constant-speed pelvis line moved forward of the cad/v4 plan (mm)
    table_s: float = 70.0                     # reference table length (s): covers 60 s evaluations
    obs_noise: bool = True                    # joint pos 0.05 deg, joint vel 1 deg/s, gyro 1 deg/s, gravity 0.005
    reward: RewardCfg = RewardCfg()


class MoonwalkRLEnv(MoonwalkEnv):
    cfg: MoonwalkRLEnvCfg

    def __init__(self, cfg: MoonwalkRLEnvCfg, render_mode=None, **kwargs):
        super().__init__(cfg, render_mode, **kwargs)
        robot, gait = load_robot(), load_gait()
        # v11: a timing of the cad/v4 tempo plans brings its keyframes, hip height and pelvis start (lib/stepping.py)
        tim, lead, plan_t, p0 = resolve(cfg.timing, cfg.step_mm, cfg.cycle_s or gait["cycle_time"])
        self.fsm = GaitFSM(robot, gait, cfg.variant, cfg.cycle_s, ramp_s=cfg.ramp_s, timing=tim, slide_lead_s=lead,
                           pelvis_start=p0 + cfg.pelvis_shift_mm, step_mm=cfg.step_mm, plan_timing=plan_t)
        n, dev = self.num_envs, self.device
        self.table = RefTable(self.fsm, cfg.table_s, dev)
        self._resolve_cycle_defaults()
        self.ctrl = VecController(self.table, n, dev, sag_ff_deg=cfg.sag_ff_deg,
                                  preview_ticks=int(round(cfg.preview_ms / 1000.0 / 0.01)), flat_ground=cfg.flat_ground)
        self.margins = VecMargins(robot, cfg.variant, dev)
        self.pad_c = torch.as_tensor(FootContacts(robot, cfg.variant).zones["toe_pad"].mean(0), dtype=torch.float32,
                                     device=dev).view(1, 1, 3)
        r = self.robot
        bi = {b: i for i, b in enumerate(r.body_names)}
        self.foot_b = [bi["L_foot"], bi["R_foot"]]
        # v10: one wheel body per axle (front `wheel`, rear `rear_wheel`); wheel_b (2 sides x A axles)
        self.axles = [k for k in ("wheel", "rear_wheel") if f"L_{k}" in bi]
        self.wheel_b = [[bi[f"{s}_{k}"] for k in self.axles] for s in ("L", "R")] if cfg.variant == "wheel" else None
        self.fs_ids = [self.feet.find_sensors(f"{s}_foot")[0][0] for s in ("L", "R")]
        self.ws_ids = [[self.wheels.find_sensors(f"{s}_{k}")[0][0] for k in self.axles] for s in ("L", "R")] \
            if self.wheels else []
        self.servo_order = torch.tensor([self.servo.joint_names.index(j) for j in ACTIVE_JOINTS], device=dev)
        lim = r.data.joint_pos_limits.torch[0, self.active_ids]
        self.q_lo, self.q_hi = lim[:, 0], lim[:, 1]
        self.scale = torch.tensor(cfg.action_scale_deg, device=dev) * D2R
        self.hold = torch.zeros(n, dtype=torch.long, device=dev)
        self.act = torch.zeros(n, 6, device=dev)
        self.act_prev = torch.zeros(n, 6, device=dev)
        self.base = self.q_stand.repeat(n, 1)
        self.v_f = torch.zeros(n, device=dev)                      # filtered backward pelvis speed (m/s)
        # v17: slow EMAs for the sway terms (pelvis height m, pitch rad, backward speed m/s); set at the first step
        self.z_ema = torch.zeros(n, device=dev)
        self.p_ema = torch.zeros(n, device=dev)
        self.v_s = torch.zeros(n, device=dev)
        # v11: ZMP margin state (CoM xy of the previous step, filtered CoM velocity / acceleration, warm-up count)
        self.com_prev = torch.zeros(n, 2, device=dev)
        self.cv_f = torch.zeros(n, 2, device=dev)
        self.ca_f = torch.zeros(n, 2, device=dev)
        self.zmp_warm = torch.zeros(n, dtype=torch.long, device=dev)
        # v11: slide symmetry state (slider flag, foot y at the slide start, last slide length; nan = none yet)
        # v11b: history for the centred ZMP (CoM xyz, feet, wheels of the last ZC_N control steps, oldest first)
        self.zc_w = torch.as_tensor(_centred_acc_kernel(self.step_dt), dtype=torch.float32, device=dev)
        self.zc_hist = None
        self.mzc = {k: torch.zeros(n, device=dev) for k in ("back", "front", "left", "right", "fore_aft", "lateral")}
        self.slider_prev = torch.zeros(n, 2, dtype=torch.bool, device=dev)
        self.slide_y0 = torch.zeros(n, 2, device=dev)
        self.slide_last = torch.full((n, 2), float("nan"), device=dev)
        self.mz = {k: torch.zeros(n, device=dev) for k in ("back", "front", "left", "right", "fore_aft", "lateral")}
        self.m = {k: torch.zeros(n, device=dev) for k in ("back", "front", "left", "right", "fore_aft", "lateral")}
        self.gen = torch.Generator(device="cpu").manual_seed(0)
        self.lat_ms = torch.zeros(n, device=dev)
        self.term_parts: dict[str, torch.Tensor] = {}

    def _resolve_cycle_defaults(self):
        """v6: fill the cycle-dependent settings left at None (written back into cfg, so config.json records them)."""
        cfg, c, T = self.cfg, self.cfg.reward, self.fsm.T
        cfg.cycle_s = T
        v_plan = self.fsm.s / T                                    # mm/s (step mm per cycle)
        if c.v_target_mm_s is None:
            c.v_target_mm_s = v_plan
        if c.v_sigma_mm_s is None:
            c.v_sigma_mm_s = 0.8 * v_plan
        if c.v_min_mm_s is None:
            c.v_min_mm_s = 0.4 * v_plan
        if cfg.hold_max_s is None:
            cfg.hold_max_s = T
        if cfg.gate_s is None:
            tc = self.table.tc.cpu().numpy()
            gait = ~self.table.startup.cpu().numpy()
            k = int(np.argmax(gait & (tc >= T / 2 - 1e-6)))       # first tick of the second half cycle
            t0 = math.ceil((k * self.table.dt + 0.05) * 10 - 1e-6) / 10
            cfg.gate_s = (t0, t0 + 1.0)

    # ------------------------------------------------------------------ clock
    def tick(self) -> torch.Tensor:
        """Reference tick of the control step about to be taken (negative during the standing hold -> tick 0)."""
        return (self.episode_length_buf - self.hold).clamp(min=0)

    def gait_time(self) -> torch.Tensor:
        return (self.episode_length_buf - self.hold).float() * self.step_dt

    # ------------------------------------------------------------------ hooks
    def _pre_physics_step(self, actions: torch.Tensor):
        r = self.robot
        q = r.data.joint_pos.torch[:, self.active_ids]
        base, self.ctrl_info = self.ctrl.step(self.tick(), q, r.data.root_link_quat_w.torch)
        g0, g1 = self.cfg.gate_s
        gate = ((self.gait_time() - g0) / (g1 - g0)).clamp(0.0, 1.0).unsqueeze(-1)
        self.act_prev = self.act
        self.act = actions.clamp(-1.0, 1.0)
        self.base = base
        self.targets = torch.maximum(torch.minimum(base + gate * self.scale * self.act, self.q_hi), self.q_lo)

    def _measure(self):
        """Quantities shared by rewards and observations, after the physics of this step."""
        r, d = self.robot, self.robot.data
        alpha = self.step_dt / (self.cfg.reward.v_filter_s + self.step_dt)
        v_back = -d.root_link_lin_vel_w.torch[:, 1]
        self.v_f = self.v_f + alpha * (v_back - self.v_f)
        # v17: sway state; the first step after a reset (zmp_warm == 0, incremented below) starts the EMAs at the value
        rc = self.cfg.reward
        zr = d.root_link_pos_w.torch[:, 2] - self.scene.env_origins[:, 2]
        pr = pelvis_pitch(d.root_link_quat_w.torch)
        first = self.zmp_warm == 0
        a2 = self.step_dt / (rc.sway_ema_s + self.step_dt)
        av = self.step_dt / (rc.vjit_slow_s + self.step_dt)
        self.z_ema = torch.where(first, zr, self.z_ema + a2 * (zr - self.z_ema))
        self.p_ema = torch.where(first, pr, self.p_ema + a2 * (pr - self.p_ema))
        self.v_s = torch.where(first, v_back, self.v_s + av * (v_back - self.v_s))
        self.sway_dz, self.sway_dp, self.sway_dv = zr - self.z_ema, pr - self.p_ema, self.v_f - self.v_s
        fp = d.body_link_pos_w.torch[:, self.foot_b]
        fq = d.body_link_quat_w.torch[:, self.foot_b]
        wp = d.body_link_pos_w.torch[:, torch.tensor(self.wheel_b, device=self.device)] if self.wheel_b else None
        com = self.com_w() + self.scene.env_origins
        self.m = self.margins(fp, fq, wp, com[:, :2])
        # v11: ZMP = CoM - (z_com / g) * CoM acceleration (LIPM), acceleration from the CoM positions of successive
        # control steps through two causal EMA filters; the first two steps after a reset only fill the filters
        c2, dt = com[:, :2], self.step_dt
        ka = dt / (self.cfg.reward.zmp_filter_s + dt)
        fresh = (self.zmp_warm == 0).unsqueeze(-1)
        self.com_prev = torch.where(fresh, c2, self.com_prev)
        cv = self.cv_f + ka * ((c2 - self.com_prev) / dt - self.cv_f)
        acc = (cv - self.cv_f) / dt
        warm = (self.zmp_warm >= 2).unsqueeze(-1)
        self.ca_f = torch.where(warm, self.ca_f + ka * (acc - self.ca_f), torch.zeros_like(self.ca_f))
        self.cv_f, self.com_prev = cv, c2
        self.zmp_warm += 1
        self.zmp = c2 - (com[:, 2:3] - self.scene.env_origins[:, 2:3]) / 9.81 * self.ca_f
        self.mz = self.margins(fp, fq, wp, self.zmp)
        # v11b: centred ZMP of the step ZC_C steps ago, valid once ZC_N steps have been recorded since the reset
        cur = (com - self.scene.env_origins, fp - self.scene.env_origins.unsqueeze(1), fq,
               wp - self.scene.env_origins.view(-1, *([1] * (wp.dim() - 2)), 3) if wp is not None else None)
        if self.zc_hist is None:
            self.zc_hist = [torch.stack([x] * ZC_N, 1) if x is not None else None for x in cur]
        self.zc_hist = [torch.cat([h[:, 1:], x.unsqueeze(1)], 1) if x is not None else None
                        for h, x in zip(self.zc_hist, cur)]
        hc, hf, hq, hw = self.zc_hist
        acc_c = torch.einsum("k,nkd->nd", self.zc_w, hc[:, :, :2])
        zmp_c = hc[:, ZC_C, :2] - hc[:, ZC_C, 2:3] / 9.81 * acc_c
        mzc = self.margins(hf[:, ZC_C], hq[:, ZC_C], hw[:, ZC_C] if hw is not None else None, zmp_c)
        ready = self.zmp_warm >= ZC_N
        self.mzc = {k: torch.where(ready, v, torch.full_like(v, 1.0)) for k, v in mzc.items() if k != "n_touch"}
        # v10: foot world pitch about X (nose up > 0) and the pelvis offset ahead of the ankles' midpoint
        fx, fy, fz, fw = fq.unbind(-1)
        self.foot_pitch = torch.atan2(2 * (fy * fz + fx * fw), 1 - 2 * (fx * fx + fz * fz))
        self.lean = d.root_link_pos_w.torch[:, 1] - fp[..., 1].mean(-1)
        # toe-pad centre velocity v + w x (R r_pad): the foot origin (ankle) moves when the foot rolls on its pad
        wv = d.body_link_ang_vel_w.torch[:, self.foot_b]
        rp = quat_rotate(fq.reshape(-1, 4), self.pad_c.expand(fq.shape[0] * 2, 1, 3)).reshape(-1, 2, 3)
        self.foot_vel = d.body_link_lin_vel_w.torch[:, self.foot_b] + torch.cross(wv, rp, dim=-1)

    def _get_dones(self):
        self._measure()
        return super()._get_dones()

    def _get_rewards(self) -> torch.Tensor:
        c, d = self.cfg.reward, self.robot.data
        t = self.gait_time()
        on = (t >= self.table.t_startup + 0.5).float()            # pelvis speed judged from 0.5 s after start-up
        v = self.v_f * 1000.0                                      # mm/s
        # v6: the planned pelvis speed follows the cycle clock, so target and stall threshold scale with the clock
        #     speed during the ease-in (= 1 afterwards, i.e. v5's reward in steady state)
        cs = self.table.clock_speed[self.table.idx(self.tick())]
        track = torch.exp(-((v - c.v_target_mm_s * cs) / c.v_sigma_mm_s) ** 2) * on
        stall = torch.relu(c.v_min_mm_s * cs - v) / 10.0 * on         # per 10 mm/s below v_min, as in v5
        pitch_rate = ((d.root_link_ang_vel_w.torch[:, 0] / (10 * D2R)) ** 2).clamp(max=c.sq_cap)
        mmin = torch.minimum(self.m["fore_aft"], self.m["lateral"]) * 1000.0
        zmin = torch.minimum(self.mz["fore_aft"], self.mz["lateral"]) * 1000.0
        zcmin = torch.minimum(self.mzc["fore_aft"], self.mzc["lateral"]) * 1000.0
        mrew = {"zmp": zmin, "zmp_c": zcmin, "static": mmin}[c.margin_kind]
        margin = torch.relu(c.margin_min_mm - mrew.clamp(min=-20.0)) / 5.0 * on
        th = self.ctrl_info["theta"]                               # desired plantarflexion of this step (N, 2)
        sup = (th > self.fsm.foot.switch + 1e-3).float()
        vfoot = self.foot_vel[..., :2].norm(dim=-1) * 1000.0       # mm/s
        slip = (torch.relu(vfoot - 2.0) / 10.0 * sup).sum(-1) * on
        action = (self.act ** 2).mean(-1)
        rate = ((self.act - self.act_prev) ** 2).mean(-1)
        tau = self.servo.applied_effort[:, self.servo_order]
        torque = ((tau / 0.216) ** 2).mean(-1)
        x = d.root_link_pos_w.torch[:, 0] - self.scene.env_origins[:, 0]
        qx, qy, qz, qw = d.root_link_quat_w.torch.unbind(-1)
        yaw = torch.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
        if c.lateral_huber:
            # v14: Huber per component (quadratic to |u| = 1.5, i.e. 15 mm / 3 deg, then linear, uncapped). The v10-v13
            # form clamped the sum at sq_cap = 5, so past ~22 mm or ~4.5 deg it had no slope (hard rule 10) and the
            # v14 policies at w_margin 150-200 turned up to -16 deg over 60 s (lateral drift up to -185 mm/m)
            u = torch.stack((x / 0.01, yaw / (2 * D2R)), -1).abs()
            lateral = torch.where(u <= 1.5, u ** 2, 2.25 + 3.0 * (u - 1.5)).sum(-1)
        else:
            lateral = ((x / 0.01) ** 2 + (yaw / (2 * D2R)) ** 2).clamp(max=c.sq_cap)
        qd = d.joint_vel.torch[:, self.active_ids].abs()
        jspeed = ((torch.relu(qd - c.jspeed_free_deg_s * D2R) / (50 * D2R)) ** 2).mean(-1).clamp(max=c.sq_cap)
        flat = (th < 1.0 * D2R).float()                           # planned flat (the slider, and both in 'transfer')
        sole = (torch.relu(self.foot_pitch.abs() - 0.5 * D2R) / D2R * flat).sum(-1) * on
        lean = torch.relu(self.lean.abs() * 1000.0 - c.lean_free_mm) / 5.0 * on
        pitch = ((pelvis_pitch(d.root_link_quat_w.torch) / (3 * D2R)) ** 2).clamp(max=c.sq_cap) * on
        # v11: slide symmetry: a foot is the slider while it is planned flat and the other foot is on its toe
        fy = d.body_link_pos_w.torch[:, self.foot_b, 1]
        slider = (flat > 0) & (sup.flip(-1) > 0) & (on > 0).unsqueeze(-1)
        start, end = slider & ~self.slider_prev, ~slider & self.slider_prev
        self.slide_y0 = torch.where(start, fy, self.slide_y0)
        dist = (self.slide_y0 - fy) * 1000.0                      # mm backward
        other = self.slide_last.flip(-1)
        dev_mm = torch.relu((dist - other).abs() - c.sym_free_mm) / 2.0
        sym = torch.where(end & ~other.isnan(), dev_mm, torch.zeros_like(dist)).sum(-1)
        self.slide_last = torch.where(end, dist, self.slide_last)
        self.slider_prev = slider
        # v14: slider speed vs the plan (world fore-aft; the plan's speed follows the cycle clock)
        vplan = self.table.vy[self.table.idx(self.tick())] * cs.unsqueeze(-1)             # (N, 2) mm/s
        vact = d.body_link_lin_vel_w.torch[:, self.foot_b, 1] * 1000.0                 # (N, 2) mm/s
        dv = torch.relu((vact - vplan).abs() - c.vslide_free_mm_s) / c.vslide_scale_mm_s
        vslide = (dv * slider.float()).sum(-1).clamp(max=c.sq_cap)
        # v17: pelvis sway terms (RewardCfg)
        son = (t >= self.table.t_startup + c.sway_on_s).float()
        bob = ((self.sway_dz * 1000.0 / c.bob_scale_mm) ** 2).clamp(max=c.sq_cap) * son
        posc = ((self.sway_dp / (c.posc_scale_deg * D2R)) ** 2).clamp(max=c.sq_cap) * son
        vjit = ((self.sway_dv * 1000.0 / c.vjit_scale_mm_s) ** 2).clamp(max=c.sq_cap) * son
        fell = self.reset_terminated.float()
        parts = {"bob": -c.w_bob * bob, "posc": -c.w_posc * posc, "vjit": -c.w_vjit * vjit, "vslide": -c.w_vslide * vslide, "sole": -c.w_sole * sole, "lean": -c.w_lean * lean, "pitch": -c.w_pitch * pitch,"track": c.w_track * track, "stall": -c.w_stall * stall, "pitch_rate": -c.w_pitch_rate * pitch_rate,
                 "margin": -c.w_margin * margin, "slip": -c.w_slip * slip, "action": -c.w_action * action,
                 "rate": -c.w_rate * rate, "torque": -c.w_torque * torque, "lateral": -c.w_lateral * lateral,
                 "jspeed": -c.w_jspeed * jspeed, "sym": -c.w_sym * sym,
                 "alive": c.w_alive * (1.0 - fell), "fall": -c.fall_penalty * fell}
        self.term_parts = parts
        log = {f"rew/{k}": v.mean() for k, v in parts.items()}
        gait = on > 0
        if gait.any():
            log["metric/v_back_mm_s"] = v[gait].mean()
            log["metric/stall_frac"] = (v[gait] < 2.0).float().mean()
            log["metric/forward_frac"] = (v[gait] < -2.0).float().mean()
            log["metric/margin_min_mm"] = mmin[gait].mean()
            log["metric/margin_lt10_frac"] = (mmin[gait] < 10.0).float().mean()
            log["metric/zmp_margin_min_mm"] = zmin[gait].mean()
            log["metric/zmp_lt10_frac"] = (zmin[gait] < 10.0).float().mean()
            log["metric/zmpc_margin_min_mm"] = zcmin[gait].mean()
            log["metric/zmpc_lt10_frac"] = (zcmin[gait] < 10.0).float().mean()
        log["metric/fall_frac"] = fell.mean()
        sl = self.slide_last
        ok = ~sl.isnan().any(-1)
        if ok.any():
            log["metric/slide_asym_mm"] = (sl[ok, 0] - sl[ok, 1]).abs().mean()
        # v6: the same metrics on the steady gait only (clock at full speed and one full cycle done), so start-up,
        # standing hold and clock ease-in do not show up as stops in the training curves (logging only)
        steady = t >= self.table.t_startup + self.cfg.ramp_s + self.fsm.T
        if steady.any():
            log["metric/steady_frac"] = steady.float().mean()
            log["metric/steady_v_back_mm_s"] = v[steady].mean()
            log["metric/steady_stall_frac"] = (v[steady] < 2.0).float().mean()
            log["metric/steady_forward_frac"] = (v[steady] < -2.0).float().mean()
            log["metric/steady_margin_min_mm"] = mmin[steady].mean()
            log["metric/steady_zmp_lt10_frac"] = (zmin[steady] < 10.0).float().mean()
            log["metric/steady_bob_rms_mm"] = (self.sway_dz[steady] ** 2).mean().sqrt() * 1000.0
            log["metric/steady_posc_rms_deg"] = (self.sway_dp[steady] ** 2).mean().sqrt() / D2R
            log["metric/steady_vjit_rms_mm_s"] = (self.sway_dv[steady] ** 2).mean().sqrt() * 1000.0
            log["metric/steady_step_reward"] = sum(parts.values())[steady].mean()
        self.extras["log"] = log
        return sum(parts.values())

    def _get_observations(self) -> dict:
        d, n = self.robot.data, self.num_envs
        k = self.table.idx(self.tick())
        ph = self.table.phase[k] * 2 * math.pi
        st = (self.gait_time() / self.table.t_startup).clamp(0.0, 1.0)
        q = d.joint_pos.torch[:, self.active_ids]
        qd = d.joint_vel.torch[:, self.active_ids]
        g = d.projected_gravity_b.torch
        w = d.root_link_ang_vel_b.torch
        if self.cfg.obs_noise:
            q = q + 0.05 * D2R * torch.randn_like(q)
            qd = qd + 1.0 * D2R * torch.randn_like(qd)
            g = g + 0.005 * torch.randn_like(g)
            w = w + 1.0 * D2R * torch.randn_like(w)
        pol = torch.cat([torch.sin(ph).unsqueeze(-1), torch.cos(ph).unsqueeze(-1), st.unsqueeze(-1),
                         q, 0.1 * qd, self.base, self.act, g, w, self.ctrl.I / (3 * D2R)], -1)
        x = d.root_link_pos_w.torch[:, 0] - self.scene.env_origins[:, 0]
        qx, qy, qz, qw = d.root_link_quat_w.torch.unbind(-1)
        yaw = torch.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
        fn = self.feet.data.net_normal_forces_w.torch[:, self.fs_ids].norm(dim=-1)
        wn = (self.wheels.data.net_normal_forces_w.torch[:, torch.tensor(self.ws_ids, device=self.device)].norm(dim=-1)
              .sum(-1) if self.ws_ids else torch.zeros(n, 2, device=self.device))      # v10: both axles of a foot
        mg = torch.stack([self.m[k_] for k_ in ("back", "front", "left", "right")], -1) * 100.0
        bl = self.servo.half_backlash.mean(-1, keepdim=True) * 2 / D2R
        crit = torch.cat([pol, d.root_link_lin_vel_w.torch * 10.0, 100.0 * self.v_f.unsqueeze(-1), 100.0 * x.unsqueeze(-1),
                          yaw.unsqueeze(-1), fn / 4.0, wn / 4.0, mg.clamp(-5.0, 5.0),
                          self.servo._lag.float().unsqueeze(-1) / 10.0, bl], -1)
        return {"policy": pol, "critic": crit}

    def _reset_idx(self, env_ids):
        super()._reset_idx(env_ids)
        if env_ids is None:
            env_ids = torch.arange(self.num_envs, device=self.device)
        if not hasattr(self, "ctrl"):                              # also called inside DirectRLEnv.__init__
            return
        hmax = int(round(self.cfg.hold_max_s / self.step_dt))
        self.hold[env_ids] = torch.randint(0, hmax + 1, (len(env_ids),), generator=self.gen).to(self.device) \
            if hmax > 0 else 0
        self.ctrl.reset(env_ids)
        self.act[env_ids] = 0.0
        self.act_prev[env_ids] = 0.0
        self.base[env_ids] = self.q_stand
        self.v_f[env_ids] = 0.0
        self.zmp_warm[env_ids] = 0
        self.slider_prev[env_ids] = False
        self.slide_last[env_ids] = float("nan")
        self.cv_f[env_ids] = 0.0
        self.ca_f[env_ids] = 0.0
