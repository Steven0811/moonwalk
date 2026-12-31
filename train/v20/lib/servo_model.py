"""Feetech HD-1910 angle-servo model as a custom Isaac Lab actuator (train/CLAUDE.md "Servo model"), v18.

v18 (real robot, firmware/HANDBACK.md §3.4–3.6, §4.2): the servo is described by its own output angle theta_m
(what its encoder reads) and the joint angle q (what moves the robot); between them sits an after-encoder play of
half-width p (the ankle parallelogram, ~2° total, invisible to the encoder). At every physics step (Isaac Lab
calls compute() inside the decimation loop with PhysX):

    target_d  = target delayed by the command latency (whole physics steps, random in [min, max] per reset;
                v18: it includes the host loop, read at the start of a 10 ms tick and written at its end)
    theta_m   = clamp(theta_m, q - p, q + p)                          # the joint drags the servo output at the play limits
    e         = quantize(target_d) - quantize(theta_m)                # 0.088° encoder / command resolution
    e_db      = deadband(e, h)                                        # encoder-visible stop-short band (+ gear backlash)
    tau_cmd   = Kp * e_db - Kd * omega_m                               (omega_m = servo output speed)
    tau_avail = s_tau * tau_stall * (1 - |omega_m| / (s_omega * omega_noload))  if tau_cmd, omega_m share a sign,
                else s_tau * tau_stall                                # s_tau, s_omega: supply derating (1 = 4.8 V)
    tau_m     = clip(tau_cmd, -tau_avail, +tau_avail), then a first-order lag tau_e (motor current / PWM)
    joint torque = tau_m if the servo output touches the joint on the side it pushes (theta_m - q = ±p), else 0;
    inside the play theta_m moves at the no-load speed for tau_m (s_omega * omega_noload * tau_m / (s_tau * tau_stall)).

With p = 0, h = backlash / 2 and tau_e = 0 this is exactly the v17 model (theta_m = q, omega_m = joint speed).
`encoder_pos` (quantized theta_m) is what the real servo reports: observations of the joint angle must use it.

Logging: when `log` is enabled, applied joint torque and joint speed are recorded at every physics step, and
`calls` counts compute() invocations so the per-physics-step contract can be verified.
"""
from __future__ import annotations

import math
from collections.abc import Sequence

import torch

from isaaclab.actuators import ActuatorBase, ActuatorBaseCfg
from isaaclab.utils import configclass
from isaaclab.utils.types import ArticulationActions


def _per_joint(d: dict, joint_names, default=0.0):
    """value for each joint: full name (L_ankle_pitch) first, then the robot.yaml-style key (ankle_pitch)."""
    out = []
    for j in joint_names:
        v = d.get(j, d.get(j.split("_", 1)[1], default))
        out.append(float(v))
    return out


class ServoActuator(ActuatorBase):
    cfg: "ServoActuatorCfg"

    def __init__(self, cfg: "ServoActuatorCfg", joint_names, joint_ids, num_envs, device, **kwargs):
        kwargs.pop("stiffness", None)
        kwargs.pop("damping", None)
        super().__init__(cfg, joint_names, joint_ids, num_envs, device,
                         actuator_effort_limit=cfg.tau_stall, actuator_velocity_limit=cfg.omega_noload)
        n = self.num_joints
        rep = lambda vals: torch.tensor(vals, device=device).repeat(num_envs, 1)
        kp = cfg.kp if isinstance(cfg.kp, dict) else {"hip_pitch": cfg.kp, "knee_pitch": cfg.kp, "ankle_pitch": cfg.kp}
        self.kp = rep(_per_joint(kp, joint_names, 4.0))
        self.kd = torch.full((num_envs, n), cfg.kd, device=device)
        # encoder-visible dead band (half-width). v17 name kept: robustness sets it per environment.
        self.half_backlash = rep([v / 2 for v in _per_joint(cfg.backlash_rad, joint_names)])
        self.play_half = rep([v / 2 for v in _per_joint(cfg.play_rad, joint_names)])
        self.tau_scale = torch.ones(num_envs, n, device=device)
        self.omega_scale = torch.ones(num_envs, n, device=device)
        self.tau_e = torch.full((num_envs, n), float(cfg.tau_e_ms) * 1e-3, device=device)   # s, per env / joint
        # v18: Coulomb (Dahl bristle) friction at the servo output, N·m per joint (the stop-short band x Kp)
        self.fric = rep(_per_joint(cfg.fric_nm, joint_names))
        self.fric_kb, self.fric_s1 = float(cfg.fric_kb), float(cfg.fric_s1)
        self._z = torch.zeros(num_envs, n, device=device)
        self.dt = float(cfg.dt)
        self.q_res = cfg.resolution_rad
        self._hist = torch.zeros(cfg.max_delay + 1, num_envs, n, device=device)    # ring buffer of targets
        self._head = 0
        self._lag = torch.full((num_envs,), cfg.min_delay, dtype=torch.long, device=device)
        self._filled = torch.zeros(num_envs, dtype=torch.bool, device=device)
        self.theta_m = torch.zeros(num_envs, n, device=device)
        self._theta_prev = torch.zeros(num_envs, n, device=device)
        self._tau_f = torch.zeros(num_envs, n, device=device)
        self._state_ok = torch.zeros(num_envs, dtype=torch.bool, device=device)
        self.encoder_pos = torch.zeros(num_envs, n, device=device)
        self.calls = 0
        self.log = False
        self.log_tau: list[torch.Tensor] = []
        self.log_vel: list[torch.Tensor] = []
        self.log_avail: list[torch.Tensor] = []
        self.log_enc: list[torch.Tensor] = []
        self.tau_avail = torch.zeros(num_envs, n, device=device)

    def reset(self, env_ids: Sequence[int] | None):
        if env_ids is None:
            env_ids = slice(None)
        n = len(range(self._num_envs)[env_ids]) if isinstance(env_ids, slice) else len(env_ids)
        self._lag[env_ids] = torch.randint(self.cfg.min_delay, self.cfg.max_delay + 1, (n,), device=self._device)
        self._filled[env_ids] = False
        self._state_ok[env_ids] = False

    def _delayed(self, target: torch.Tensor) -> torch.Tensor:
        H = self._hist.shape[0]
        # environments just reset: fill the whole history with the current target (no stale commands)
        if (~self._filled).any():
            self._hist[:, ~self._filled] = target[~self._filled].unsqueeze(0)
            self._filled[:] = True
        self._head = (self._head + 1) % H
        self._hist[self._head] = target
        idx = (self._head - self._lag) % H
        return self._hist[idx, torch.arange(self._num_envs, device=self._device)]

    def _quantize(self, x: torch.Tensor) -> torch.Tensor:
        return torch.round(x / self.q_res) * self.q_res if self.q_res > 0 else x

    def compute(self, control_action: ArticulationActions, joint_pos: torch.Tensor, joint_vel: torch.Tensor
                ) -> ArticulationActions:
        self.calls += 1
        target = self._delayed(control_action.joint_positions)
        fresh = ~self._state_ok
        if fresh.any():                                  # after a reset: servo output on the joint, no torque history
            self.theta_m[fresh] = joint_pos[fresh]
            self._theta_prev[fresh] = joint_pos[fresh]
            self._tau_f[fresh] = 0.0
            self._z[fresh] = 0.0
            self._state_ok[:] = True
        p = self.play_half
        has_play = p > 0
        th = torch.maximum(torch.minimum(self.theta_m, joint_pos + p), joint_pos - p)
        th = torch.where(has_play, th, joint_pos)
        omega = torch.where(has_play, (th - self._theta_prev) / self.dt, joint_vel)
        self.encoder_pos = self._quantize(th)
        e = self._quantize(target) - self.encoder_pos
        e_db = torch.sign(e) * torch.clamp(e.abs() - self.half_backlash, min=0.0)
        tau_cmd = self.kp * e_db - self.kd * omega
        ts = self.cfg.tau_stall * self.tau_scale
        w0 = self.cfg.omega_noload * self.omega_scale
        same = (tau_cmd * omega) > 0
        avail = torch.where(same, ts * torch.clamp(1.0 - omega.abs() / w0, min=0.0), ts)
        tau_m = torch.maximum(torch.minimum(tau_cmd, avail), -avail)
        ff = getattr(self, "ff_mask", None)
        if ff is not None and ff.any():
            # v18 toe-gait search: constant-current (torque) mode on the masked joints (root CLAUDE.md control
            # mode option): the host commands the torque, clipped by the same torque-speed curve
            same_ff = (self.ff_tau * omega) > 0
            avail_ff = torch.where(same_ff, ts * torch.clamp(1.0 - omega.abs() / w0, min=0.0), ts)
            tau_m = torch.where(ff, torch.maximum(torch.minimum(self.ff_tau, avail_ff), -avail_ff), tau_m)
        alpha = torch.clamp(self.dt / torch.clamp(self.tau_e, min=1e-9), max=1.0)
        self._tau_f = self._tau_f + (tau_m - self._tau_f) * alpha
        tau_m = self._tau_f
        # transmission through the after-encoder play
        eps = 1e-7
        touch_pos = th >= joint_pos + p - eps            # servo output at the + side: it can push the joint +
        touch_neg = th <= joint_pos - p + eps
        transmit = ~has_play | ((tau_m > 0) & touch_pos) | ((tau_m < 0) & touch_neg)
        tau = torch.where(transmit, tau_m, torch.zeros_like(tau_m))
        # gear friction while the servo output touches the joint (always without play): Dahl bristle model on the
        # joint speed, |friction| -> fric; it holds the joint against loads below fric (stop-short, no creep)
        contact = ~has_play | touch_pos | touch_neg
        zmax = self.fric / self.fric_kb
        on = contact & (self.fric > 0)
        zd = joint_vel - joint_vel.abs() * self._z / torch.clamp(zmax, min=1e-12)
        z = torch.where(on, torch.maximum(torch.minimum(self._z + zd * self.dt, zmax), -zmax), torch.zeros_like(self._z))
        fr = torch.where(on, self.fric_kb * z + self.fric_s1 * zd, torch.zeros_like(z))
        fr = torch.maximum(torch.minimum(fr, 1.5 * self.fric), -1.5 * self.fric)
        self._z = z
        tau = tau - fr
        # inside the play the output carries no load: it runs at the no-load speed for the drive fraction above the
        # friction (the back-EMF is already in that speed, so the damping term is not applied again)
        drive = self.kp * e_db
        if ff is not None and ff.any():
            drive = torch.where(ff, self.ff_tau, drive)
        w_free = w0 * torch.sign(drive) * torch.clamp((drive.abs() - self.fric) / ts, 0.0, 1.0)
        self._theta_prev = th
        self.theta_m = torch.where(transmit, th + joint_vel * self.dt, th + w_free * self.dt)
        self.computed_effort = tau_cmd
        self.applied_effort = tau
        self.tau_avail = avail
        if self.log:
            self.log_tau.append(tau.detach().clone())
            self.log_vel.append(joint_vel.detach().clone())
            self.log_avail.append(avail.detach().clone())
            self.log_enc.append(self.encoder_pos.detach().clone())
        control_action.joint_efforts = tau
        control_action.joint_positions = None
        control_action.joint_velocities = None
        return control_action


@configclass
class ServoActuatorCfg(ActuatorBaseCfg):
    class_type: type = ServoActuator
    stiffness: float | None = 0.0          # PhysX drive gains stay 0: torque comes only from compute()
    damping: float | None = 0.0
    kp: object = 4.0                       # N·m/rad, float or per-joint dict
    kd: float = 0.04                       # N·m·s/rad
    tau_stall: float = 0.88                # N·m @ 4.8 V
    omega_noload: float = 7.64             # rad/s @ 4.8 V
    min_delay: int = 5                     # physics steps (1 ms each)
    max_delay: int = 10
    backlash_rad: dict = {}                # encoder-visible dead band, full width {"hip_pitch" or "L_hip_pitch": rad}
    play_rad: dict = {}                    # v18: after-encoder play, full width
    tau_e_ms: float = 0.0                  # v18: first-order lag of the motor torque
    fric_nm: dict = {}                     # v18: Coulomb friction at the servo output (N·m per joint)
    fric_kb: float = 30.0                  # v18: Dahl bristle stiffness (N·m/rad): pre-sliding 0.1-0.2°
    fric_s1: float = 0.05                  # v18: bristle damping (N·m·s/rad)
    dt: float = 0.001                      # physics step (s)
    resolution_rad: float = 2 * math.pi / 4096


def servo_cfg_from_robot(robot: dict, dt: float, joint_names_expr: list[str], latency_ms=None,
                         backlash_scale: float = 1.0) -> ServoActuatorCfg:
    """ServoActuatorCfg from snapshot/robot.yaml. v18: a `servo_measured` block (snapshot/servo_measured.yaml,
    merged by lib/snapshot.py) replaces Kp, Kd, latency, the dead band and the play by the bench values; without it
    the v17 model is built (gear backlash + ankle linkage as the dead band)."""
    sv = robot["servo"]
    sm = robot.get("servo_measured")
    D = math.pi / 180
    if sm is None:
        lat = latency_ms if latency_ms is not None else sv["latency_ms"]
        fric = {}
        bl = sv["backlash_deg"] * D
        link = robot["structure"]["linkage"]["backlash_deg"] * D
        kp, kd, play, tau_e = sv["kp_servo"], sv["kd_servo"], {}, 0.0
        band = {"hip_pitch": bl * backlash_scale, "knee_pitch": bl * backlash_scale,
                "ankle_pitch": (bl + link) * backlash_scale}
        arm = sv["armature"]
    else:
        lat = latency_ms if latency_ms is not None else sm["latency_ms"]
        kp = {k: float(v) for k, v in sm["kp"].items()}
        kd = float(sm["kd"])
        band = {k: 2 * float(v) * D * backlash_scale for k, v in sm["stop_short_half_deg"].items()}
        play = {k: float(v) * D for k, v in sm["play_after_encoder_deg"].items()}
        tau_e = float(sm.get("tau_e_ms", 0.0))
        arm = float(sm.get("armature", sv["armature"]))
        fric = {k: float(v) for k, v in sm.get("friction_nm", {}).items()}
    return ServoActuatorCfg(
        joint_names_expr=joint_names_expr,
        kp=kp, kd=kd, tau_stall=sv["stall_torque"], omega_noload=sv["no_load_speed"],
        min_delay=int(round(lat[0] * 1e-3 / dt)), max_delay=int(round(lat[1] * 1e-3 / dt)),
        backlash_rad=band, play_rad=play, tau_e_ms=tau_e, dt=dt, fric_nm=fric,
        resolution_rad=sv["resolution_deg"] * math.pi / 180,
        joint_effort_limit=sv["stall_torque"], joint_velocity_limit=sv["no_load_speed"], armature=arm,
    )
