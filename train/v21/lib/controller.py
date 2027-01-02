"""Rule-based moonwalk controller (v5 = v2 controller + v5 options below): joint targets for every env from GaitFSM + measured state.

Hip / knee: IK of the FSM reference (planned, the same for every env).
Ankle (hard rule 12): target = phi_des - psi_w - (hip_meas - knee_meas) + I, per env and per leg, where
  phi_des  desired foot world pitch from the FSM (rolling model),
  psi_w    measured pelvis pitch, applied with the flat-loop weight w only (see below),
  I        flat-foot pitch integrator, also weighted by w.

Flat-foot pitch loop (ankle_mode 'flatloop', v2 default). A wheel foot that is flat touches the ground only on its
axle line, so its pitch is held by nothing but the ankle servo: in v1 it drooped about 1.5 deg toe-down (foot weight
in front of the axle + 0.7 deg ankle backlash + the pelvis pitch that 'hipknee' ignores), lowering its ankle by
~0.4 mm. The sliding leg was then shorter than the support leg and the robot leaned toward it by 0.3-0.75 deg,
lifting one wheel and one side of the toe pad (support polygon a triangle, margin < 0) and flipping the lean at every
role swap. While the desired plantarflexion is below `flat_on_deg` the loop uses the measured pelvis pitch and
integrates the measured foot-pitch error phi_des - (psi + hip - knee + ankle) into I. The foot pivots freely on its
axle, so this does not close the ground-coupled positive feedback that made v1's 'full' mode fall (v1 README 7):
toe and switch feet (pitch fixed by the ground) keep the 'hipknee' rule. w fades from 1 to 0 between `flat_on_deg`
and `flat_off_deg`; I decays with `decay_s` while w = 0.

Toe-stance pelvis-pitch loop (option, OFF by default: it made the robot fall at 5.0 s in a 60 s test, run
wheel_20261008-165558_v2b; J ran to its -3 deg limit. The toe pad resists only one way: plantarflexing further does
not pitch the pelvis back, it rolls the foot onto the pad tip, so the loop winds up). A toe-raised foot has its pitch fixed by the ground (pad face flat),
so an ankle error rotates the pelvis instead of the foot: psi = phi - (hip - knee) - ankle. Under the holding torque
(~0.05 N·m) the ankle sags tau/Kp + backlash/2 ~ 1 deg, and v1 / the first v2 run pitched the pelvis by ~-1.4 deg during
every slide. While the desired plantarflexion is above `toe_on_deg` the toe ankle target gets + wt * J with
J' = k_toe * wt * psi: with psi = J_needed - J this converges J to the sag (first order, time constant 1 / k_toe).
Note the sign: v1's 'full' mode subtracted psi in the target (target = phi - psi - hk), which for a ground-held foot
is positive feedback (v1 fell at 1.4 s); here the pelvis pitch drives a slow integral the other way.
Both integrators hold their value while their foot is in another state (the sag / droop repeats every stance), so the
next stance starts already compensated.

These loops use the IMU pelvis pitch, slowly (time constants 0.2 s), to put the joints where the kinematic plan wants
them (servo sag and backlash compensation); they are not a balance controller and do not move the CoM away from the
static plan. Stated with every result.

Feedback filter (option, OFF by default): a first-order low-pass (`filt_s`) on hip - knee and the pelvis pitch used
in the ankle target. With 30 ms it cut the ankle target jerk by 37 % but the lag let hip / knee errors through and
the lateral rocking came back (fewer than 4 contacts 7.4 % of the time vs 0.36 %; run wheel_20261008-170021_v2d).

v5 options (see __init__): toe-support ankle sag feedforward (`sag_ff_deg`, v5 default -0.6 deg via the tools),
pelvis pitch-rate damping (`pitch_kd`, failed: ankle oscillation), reference preview (`preview_s`, no effect) and
ILC (`ilc_gain`, worse); results in README.md.

v18 mode 'shankloop' (train/v18 stage 3). The servo dead band (stop-short 0.5-1.5 deg) and the 2 deg ankle play after
the encoder leave each joint off its target with a sign set by the last approach / load direction, so the whole robot
leans by several degrees either way (lean test: -3.6 deg; s3b start-up: +3 deg forward) and the CoM ends up 10-15 mm
from the static plan. Two slow integrators put the chain back on the plan:
  hip / knee   target = plan + Ie,  Ie' = k_enc * (plan - encoder),  |Ie| <= enc_limit   (dead-band compensation)
  flat ankle   target = phi - hk_plan + S,  S' = k_shank * w * (s_meas - s_plan),  |S| <= shank_limit
where s = psi + hip - knee is the shank world pitch (IMU + hip / knee encoders, nose-up > 0). A flat foot is held by
the ground, so its true ankle angle is -s: this sees the ankle play the encoder cannot. Sign: the body tipping forward
(s < s_plan) makes the ankle plantarflex, tilting the shank back (negative feedback; v1 'full' / v2-v9 'flatloop'
added -psi to the target, which follows the tilt: positive feedback through the ground). Toe / switch feet keep the
'hipknee' rule (+ sag_ff). S holds its value while its foot is not flat.

Other modes reproduce v1: 'hipknee' (no pelvis term, no integrator), 'planned' (no measurement), 'full' (pelvis term
on every foot).
"""
from __future__ import annotations

import math

import torch

from .env_cfg import ACTIVE_JOINTS
from .gait_fsm import GaitFSM

D2R = math.pi / 180.0


def pelvis_pitch(quat_xyzw: torch.Tensor) -> torch.Tensor:
    """Pitch about +X (rad, nose up > 0) from root quaternions (N, 4) in Isaac Lab 3.0 (x, y, z, w) order:
    the angle the body +Y axis is lifted toward +Z, atan2(R[2,1], R[1,1])."""
    x, y, z, w = quat_xyzw.unbind(-1)
    r21 = 2 * (y * z + x * w)
    r11 = 1 - 2 * (x * x + z * z)
    return torch.atan2(r21, r11)


class MoonwalkController:
    def __init__(self, fsm: GaitFSM, num_envs: int, device, ankle_mode: str = "flatloop", ki: float = 5.0,
                 flat_on_deg: float = 1.0, flat_off_deg: float = 4.0, decay_s: float | None = None,
                 i_limit_deg: float = 3.0, dt: float = 0.01, toe_loop: bool = False, k_toe: float = 5.0,
                 toe_on_deg: float = 14.0, toe_full_deg: float = 17.0, filt_s: float = 0.0,
                 psi_filt_s: float = 0.0, preview_s: float = 0.0,
                 ilc_gain: float = 0.0, ilc_bins: int = 100, ilc_lookahead_s: float = 0.02, ilc_limit_deg: float = 3.0,
                 sag_ff_deg: float = 0.0, pitch_kd: float = 0.0, kd_filt_s: float = 0.02, kd_limit_deg: float = 2.0,
                 load_on_deg: float = 10.0, load_full_deg: float = 14.0,
                 num_envs_hint: int | None = None, k_enc: float = 3.0, enc_limit_deg: float = 2.5,
                 k_shank: float = 3.0, shank_limit_deg: float = 4.0, ankle_enc: bool = False,
                 shank_toe: bool = False, toe_limit_deg: float = 1.5, flat_meas: float = 0.0,
                 hip_psi_k: float = 0.0, hip_psi_lim_deg: float = 2.0, hip_psi_kd: float = 0.0):
        assert ankle_mode in ("flatloop", "hipknee", "planned", "full", "shankloop"), ankle_mode
        self.fsm, self.mode, self.dt = fsm, ankle_mode, dt
        self.ki, self.on, self.off = ki, flat_on_deg * D2R, flat_off_deg * D2R
        self.decay, self.ilim = decay_s, i_limit_deg * D2R
        self.idx = {j: i for i, j in enumerate(ACTIVE_JOINTS)}
        self.I = {s: torch.zeros(num_envs, device=device) for s in ("L", "R")}
        self.J = {s: torch.zeros(num_envs, device=device) for s in ("L", "R")}
        self.toe_loop, self.k_toe = toe_loop and ankle_mode == "flatloop", k_toe
        self.toe_on, self.toe_full = toe_on_deg * D2R, toe_full_deg * D2R
        # first-order low-pass on the measured feedback (hip - knee per leg, pelvis pitch): the 0.088 deg quantisation
        # and backlash ripple of the measured joints otherwise pass straight into the ankle target
        self.alpha = 1.0 if not filt_s else dt / (filt_s + dt)
        # v5: reference preview. The servo acts on its target 5-10 ms late (bus + latency) and then lags it (PD with
        # Kp 4 N·m/rad): at 150 deg/s that is 0.75-1.5 deg behind during a swap. Commanding the plan `preview_s` ahead
        # cancels most of it; the ankle correction still uses the joints measured now.
        self.preview = preview_s
        # v5: iterative learning compensation (ILC). Servo compliance (holding torque / Kp ~ 1 deg + backlash) and lag
        # repeat at the same point of every cycle; the sag of the new toe-support ankle as the weight lands on it pitched
        # the whole robot forward 1.5-2 deg at every swap (v5 decomposition). Per joint and per cycle bin, the mean
        # tracking error (measured - planned target) is learned (corr -= gain * error) and added to the target
        # `ilc_lookahead_s` early. Ankles learn only outside the flat-foot loop (weight 1 - w). |corr| <= limit.
        self.ilc_gain, self.ilc_bins, self.ilc_look = ilc_gain, ilc_bins, ilc_lookahead_s
        self.ilc_lim = ilc_limit_deg * D2R
        self.corr = torch.zeros(num_envs, ilc_bins, 6, device=device)
        self._prev = None                                      # (bin, planned target, ankle weights) of the last step
        # v5: toe-support ankle sag feedforward and pelvis pitch-rate damping. A foot whose plantarflexion is past the
        # switch angle has its pitch held by the ground (pad), so its ankle sets the body pitch: psi = phi - hk - ankle.
        # As the weight lands on the new toe support its ankle sags ~+1.5 deg (holding torque / Kp + backlash) and the
        # whole robot pitches forward 1.5-2 deg within 0.2 s: the hip moves forward ~5 mm, the measured pelvis stops or
        # moves forward although the plan never does (v5 decomposition: body pitch -30 mm/s, joints +18, foot +3.7).
        #   sag_ff_deg  open-loop offset added to that ankle target (negative = more plantarflexion), weight wl
        #   pitch_kd    ankle target += wl * pitch_kd * d(psi)/dt (s), d(psi)/dt low-passed with kd_filt_s, the term
        #               clamped to +-kd_limit_deg. Sign: ankle up -> psi down, so this opposes the pitch rate (negative
        #               feedback; v1's 'full' mode used -psi, i.e. positive feedback through the ground). Rate only,
        #               no integral (the v2 toe integral wound up and fell).
        # wl ramps 0 -> 1 between load_on_deg (pad edge touches) and load_full_deg of desired plantarflexion.
        self.sag_ff, self.pitch_kd = sag_ff_deg * D2R, pitch_kd
        self.kd_lim, self.lon, self.lfull = kd_limit_deg * D2R, load_on_deg * D2R, load_full_deg * D2R
        self.alpha_d = dt / (kd_filt_s + dt) if kd_filt_s else 1.0
        self.psi_prev, self.psi_rate = None, None
        self.alpha_psi = self.alpha if not psi_filt_s else dt / (psi_filt_s + dt)
        self.f_hk = {s: None for s in ("L", "R")}
        self.f_psi = None
        self.device = device
        # v18 shankloop
        self.k_enc, self.enc_lim = k_enc, enc_limit_deg * D2R
        self.k_shank, self.shank_lim = k_shank, shank_limit_deg * D2R
        self.ankle_enc = ankle_enc
        self.shank_toe, self.toe_lim = shank_toe, toe_limit_deg * D2R
        self.hip_psi_k, self.hip_psi_lim = hip_psi_k, hip_psi_lim_deg * D2R   # v18: both hips += k * pelvis pitch
        self.hip_psi_kd = hip_psi_kd          # v18 optimisation: + kd * d(psi)/dt (s), rate low-passed with kd_filt_s
        self.flat_meas = flat_meas      # v18 toe-gait search: flat ankle follows this share of the MEASURED hip-knee (rule 12)
        self.St = {s: torch.zeros(num_envs, device=device) for s in ("L", "R")}
        self.Ie = torch.zeros(num_envs, 6, device=device)
        self.S = {s: torch.zeros(num_envs, device=device) for s in ("L", "R")}

    def reset(self):
        for s in self.I:
            self.I[s].zero_()
            self.J[s].zero_()
            self.f_hk[s] = None
            self.S[s].zero_()
            self.St[s].zero_()
        self.Ie.zero_()
        self.f_psi = None
        self.psi_prev, self.psi_rate = None, None

    def flat_weight(self, theta: float) -> float:
        if self.mode not in ("flatloop", "shankloop"):
            return 0.0
        return float(min(1.0, max(0.0, (self.off - theta) / (self.off - self.on))))

    def toe_weight(self, theta: float) -> float:
        if not self.toe_loop:
            return 0.0
        return float(min(1.0, max(0.0, (theta - self.toe_on) / (self.toe_full - self.toe_on))))

    def load_weight(self, theta: float) -> float:
        return float(min(1.0, max(0.0, (theta - self.lon) / (self.lfull - self.lon))))

    def step(self, t: float, q: torch.Tensor, quat: torch.Tensor):
        """Targets (N, 6) in ACTIVE_JOINTS order from time t, measured joints q (N, 6) and root quaternions (N, 4)."""
        ref, info = self.fsm.reference(t + self.preview if t >= self.fsm.t_startup else t)
        plan = self.fsm.ik(ref)
        n = q.shape[0]
        psi_raw = pelvis_pitch(quat)
        self.f_psi = psi_raw if self.f_psi is None else self.f_psi + self.alpha_psi * (psi_raw - self.f_psi)
        psi = self.f_psi
        if self.psi_prev is None:
            self.psi_rate = torch.zeros_like(psi_raw)
        else:
            self.psi_rate = self.psi_rate + self.alpha_d * ((psi_raw - self.psi_prev) / self.dt - self.psi_rate)
        self.psi_prev = psi_raw
        tgt = torch.empty(n, 6, device=self.device)
        info["w"], info["I"] = {}, {}
        for s in ("L", "R"):
            qh, qk = plan[s]
            ih, ik_, ia = self.idx[f"{s}_hip_pitch"], self.idx[f"{s}_knee_pitch"], self.idx[f"{s}_ankle_pitch"]
            tgt[:, ih], tgt[:, ik_] = qh, qk
            phi = ref[s][2]
            if self.mode == "planned":
                tgt[:, ia] = phi - (qh - qk)
                continue
            hk_raw = q[:, ih] - q[:, ik_]
            self.f_hk[s] = hk_raw if self.f_hk[s] is None else self.f_hk[s] + self.alpha * (hk_raw - self.f_hk[s])
            hk = self.f_hk[s]
            if self.mode == "full":
                tgt[:, ia] = phi - psi - hk
                continue
            if self.mode == "shankloop":
                if "tgt_ik" not in info:
                    info["tgt_ik"] = torch.zeros(n, 6, device=self.device)
                info["tgt_ik"][:, ih], info["tgt_ik"][:, ik_], info["tgt_ik"][:, ia] = qh, qk, phi - (qh - qk)
                dh = 0.0
                if (self.hip_psi_k or self.hip_psi_kd) and t >= self.fsm.t_startup:
                    # v18 toe-gait search: pelvis-pitch feedback through both hips. Feet held by the floor, so
                    # pelvis = foot - hip + knee - ankle: nose up (psi > 0) -> more hip flexion tilts it back. The
                    # shank pitch psi + hip - knee is unchanged, so the flat-ankle shank loop does not see it.
                    # The hip encoder integrator tracks plan + dh, so it does not cancel the correction.
                    dh = (self.hip_psi_k * psi + self.hip_psi_kd * self.psi_rate).clamp(-self.hip_psi_lim, self.hip_psi_lim)
                    tgt[:, ih] = tgt[:, ih] + dh
                for j, qp in ((ih, qh + dh), (ik_, qk)):
                    self.Ie[:, j] = (self.Ie[:, j] + self.dt * self.k_enc * (qp - q[:, j])).clamp(-self.enc_lim, self.enc_lim)
                    tgt[:, j] = tgt[:, j] + self.Ie[:, j]
                w = self.flat_weight(info[f"theta_{s}"])
                hk_plan = qh - qk
                if w > 0:
                    self.S[s] = (self.S[s] + self.dt * self.k_shank * w * ((psi + hk) - hk_plan)).clamp(-self.shank_lim, self.shank_lim)
                hk_flat = hk_plan + self.flat_meas * (hk - hk_plan)
                tgt[:, ia] = phi - (w * hk_flat + (1.0 - w) * hk) + w * self.S[s]
                if self.sag_ff and t >= self.fsm.t_startup:
                    wl = self.load_weight(info[f"theta_{s}"])
                    tgt[:, ia] = tgt[:, ia] + wl * self.sag_ff
                    info.setdefault("wl", {})[s] = wl
                if self.shank_toe and w < 1.0:
                    # toe / switch foot: its pad holds the foot pitch, so the same shank-pitch error is corrected
                    # through its ankle too (own integrator St, own limit)
                    self.St[s] = (self.St[s] + self.dt * self.k_shank * (1.0 - w) * ((psi + hk) - hk_plan)
                                  ).clamp(-self.toe_lim, self.toe_lim)
                    tgt[:, ia] = tgt[:, ia] + (1.0 - w) * self.St[s]
                if self.ankle_enc and w < 1.0:
                    # toe / switch foot: the same encoder-error integrator as hip / knee (dead band), weight 1 - w;
                    # it holds while the foot is flat
                    self.Ie[:, ia] = (self.Ie[:, ia] + self.dt * self.k_enc * (1.0 - w) * (tgt[:, ia] - q[:, ia])
                                      ).clamp(-self.enc_lim, self.enc_lim)
                    tgt[:, ia] = tgt[:, ia] + (1.0 - w) * self.Ie[:, ia]
                info["w"][s], info["I"][s] = w, self.S[s]
                continue
            w = self.flat_weight(info[f"theta_{s}"])
            if w > 0:
                err = phi - (psi + hk + q[:, ia])                   # measured foot pitch error (filtered psi, hk)
                self.I[s] = self.I[s] + self.dt * self.ki * w * err
            elif self.decay:
                self.I[s] = self.I[s] * max(0.0, 1.0 - self.dt / self.decay)
            self.I[s] = self.I[s].clamp(-self.ilim, self.ilim)
            wt = self.toe_weight(info[f"theta_{s}"])
            if wt > 0:
                self.J[s] = (self.J[s] + self.dt * self.k_toe * wt * psi).clamp(-self.ilim, self.ilim)
            tgt[:, ia] = phi - w * psi - hk + w * self.I[s] + wt * self.J[s]
            if (self.sag_ff or self.pitch_kd) and t >= self.fsm.t_startup:
                wl = self.load_weight(info[f"theta_{s}"])
                if wl > 0:
                    d = (self.pitch_kd * self.psi_rate).clamp(-self.kd_lim, self.kd_lim)
                    tgt[:, ia] = tgt[:, ia] + wl * (self.sag_ff + d)
                info.setdefault("wl", {})[s] = wl
            info["w"][s], info["I"][s] = w, self.I[s]
            info.setdefault("wt", {})[s], info.setdefault("J", {})[s] = wt, self.J[s]
        info["tgt_plan"] = tgt.clone()                         # planned target before any learned correction
        if self.ilc_gain > 0 and info.get("tc") is not None and info["tc"] >= self.fsm.T:
            tgt = self._ilc(q, tgt, info)
        return tgt, info

    def _ilc(self, q, tgt0, info):
        T, nb = self.fsm.T, self.ilc_bins
        b_now = int((info["tc"] % T) / T * nb) % nb
        b_ahead = int(((info["tc"] + self.ilc_look) % T) / T * nb) % nb
        mask = torch.ones(6, device=self.device)
        for s in ("L", "R"):
            mask[self.idx[f"{s}_ankle_pitch"]] = 1.0 - info["w"].get(s, 0.0)
        if self._prev is not None:                             # error of the target sent last step, now measured
            pb, ptgt, pmask = self._prev
            err = q - ptgt
            self.corr[:, pb] = (self.corr[:, pb] - self.ilc_gain * pmask * err).clamp(-self.ilc_lim, self.ilc_lim)
        self._prev = (b_now, tgt0.clone(), mask)
        info["ilc_corr"] = self.corr[:, b_ahead].clone()
        return tgt0 + mask * self.corr[:, b_ahead]
