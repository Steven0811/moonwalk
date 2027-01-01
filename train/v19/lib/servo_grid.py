"""v18: per-environment servo-model parameters (one dict per env) for the fit / validation tools.

Keys: kp, kd, h_deg (half band), play_deg (full), tau_e_ms, tau_scale, omega_scale, armature, fric (PhysX joint
friction, ~N·m, tools/test_joint_friction.py), lat_ms (whole physics steps). Values may be per joint dicts
(full name or robot.yaml-style key)."""
import math

import torch

D = math.pi / 180


def apply_grid(env, grid):
    s = env.servo
    names = s.joint_names
    n = len(grid)
    dev = env.device

    def col(key, default, scale=1.0):
        out = torch.zeros(n, len(names), device=dev)
        for i, g in enumerate(grid):
            v = g.get(key, default)
            for jj, jn in enumerate(names):
                vv = v.get(jn, v.get(jn.split("_", 1)[1], default if not isinstance(default, dict) else 0.0)) \
                    if isinstance(v, dict) else v
                out[i, jj] = float(vv) * scale
        return out
    if any("kp" in g for g in grid):
        s.kp = col("kp", 4.0)
    if any("kd" in g for g in grid):
        s.kd = col("kd", 0.04)
    if any("h_deg" in g for g in grid):
        s.half_backlash = col("h_deg", 0.25, D)
    if any("play_deg" in g for g in grid):
        s.play_half = col("play_deg", 0.0, D / 2)
    if any("tau_e_ms" in g for g in grid):
        s.tau_e = col("tau_e_ms", 0.0, 1e-3)
    if any("tau_scale" in g for g in grid):
        s.tau_scale = col("tau_scale", 1.0)
    if any("omega_scale" in g for g in grid):
        s.omega_scale = col("omega_scale", 1.0)
    if any("armature" in g for g in grid):
        arm = col("armature", 4e-4)
        jids = [env.robot.joint_names.index(jn) for jn in names]
        env.robot.write_joint_armature_to_sim_index(armature=arm, joint_ids=jids)
    if any("sfric" in g for g in grid):                 # v18 servo-output friction (lib/servo_model.py), N·m
        s.fric = col("sfric", 0.0)
    if any("hf_deg" in g for g in grid):                # friction given as a stop-short band: fric = Kp * hf
        s.fric = s.kp * col("hf_deg", 0.0, D)
    if any("fric" in g for g in grid):                  # PhysX joint friction (static = dynamic), ~N·m (measured
        fr = col("fric", 0.0)                            # tools/test_joint_friction.py)
        jids = [env.robot.joint_names.index(jn) for jn in names]
        env.robot.write_joint_friction_coefficient_to_sim_index(joint_friction_coeff=fr,
                                                                joint_dynamic_friction_coeff=fr, joint_ids=jids)
    if any("lat_ms" in g for g in grid):
        lat = torch.tensor([int(round(g.get("lat_ms", 7))) for g in grid], device=dev)
        assert int(lat.max()) <= s._hist.shape[0] - 1, "lat_ms above the configured max latency"
        s._lag = lat
        s.reset = lambda env_ids, _l=lat: None              # keep the per-env latency through resets
