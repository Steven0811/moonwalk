"""v18 stage 0: check that the simulation uses the MEASURED mass of the robot as built (snapshot mass override).

    env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_SHLVL -u VIRTUAL_ENV \
        ~/Desktop/IsaacLab/isaaclab.sh -p ~/Desktop/moonwalk/train/v18/tools/check_mass.py --structure r1

Reads masses and body CoMs from the PhysX view through the v18 ArticulationCfg (lib/env.py), Isaac Sim PhysX dt 1 ms,
1 env, robot teleported into the air with the pelvis level (one physics step so the body poses refresh).
Checks:
  1 total mass = snapshot/measurements.yaml (414.87 g) within 0.1 g; per link = snapshot USD MASS_OVERRIDE.yaml
  2 CoM against the scale test (measurements.yaml `com`, firmware/HANDBACK.md §3.3): one axle pair on the scale,
    front share = (CoM_y - rear axle y) / axle span. The robot was measured leaning by the IMU angle; the lean is the
    play at the ankle (HANDBACK §3.6), so everything above the feet is rotated about the ankle axes by that angle.
    Pass: |CoM_y(sim, with the measured lean) - CoM_y(scale)| <= 1.2 mm (HANDBACK: the model matched within
    ~1.2 mm), zero pose (lean +0.65 deg, scale front share 0.609) and stand pose (lean -3.4 deg, share 0.271).
Writes runs/check_mass/check_mass.txt.
"""
import math

from _boot import VDIR, finish_args, parser

p = parser(__doc__.splitlines()[0])
a = finish_args(p)

from isaaclab.app import launch_simulation  # noqa: E402

import torch  # noqa: E402
import yaml  # noqa: E402

from lib.env import MoonwalkEnv  # noqa: E402
from lib.env_cfg import ACTIVE_JOINTS, MoonwalkEnvCfg  # noqa: E402

FEET = ("L_foot", "R_foot", "L_wheel", "R_wheel", "L_rear_wheel", "R_rear_wheel")


def main():
    snap = VDIR / "snapshot"
    meas = yaml.safe_load((snap / "measurements.yaml").read_text())
    usd = sorted((snap / "usd").glob("*_measured_*g"))
    assert len(usd) == 1, usd
    ovr = yaml.safe_load((usd[0] / "MASS_OVERRIDE.yaml").read_text())
    ma = meas["mass"]
    total_meas = 430.86          # v21: epoch C weight with the battery (GAIT_SMOOTHING_BRIEF §2)
    cfg = MoonwalkEnvCfg()
    cfg.variant = a.variant
    cfg.finalize()
    rows, ok = [], True
    with launch_simulation(cfg.sim, a):
        env = MoonwalkEnv(cfg)
        env.reset()
        r = env.robot
        names = r.body_names
        m = r.data.body_mass.torch[0].cpu().double() * 1e3                      # g
        tot = float(m.sum())
        c1 = abs(tot - total_meas) <= 0.1 and abs(tot - ovr["usd_total_g_after"]) <= 0.05
        mb = float(m[names.index("base_link")])
        c1 = c1 and abs(mb - ovr["base_link_new"]["mass_g"]) <= 0.01
        ok &= c1
        rows.append(f"[{'PASS' if c1 else 'FAIL'}] total {tot:.2f} g (measured {total_meas:.2f} g, USD {ovr['usd_total_g_after']} g); "
                    f"base_link {mb:.2f} g (override {ovr['base_link_new']['mass_g']} g); per link: "
                    + ", ".join(f"{n} {float(x):.2f}" for n, x in zip(names, m)))

        def com_case(q: dict, lean_deg: float):
            env.set_pose(q, (0.0, 0.0, 0.6))
            env.sim.step(render=False)
            env.scene.update(dt=env.physics_dt)
            o = env.scene.env_origins[0].cpu().double()
            pc = r.data.body_com_pos_w.torch[0].cpu().double() - o                 # (B, 3) world
            pl = r.data.body_link_pos_w.torch[0].cpu().double() - o
            ank = (pl[names.index("L_foot")] + pl[names.index("R_foot")]) / 2
            fa = (pl[names.index("L_wheel")] + pl[names.index("R_wheel")]) / 2
            ra = (pl[names.index("L_rear_wheel")] + pl[names.index("R_rear_wheel")]) / 2
            th = math.radians(lean_deg)                                             # forward lean +: top moves +y
            P = pc.clone()
            for i, n in enumerate(names):
                if n not in FEET:
                    dy, dz = P[i, 1] - ank[1], P[i, 2] - ank[2]
                    P[i, 1] = ank[1] + dy * math.cos(th) + dz * math.sin(th)
                    P[i, 2] = ank[2] - dy * math.sin(th) + dz * math.cos(th)
            com0 = (m[:, None] * pc).sum(0) / m.sum()
            com = (m[:, None] * P).sum(0) / m.sum()
            span = float(fa[1] - ra[1])
            share = float(com[1] - ra[1]) / span
            return {"com_level_mm": [round(float(x) * 1e3, 2) for x in (com0 - torch.tensor([0, 0, 0.6]).double())],
                    "com_y_ahead_of_rear_axle_mm": round(float(com[1] - ra[1]) * 1e3, 2),
                    "axle_span_mm": round(span * 1e3, 2), "front_share": round(share, 3),
                    "com_height_above_axles_mm": round(float(com[2] - (fa[2] + ra[2]) / 2) * 1e3, 1)}

        zero = {j: 0.0 for j in ACTIVE_JOINTS}
        # v21 fix: the scale test used the cad/v7 standing pose; gait.standing has been the 8 s gait pose since v18 stage 2
        from lib.env import standing_pose
        g7 = dict(env.gait_yaml, standing=env.gait_yaml["standing_cad_v7"])
        stand = {j: float(standing_pose(env.robot_yaml, g7, "wheel")[0][j]) for j in ACTIVE_JOINTS}
        sc = meas["com"]
        for label, q, lean, share_meas in (("zero pose", zero, 0.65, sc["zero_pose"]["front_share_corrected"]),
                                           ("stand pose", stand, -3.4, sc["standing_corrected"]["front_share"])):
            res = com_case(q, lean)
            lvl = com_case(q, 0.0)
            dy = (res["front_share"] - share_meas) * res["axle_span_mm"]
            c = abs(dy) <= 1.2
            ok &= c
            rows.append(f"[{'PASS' if c else 'FAIL'}] {label}, lean {lean:+.2f} deg: sim front share {res['front_share']:.3f} "
                        f"vs scale {share_meas:.3f} -> CoM y diff {dy:+.2f} mm (criterion |.| <= 1.2); "
                        f"CoM {res['com_y_ahead_of_rear_axle_mm']} mm ahead of the rear axle, span {res['axle_span_mm']} mm, "
                        f"height {res['com_height_above_axles_mm']} mm; without the lean: share {lvl['front_share']:.3f}, "
                        f"CoM (pelvis frame, level) {lvl['com_level_mm']} mm")
        # written inside the launch context: leaving it ends the process
        head = (f"check_mass v18 (snapshot {usd[0].name}) backend Isaac Sim PhysX dt 1 ms, 1 env, robot in the air, "
                f"pelvis level, lean applied about the ankle axes: {'PASS' if ok else 'FAIL'}")
        out = VDIR / "runs" / "check_mass"
        out.mkdir(parents=True, exist_ok=True)
        (out / "check_mass.txt").write_text("\n".join([head] + rows) + "\n")
        print("\n".join([head] + rows), flush=True)


if __name__ == "__main__":
    main()
