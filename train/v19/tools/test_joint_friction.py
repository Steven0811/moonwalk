"""v18: measure what PhysX joint friction means (root CLAUDE.md general rule 1): hung robot, servo torque off,
hip held at +30° then released; each env has a different static = dynamic friction value on all active joints.
Prints the hip angle after 1 s and the gravity torque at release (from a frictionless env's initial acceleration)."""
from _boot import finish_args, parser

p = parser(__doc__.splitlines()[0])
p.add_argument('--zero-g', action='store_true')
a = finish_args(p)
from isaaclab.app import launch_simulation  # noqa: E402
import math  # noqa: E402
import torch  # noqa: E402
from lib.env import MoonwalkEnv  # noqa: E402
from lib.env_cfg import ACTIVE_JOINTS, MoonwalkEnvCfg  # noqa: E402

MU = [0.0, 0.002, 0.005, 0.01, 0.02, 0.05, 0.1, 0.3]
import sys  # noqa: E402
ZERO_G = "--zero-g" in sys.argv


def main():
    cfg = MoonwalkEnvCfg(); cfg.fix_root = True; cfg.scene.num_envs = len(MU); cfg.latency_ms = (1, 1)
    if ZERO_G:
        cfg.sim.gravity = (0.0, 0.0, 0.0)
    cfg.finalize()
    with launch_simulation(cfg.sim, a):
        env = MoonwalkEnv(cfg); env.reset()
        s = env.servo; r = env.robot
        jids = [r.joint_names.index(j) for j in s.joint_names]
        D = math.pi / 180
        q = {j: 0.0 for j in ACTIVE_JOINTS}; q["L_hip_pitch"] = 30 * D
        tgt = env.set_pose(q, (0, 0, 0.5))
        for _ in range(30):
            env.step(tgt)                                  # hold with the servo
        s.kp = torch.zeros_like(s.kp); s.kd = torch.zeros_like(s.kd)
        if ZERO_G:                                     # constant 0.03 N·m on the hip instead of gravity
            hj = s.joint_names.index("L_hip_pitch")
            orig = s.compute
            def const(*args, **kw):
                out = orig(*args, **kw)
                out.joint_efforts[:, hj] = 0.03
                return out
            s.compute = const
        mu = torch.tensor(MU, device=env.device).unsqueeze(1).repeat(1, len(jids))
        r.write_joint_friction_coefficient_to_sim_index(joint_friction_coeff=mu, joint_dynamic_friction_coeff=mu,
                                                        joint_ids=jids)
        h = r.joint_names.index("L_hip_pitch")
        q0 = r.data.joint_pos.torch[:, h].clone()
        env.sim.step(render=False); env.scene.update(env.physics_dt)
        acc = (r.data.joint_vel.torch[:, h]) / env.physics_dt
        for _ in range(100):
            env.step(tgt)
        q1 = r.data.joint_pos.torch[:, h]
        for i, m in enumerate(MU):
            print(f"[fric] mu {m:6.3f}: hip {float(q0[i]) / D:6.2f} -> {float(q1[i]) / D:7.2f} deg after 1 s; "
                  f"initial acc {float(acc[i]):8.1f} rad/s^2", flush=True)


if __name__ == "__main__":
    main()
