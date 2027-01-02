"""v18 stage 2: offline check of the 8 s plan through lib/slow_gait.py (pure numpy): static CoM margin (worse of
toe pad / front axle, lean nominal and +-1.5 deg) over start-up + 2 cycles at 100 Hz, joint ranges, joint speeds,
largest per-tick target step. Writes plan/<name>_timeline.md and runs/slow_plan/<name>_timeline.npz."""
import math, os, sys
from pathlib import Path
import numpy as np
VD = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(VD)); os.environ.setdefault("MOONWALK_STRUCTURE", "r1")
from lib.slow_gait import SlowGait
from lib.static_model import StaticModel
from lib.snapshot import robot, gait
name = sys.argv[1] if len(sys.argv) > 1 else "slow8"
g = SlowGait(robot(), gait(), name); sm = StaticModel(); D = math.pi / 180
lean = g.plan["lean_deg"]
ts = np.arange(0, g.t_startup + 2 * g.T + 1e-9, 0.01)
Q, M, stg = [], [], []
for t in ts:
    ref, info = g.reference(t); hk = g.ik(ref)
    q = {s: (hk[s][0], hk[s][1], ref[s][2] - (hk[s][0] - hk[s][1])) for s in "LR"}
    Q.append([q[s][j] for s in "LR" for j in range(3)])
    ms = []
    for dl in (0, -1.5, 1.5):
        ms.append(min(sm.evaluate((info["pelvis_y"], info["H"], 0.0), q, lean=(lean + dl) * D, toe_on_axle=ax)["margin"] for ax in (False, True)))
    M.append(ms); stg.append(info["phase"])
Q = np.array(Q) / D; M = np.array(M); stg = np.array(stg)
v = np.abs(np.diff(Q, axis=0)) / 0.01
out = VD / "runs" / "slow_plan"; out.mkdir(parents=True, exist_ok=True)
np.savez(out / f"{name}_timeline.npz", t=ts, q_deg=Q, margin=M, stage=stg)
J = ["L_hip", "L_knee", "L_ankle", "R_hip", "R_knee", "R_ankle"]
L = [f"# {name}: timeline check (tools/check_slow.py)", "",
     f"Start-up {g.t_startup} s + 2 cycles of {g.T} s at 100 Hz; static CoM margin, worse of toe pad / front axle; lean {lean} deg (nominal) and +-1.5 deg.", ""]
for s in ("startup", "rise", "slide", "lower", "flat"):
    k = stg == s
    if not k.any():
        continue
    L.append(f"- {s}: margin min {M[k, 0].min():.1f} mm nominal, {M[k].min():.1f} mm worst of the 3 leans")
L.append(f"- whole run: nominal min {M[:, 0].min():.1f} mm, worst-lean min {M.min():.1f} mm; cycle part only: {M[ts >= g.t_startup, 0].min():.1f} / {M[ts >= g.t_startup].min():.1f} mm")
L.append("- joint ranges (deg): " + ", ".join(f"{j} {Q[:, i].min():.1f}…{Q[:, i].max():.1f}" for i, j in enumerate(J)))
L.append("- peak joint speed (deg/s): " + ", ".join(f"{j} {v[:, i].max():.1f}" for i, j in enumerate(J)) + f"; largest per-tick step {np.abs(np.diff(Q, axis=0)).max():.3f} deg")
L.append(f"- ankle max {Q[:, [2, 5]].max():.1f} deg (soft limit 28)")
(VD / "plan" / f"{name}_timeline.md").write_text("\n".join(L) + "\n"); print("\n".join(L))
