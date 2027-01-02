"""v21: export an optimised controller for the robot side: plan table + constants (npz) and a numpy-only controller, and
check it against lib/gait_ctrl.py (torch).   ./run.sh tools/export_ctrl.py runs/opt/<name>/best.json handoff/slow_ctrl_8s   (no simulation)
Second argument: package folder (holds slow_ctrl.py). Writes params.npz and test_vectors.npz there.
"""
import json
import os
import sys
from pathlib import Path

import numpy as np
import torch

V = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(V), str(Path(sys.argv[2]).resolve())]
os.environ.setdefault("MOONWALK_STRUCTURE", "r1")
from lib.gait_ctrl import EXTRA, NAMES, GaitCtrl  # noqa: E402
from slow_ctrl import SlowCtrl  # noqa: E402

src = Path(sys.argv[1])
d = json.loads(src.read_text())
x = np.array([d["x"].get(n, EXTRA.get(n, (None,))[0]) for n in NAMES], float)
c = GaitCtrl(x[None], d["T"], "cpu")
NG = c.pel.shape[1]
tab = np.zeros((6, NG, 6))                     # hip, knee (deg) L R and foot pitch phi (deg) L R, offsets included
for k in range(6):
    for i in range(NG):
        h, kn, phi = c.plan(k, i / (NG - 1))
        tab[k, i] = [h[0, 0], kn[0, 0], h[0, 1], kn[0, 1], phi[0], phi[1]]
name = src.parent.name
f = Path(sys.argv[2]) / "params.npz"
np.savez(f, source=str(src), table=tab, bias=x[18:30].reshape(2, 6), T=np.array(d["T"]), kp=x[30], kd=x[31], ki=x[32], lean_ref=x[33], u_max=c.u_max,
         u_rate=c.u_rate, share=(1 - (1 - c.wb[0]) * c.back).numpy())
r = SlowCtrl(f)
rng = np.random.default_rng(0)
n = int(2 * sum(d["T"]) / 0.02)
E, Ln, Rt, out, err = [], [], [], [], 0.0
lean = -1.0
for i in range(n):
    lean += 0.2 * rng.standard_normal() - 0.02 * (lean + 1)
    rate = 5 * rng.standard_normal()
    h, kn, phi = c.plan(*c.where(i * 0.02))
    enc = np.array([h[0, 0], kn[0, 0], 0, h[0, 1], kn[0, 1], 0]) + rng.standard_normal(6)
    a, _, _ = c.command(i * 0.02, torch.tensor(enc[None], dtype=torch.float32), torch.tensor([lean], dtype=torch.float32),
                        torch.tensor([rate], dtype=torch.float32))
    b = r.step(i * 0.02, enc, lean, rate, 0.02)
    err = max(err, float(np.abs(a[0].numpy() - b).max()))
    E.append(enc), Ln.append(lean), Rt.append(rate), out.append(b)
np.savez(Path(sys.argv[2]) / "test_vectors.npz", t=np.arange(n) * 0.02, enc=E, lean=Ln, rate=Rt, cmd=out)
print("wrote", f, f"| max |torch - numpy| {err:.4f} deg over {n} steps")
assert err < 0.05
