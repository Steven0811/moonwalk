"""v21: §7.3 table of an opt_gait.py --eval run.   python3 tools/eval_report.py runs/opt/<name>/<eval>/eval.npz   (env 0 = the
controller). Per stage over all robots and cycles: lean peak-to-peak and max |lean - lean at stage start|; slide pre-check =
|lean at the slide start - lean at the start of the up stage before it| <= 1.5 deg (robot: servo_ui.py _slide_precheck)."""
import sys

import numpy as np

N = ["1 L down", "2 R up", "3 L slide", "1 R down", "2 L up", "3 R slide"]
o = np.load(sys.argv[1])
p2p, dev, st, fell = (o[k] for k in ("p2p", "dev", "start", "fell_at"))
S, R = p2p.shape[0], p2p.shape[2]
p2p, dev, st, fell = p2p[:, 0], dev[:, 0], st[:, 0], fell[0]
ok = np.arange(S)[:, None] < np.floor(fell)[None]
print(f"walked {int((fell >= S).sum())}/{R}; distance per cycle median {np.median(o['dist'][0]) / (S // 6):.0f} mm, p10-p90 "
      f"{np.percentile(o['dist'][0], 90) / (S // 6):.0f} ... {np.percentile(o['dist'][0], 10) / (S // 6):.0f}; torque rms (worst joint) "
      f"median {np.median(o['trms'][0]):.3f}, max {o['trms'][0].max():.3f} N·m")
print("| stage | p2p median | p2p p90 | p2p max | share p2p <= 2° | max dev p90 | dev < 3° (no guard) | pre-check passes |\n|---|---|---|---|---|---|---|---|")
for k in range(6):
    m = ok[k::6]
    a, d = p2p[k::6][m], dev[k::6][m]
    pc = ""
    if k % 3 == 2:
        q = np.abs(st[k::6] - st[k - 1::6])[m]
        pc = f"{np.mean(q <= 1.5) * 100:.0f} % (p90 {np.percentile(q, 90):.1f}°)"
    print(f"| {N[k]} | {np.median(a):.1f} | {np.percentile(a, 90):.1f} | {a.max():.1f} | {np.mean(a <= 2) * 100:.0f} % | "
          f"{np.percentile(d, 90):.1f} | {np.mean(d < 3) * 100:.1f} % | {pc} |")
