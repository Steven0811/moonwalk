"""v11: top-view animation of one gait cycle: feet, touching contact points, support polygon, CoM and ZMP.

    MOONWALK_STRUCTURE=r1 ~/Desktop/IsaacLab/_isaac_sim/python.sh tools/cycle_topview.py <runs/gait/...> \
        [--cycle 15] [--slow 3.33] [--fps 30]

Pure numpy + matplotlib, no simulator. Reads the run's trace.npz; contact points and polygon as tools/zmp_margin.py
(collision-primitive bottoms within 0.5 mm of the ground, lib/contact.py), ZMP from the same centred filter (LIPM,
50 ms moving averages around two central differences of the 100 Hz CoM). One steady cycle: cycle clock in
[k T, (k + 1) T), cycle 0 = slide_start with the left foot on its toe. Writes <run>/cycle_topview.mp4 (H.264).
"""
import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import matplotlib  # noqa: E402
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Polygon  # noqa: E402

from lib.contact import FootContacts, hull, margins4, quat_to_R  # noqa: E402
from lib.kinematics import Foot  # noqa: E402
from lib.snapshot import robot  # noqa: E402

p = argparse.ArgumentParser()
p.add_argument("run")
p.add_argument("--cycle", type=int, default=15, help="which cycle of the cycle clock (steady state)")
p.add_argument("--slow", type=float, default=10 / 3, help="slow-motion factor (video time / real time)")
p.add_argument("--fps", type=int, default=30)
a = p.parse_args()

run = Path(a.run)
z = np.load(run / "trace.npz", allow_pickle=True)
R = robot()
fc = FootContacts(R, "wheel")
ft = R["geometry"]["foot"]
h = Foot.from_robot(R, "wheel").h
# sole outline in the foot frame (mm): full width, heel end to toe tip, at the ground with the foot flat
hw = ft["width"] / 2
outline = np.array([[-hw, -ft["heel_length"], -h], [hw, -ft["heel_length"], -h],
                    [hw, ft["toe_length"], -h], [-hw, ft["toe_length"], -h]]) / 1000

t, tc, T = z["t"], np.nan_to_num(z["tc"], nan=-1.0), float(z["cycle"])
com = z["com"]
ma = lambda x, w: np.convolve(np.pad(x, (w // 2, w - 1 - w // 2), mode="edge"), np.ones(w) / w, "valid")
acc = np.stack([ma(np.gradient(ma(np.gradient(ma(com[:, k], 5), 0.01), 5), 0.01), 5) for k in range(2)], 1)
zmp = com[:, :2] - com[:, 2].mean() / 9.81 * acc
kf_names, kf_t = list(z["kf_names"]), np.asarray(z["kf_t"], float)

idx = np.where((tc >= a.cycle * T) & (tc < (a.cycle + 1) * T))[0]
if len(idx) < 10:
    sys.exit(f"cycle {a.cycle} not in the run (cycle clock up to {tc.max() / T:.1f} cycles)")


def frame_data(i):
    pts, feet = [], []
    for k in range(2):
        P = fc.points(z["feet"][i, k], z["foot_quat"][i, k], z["wheels"][i, k])
        pts += [q[:2] for Q in P.values() for q in Q[Q[:, 2] < 0.0005]]
        Rf = quat_to_R(z["foot_quat"][i, k])
        feet.append(((Rf @ outline.T).T + z["feet"][i, k])[:, :2])
    pts = np.array(pts)
    H = hull(pts) if len(pts) >= 3 else pts
    m = {k: np.nan_to_num(v, nan=-1.0) for k, v in margins4(H, zmp[i]).items()} if len(pts) >= 3 else {}
    return pts, H, feet, m


def phase_of(i):
    half = (tc[i] % (T / 2)) / (T / 2)
    k = int(np.searchsorted(kf_t, half, side="right")) - 1
    name = f"{kf_names[k]} -> {kf_names[min(k + 1, len(kf_names) - 1)]}"
    support = "L" if (tc[i] % T) < T / 2 else "R"
    return name, support


# fixed axes over the cycle (mm), origin at the cycle's start CoM
o = com[idx[0], :2]
allxy = np.concatenate([np.concatenate(frame_data(i)[2]) for i in idx[::10]] + [com[idx, :2], zmp[idx]])
lo, hi = (allxy - o).min(0) * 1000 - 12, (allxy - o).max(0) * 1000 + 12
mz = np.array([min(frame_data(i)[3].get("front", -1), frame_data(i)[3].get("back", -1),
                   frame_data(i)[3].get("left", -1), frame_data(i)[3].get("right", -1)) for i in idx]) * 1000

fig = plt.figure(figsize=(16, 9), dpi=100)
ax = fig.add_axes([0.04, 0.07, 0.42, 0.85])
bx = fig.add_axes([0.54, 0.55, 0.43, 0.35])
info = fig.add_axes([0.54, 0.07, 0.43, 0.40]); info.axis("off")
col = {"L": "#4C78A8", "R": "#F58518"}

import imageio_ffmpeg  # noqa: E402
out = run / "cycle_topview.mp4"
W, Hh = fig.canvas.get_width_height()
wr = imageio_ffmpeg.write_frames(str(out), (W, Hh), fps=a.fps, codec="libx264", pix_fmt_out="yuv420p",
                                 quality=9, macro_block_size=1)
wr.send(None)
n_out = int(round(len(idx) * 0.01 * a.slow * a.fps))
for f in range(n_out):
    j = min(len(idx) - 1, int(f / (a.fps * a.slow) / 0.01))
    i = idx[j]
    pts, H, feet, m = frame_data(i)
    name, sup = phase_of(i)
    ax.cla()
    for k, s in enumerate("LR"):
        th = float(z[f"theta_{s}"][i])                            # planned plantarflexion (rad)
        on_toe = th > 0.1
        ax.add_patch(Polygon((feet[k] - o) * 1000, closed=True, fc=col[s], alpha=0.10 if not on_toe else 0.22,
                             ec=col[s], lw=1.5, ls="-" if not on_toe else "--"))
        c = (z["feet"][i, k, :2] - o) * 1000
        ax.text(c[0], c[1] + 2, f"{s}\n{'toe' if on_toe else 'flat'} {np.degrees(th):.0f}\u00b0", ha="center", va="bottom", fontsize=10, color=col[s])
    if len(H) >= 3:
        ax.add_patch(Polygon((H - o) * 1000, closed=True, fc="#54A24B", alpha=0.25, ec="#2E7D32", lw=2))
    if len(pts):
        ax.plot(*((pts - o) * 1000).T, "k.", ms=7)
    tr = slice(idx[0], i + 1)
    ax.plot(*((com[tr, :2] - o) * 1000).T, color="#D62728", lw=1.2, alpha=0.6)
    ax.plot(*((zmp[tr] - o) * 1000).T, color="#1F77B4", lw=1.2, alpha=0.6)
    ax.plot(*((com[i, :2] - o) * 1000), "o", color="#D62728", ms=10, label="CoM (ground projection)")
    ax.plot(*((zmp[i] - o) * 1000), "X", color="#1F77B4", ms=10, label="ZMP (LIPM)")
    ax.set_xlim(lo[0], hi[0]); ax.set_ylim(lo[1], hi[1]); ax.set_aspect("equal")
    ax.set_xlabel("X [mm]  (+ = robot's right)"); ax.set_ylabel("Y [mm]  (+ = forward; moonwalk goes -Y)")
    ax.grid(alpha=0.3); ax.legend(loc="upper right", fontsize=9)
    ax.set_title("Top view: feet, touching contact points (black), support polygon (green)", fontsize=12)
    bx.cla()
    ph = (tc[idx] - a.cycle * T) / T
    bx.plot(ph, mz, color="#1F77B4", lw=2)
    bx.axhline(10, color="gray", ls="--", lw=1)
    for w in ([kf_t[3] / 2, 0.5], [0.5 + kf_t[3] / 2, 1.0]):
        bx.axvspan(*w, color="gray", alpha=0.15)
    bx.axvline(ph[j], color="k", lw=1)
    bx.set_xlim(0, 1); bx.set_ylim(0, max(30, np.nanmax(mz) + 2))
    bx.set_xlabel("cycle phase"); bx.set_ylabel("ZMP margin [mm]")
    bx.set_title("Minimum ZMP margin (dashed = 10 mm criterion, grey = role swap)", fontsize=11)
    info.cla(); info.axis("off")
    lines = [f"t = {t[i]:.2f} s   cycle phase {ph[j]:.3f}   (shown at 1/{a.slow:.2g} speed)",
             f"segment: {name}",
             f"cycle half: {'1st (L supports on its toe)' if (tc[i] % T) < T / 2 else '2nd (R supports on its toe)'}",
             "planned foot state: " + ", ".join(f"{s} {'toe' if z[f'theta_{s}'][i] > 0.1 else 'flat'}"
                                                f" ({np.degrees(z[f'theta_{s}'][i]):.0f}\u00b0)" for s in "LR"),
             f"contact points touching: {len(pts)}",
             f"ZMP margin  front {m.get('front', np.nan) * 1000:5.1f}  back {m.get('back', np.nan) * 1000:5.1f}  "
             f"left {m.get('left', np.nan) * 1000:5.1f}  right {m.get('right', np.nan) * 1000:5.1f} mm",
             f"run: {run.name}"]
    for r_, s_ in enumerate(lines):
        info.text(0.0, 0.95 - r_ * 0.13, s_, fontsize=12, family="monospace", transform=info.transAxes)
    fig.canvas.draw()
    img = np.asarray(fig.canvas.buffer_rgba())[..., :3]
    wr.send(np.ascontiguousarray(img))
wr.close()
print(f"[cycle_topview] cycle {a.cycle} ({t[idx[0]]:.2f}-{t[idx[-1]]:.2f} s), {n_out} frames at {a.fps} fps "
      f"({a.slow:.2g}x slow) -> {out}")
