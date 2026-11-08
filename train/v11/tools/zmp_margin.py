"""v6: dynamic (ZMP) margin vs static margin from a run_gait / play_rl trace. Pure numpy, no simulator.

    ~/Desktop/IsaacLab/_isaac_sim/python.sh tools/zmp_margin.py <runs/gait/...> [<run> ...]
    -> prints the summary, writes <run>/zmp_margin.csv (per steady control step: static and ZMP min margin, mm);
       runs of other versions are read only, their CSV goes to runs/analysis/<run>_zmp_margin.csv

ZMP by the linear inverted pendulum: zmp_xy = com_xy - (z_com / g) * com_acc_xy, com_acc = second difference of the
100 Hz CoM positions, each stage smoothed with a 50 ms moving average (servo ripple / quantisation is not body
motion). Support polygon = convex hull of the touching collision-primitive bottoms (as validate.py). Steady state only
(after the first cycle). Leg angular momentum is ignored; a contact-force CoP would be more accurate.
"""
import sys, numpy as np
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lib.contact import FootContacts, hull, margins4
from lib.snapshot import robot
fc = FootContacts(robot(), "wheel"); g = 9.81
ma = lambda x, w: np.convolve(np.pad(x, (w//2, w-1-w//2), mode='edge'), np.ones(w)/w, 'valid')
for r in sys.argv[1:]:
    z = np.load(r + '/trace.npz', allow_pickle=True); t = z['t']; T = float(z['cycle'])
    tc = np.nan_to_num(z['tc'], nan=-1.0); st = (t >= float(z['t_startup'])) & (tc >= T)
    com = z['com']; hz = com[:, 2].mean()
    # CoM acceleration from 100 Hz positions, smoothed 50 ms (servo ripple / quantisation is not body motion)
    acc = np.stack([ma(np.gradient(ma(np.gradient(ma(com[:, k], 5), 0.01), 5), 0.01), 5) for k in range(2)], 1)
    zmp = com[:, :2] - hz / g * acc                       # linear inverted pendulum (no angular momentum)
    ms, mz, sh, rows = [], [], [], []
    for i in np.where(st)[0]:
        pts = []
        for k in range(2):
            P = fc.points(z['feet'][i, k], z['foot_quat'][i, k], z['wheels'][i, k])
            for Q in P.values(): pts += [q[:2] for q in Q[Q[:, 2] < 0.0005]]
        if len(pts) < 3: continue
        H = hull(np.array(pts)); a = margins4(H, com[i, :2]); b = margins4(H, zmp[i])
        # v11: a point outside the hull can give nan from margins4 (no hull edge on its line): count it as outside
        ms.append(np.nan_to_num(min(a.values()), nan=-1.0)); mz.append(np.nan_to_num(min(b.values()), nan=-1.0)); sh.append(np.linalg.norm(zmp[i] - com[i, :2]))
        rows.append((t[i], np.mod(tc[i], T), ms[-1] * 1000, mz[-1] * 1000))
    ms, mz, sh = np.array(ms)*1000, np.array(mz)*1000, np.array(sh)*1000
    print(f"{r.split('/')[-1]:40s} T {T:g} s, CoM height {hz*1000:.0f} mm | acc RMS {np.sqrt((acc[st]**2).sum(1).mean()):.3f} m/s2, max {np.sqrt((acc[st]**2).sum(1)).max():.3f} | ZMP-CoM shift mean {sh.mean():.2f} p99 {np.percentile(sh,99):.2f} max {sh.max():.2f} mm | min margin static {ms.min():.1f} / ZMP {mz.min():.1f} mm, p1 {np.percentile(ms,1):.1f} / {np.percentile(mz,1):.1f}, time<10mm {100*(ms<10).mean():.2f} / {100*(mz<10).mean():.2f} %")
    # v6: per control step (steady state) -> <run>/zmp_margin.csv: t_s, cycle time, static and ZMP min margin (mm)
    # a run of another version is read only: its CSV goes to this version's runs/analysis/ instead (version rule 1)
    vdir = Path(__file__).resolve().parents[1]
    out = Path(r).resolve() / 'zmp_margin.csv'
    if vdir not in out.parents:
        out = vdir / 'runs' / 'analysis' / (Path(r).name + '_zmp_margin.csv')
        out.parent.mkdir(parents=True, exist_ok=True)
    print(f"  -> {out}")
    with open(out, 'w') as f:
        f.write('t_s,tcyc_s,static_mm,zmp_mm\n')
        for row in rows:
            f.write('%.2f,%.3f,%.3f,%.3f\n' % row)
