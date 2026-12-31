"""v11: how good is the LIPM ZMP? Compares it with the full multibody ZMP and the contact CoP of the same run.

    MOONWALK_STRUCTURE=r1 ~/Desktop/IsaacLab/_isaac_sim/python.sh tools/zmp_dynamics.py <runs/gait/... recorded with
        play_rl.py --log-dyn>

Pure numpy, no simulator. Four ZMP estimates per control step, all smoothed with the same centred filter chain as
tools/zmp_margin.py (5-sample moving averages around central differences of the 100 Hz samples):
  lipm   tools/zmp_margin.py: c_xy - z_mean / g * c_xy''           (point mass at constant height)
  full   multibody ZMP about the ground plane: every body's mass m_i at its CoM r_i with f_i = m_i (r_i'' + g z),
         plus its spin angular momentum H_i = R_i I_i R_i^T w_i:
           p_x = (sum(r_x f_z - r_z f_x) - sum Hdot_y) / sum f_z,   p_y = (sum(r_y f_z - r_z f_y) + sum Hdot_x) / sum f_z
  orbit  as full without the Hdot terms (the legs' motion relative to the CoM and the vertical accelerations only)
  cop    centre of pressure of the ground contacts: sum(F_z p) / sum F_z over the feet and wheel bodies (contact
         sensors filtered to the ground plane; contact_pos_w is the unweighted mean contact point per body)
The support polygon and the margin definition are tools/zmp_margin.py's. Steady state only (after the first cycle).
"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lib.contact import FootContacts, hull, margins4, quat_to_R  # noqa: E402
from lib.snapshot import robot  # noqa: E402

run = Path(sys.argv[1])
z = np.load(run / "trace.npz", allow_pickle=True)
g, dt = 9.81, 0.01
ma = lambda x, w=5: np.convolve(np.pad(x, (w // 2, w - 1 - w // 2), mode="edge"), np.ones(w) / w, "valid")
ma_n = lambda X: np.apply_along_axis(ma, 0, X)                  # moving average along time of any array
d1 = lambda X: ma_n(np.gradient(ma_n(X), dt, axis=0))           # smoothed first derivative (one stage of the chain)

t, tc, T = z["t"], np.nan_to_num(z["tc"], nan=-1.0), float(z["cycle"])
st = (t >= float(z["t_startup"])) & (tc >= T)
m = z["dyn_mass"]                                                # (B,)
r = z["dyn_pos"]                                                 # (N, B, 3) body CoMs
acc = d1(d1(r))                                                  # same chain as the LIPM CoM acceleration
f = m[None, :, None] * (acc + np.array([0.0, 0.0, g]))            # (N, B, 3)
I_b = z["dyn_inertia"].reshape(-1, 3, 3)                          # body-frame inertia about the CoM (kg m^2)
Rm = np.array([[quat_to_R(q) for q in qs] for qs in z["dyn_quat"]])   # Isaac Lab 3 quats are (x, y, z, w), as lib/contact.py
H = np.einsum("nbij,bjk,nblk,nbl->nbi", Rm, I_b, Rm, z["dyn_w"])  # R I R^T w
Hd = d1(H).sum(1)                                                 # (N, 3)
fz = f[..., 2].sum(1)
orbit_x = ((r[..., 0] * f[..., 2] - r[..., 2] * f[..., 0]).sum(1)) / fz
orbit_y = ((r[..., 1] * f[..., 2] - r[..., 2] * f[..., 1]).sum(1)) / fz
zmp = {"orbit": np.stack([orbit_x, orbit_y], 1),
       "full": np.stack([orbit_x - Hd[:, 1] / fz, orbit_y + Hd[:, 0] / fz], 1)}
com = z["com"]
acc_c = np.stack([ma(np.gradient(ma(np.gradient(ma(com[:, k]), dt)), dt)) for k in range(2)], 1)
zmp["lipm"] = com[:, :2] - com[:, 2].mean() / g * acc_c
cp = z["cp"]                                                      # (N, S, 6): F(3), mean contact point(3)
Fz = np.abs(cp[..., 2])
P = np.nan_to_num(cp[..., 3:5])
w = Fz.sum(1)
cop = (Fz[..., None] * P).sum(1) / np.where(w > 1e-6, w, np.nan)[:, None]
zmp["cop"] = ma_n(cop)
# measured 2026-11-03: the foot bodies' contact_pos_w is a fixed point of the foot (0, 19, -22.55 mm in the foot frame,
# std 0) whatever touches; the wheels' is right (under the wheel centre within 0.06 mm). cop_pad keeps the sensor
# forces but puts each foot's force at the mean of its touching toe-pad corner points (lib/contact.py geometry)
fc = FootContacts(robot(), "wheel")
Pp = P.copy()
for i in range(len(t)):
    for k in range(2):
        Q = fc.points(z["feet"][i, k], z["foot_quat"][i, k])["toe_pad"]
        on = Q[:, 2] < 0.0005
        if on.any():
            Pp[i, k] = Q[on, :2].mean(0)
zmp["cop_pad"] = ma_n((Fz[..., None] * Pp).sum(1) / np.where(w > 1e-6, w, np.nan)[:, None])

names = ["lipm", "orbit", "full", "cop", "cop_pad"]
marg = {k: [] for k in names}
rows = []
for i in np.where(st)[0]:
    pts = []
    for k in range(2):
        Q = fc.points(z["feet"][i, k], z["foot_quat"][i, k], z["wheels"][i, k])
        pts += [q[:2] for Qz in Q.values() for q in Qz[Qz[:, 2] < 0.0005]]
    Hh = hull(np.array(pts))
    for k in names:
        marg[k].append(np.nan_to_num(min(margins4(Hh, zmp[k][i]).values()), nan=-1.0) * 1000)
    rows.append((t[i], np.mod(tc[i], T)))
marg = {k: np.array(v) for k, v in marg.items()}
tt = np.array(rows)
sw = ((tt[:, 1] / T) % 0.5) > 0.42 * 1.0                          # role-swap window of each half (transfer .. end)

print(f"{run.name}: {st.sum()} steady steps, CoM height {com[:, 2].mean() * 1000:.0f} mm, "
      f"total contact force / weight = {np.nanmedian(w[st]) / (m.sum() * g):.3f}")
print(f"{'estimate':8s} | margin min    p1   <10mm | vs full: ZMP distance mean  p99  max [mm] | swap: mean  p99")
for k in names:
    dz = np.linalg.norm(zmp[k][st] - zmp["full"][st], axis=1) * 1000
    print(f"{k:8s} | {marg[k].min():6.1f} {np.percentile(marg[k], 1):6.1f} {100 * (marg[k] < 10).mean():6.2f}% "
          f"|           {dz.mean():6.2f} {np.percentile(dz, 99):6.2f} {dz.max():6.2f}"
          f"      | {dz[sw].mean():6.2f} {np.percentile(dz[sw], 99):6.2f}")
for k in names:
    dm = marg[k] - marg["full"]
    print(f"margin {k:5s} - full: mean {dm.mean():+.2f}  p1 {np.percentile(dm, 1):+.2f}  p99 {np.percentile(dm, 99):+.2f} mm")
np.savez(run / "zmp_dynamics.npz", t=tt[:, 0], tcyc=tt[:, 1], **{f"zmp_{k}": zmp[k][st] for k in names},
         **{f"margin_{k}": marg[k] for k in names})
print(f"  -> {run / 'zmp_dynamics.npz'}")
