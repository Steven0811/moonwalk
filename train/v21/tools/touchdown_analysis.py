"""v21 preparation: which resting leans does the mix4 plan allow while the toe pad lands (quasi-static, no Isaac Sim)?

    python3 tools/touchdown_analysis.py            # writes runs/touchdown/{report.md,rest_states.csv}

At every plan sample the joints are held and the whole robot is pitched as one rigid body on the floor (sagittal):
V(lean) = CoM height above the lowest contact point (wheels, toe-pad edges). The robot rests in the valley of V; the
barrier (ridge - valley, mm of CoM height) says how easily it tips out backward / forward. Optionally each ankle has
free after-encoder play of +-P deg: V is then minimised over it and the valley becomes a flat band of leans.
Lean: forward > 0, relative to the level pelvis of the plan. Planner: snapshot/fw (copy of the robot-side code).
Not modelled: dynamics, servo compliance / stop-short, pad and wheel compliance, left / right differences.
"""
import argparse
import csv
import math
import multiprocessing
import sys
from pathlib import Path

V = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(V / "snapshot" / "fw" / "firmware" / "host"))
import slow_gait as sg  # noqa: E402
import static_model as sm  # noqa: E402

G = 9.81
BATTERY_G = 430.86 - 414.87


def add_battery(y, z):
    sm.use_measured(True)
    sm.ELECTRONICS.append(("battery (epoch C, position assumed)", BATTERY_G, (0.0, y, z)))


def mix4():
    return sg.build_mixed_plan(D=40, theta=18, H=174, n=20, toe_on_axle="both", play_a=(0, 1, 2), play_b=(-2, -1, 0),
                               r_slide_play=(0, 1, 2), r_slide_blend_to=0.35)


def height(q, lean):
    legs, com, _ = sm.body(q, -lean)
    pts = [(z, f"{s}:{n}") for s, lg in legs.items() for n, (y, z) in lg["pts"].items()]
    z0 = min(pts)[0]
    return com[2] - z0, sorted(n for z, n in pts if z - z0 < 0.15)


TOL = 0.1
LEANS = [round(-8 + 0.1 * i, 2) for i in range(161)]


def band(job):
    """Free lean band: leans around the deepest minimum whose V is within TOL mm of it, and the barriers (mm) to
    fall out of it backward / forward. With ankle play V is minimised over both ankles on a 0.25-of-play grid; that
    grid leaves ripples < 0.1 mm, so separate minima inside the band are NOT reported as bistable states."""
    q0, play = job
    ds = (0.0,) if play == 0 else tuple(play * (k - 4) / 4 for k in range(9))
    h = [min(height({"L": (*q0["L"][:2], q0["L"][2] + a), "R": (*q0["R"][:2], q0["R"][2] + b)}, ln)[0]
             for a in ds for b in ds) for ln in LEANS]
    i0 = min((i for i in range(len(h)) if abs(LEANS[i]) <= 3), key=lambda i: h[i])
    lo = hi = i0
    while lo > 0 and h[lo - 1] - h[i0] < TOL:
        lo -= 1
    while hi < len(h) - 1 and h[hi + 1] - h[i0] < TOL:
        hi += 1
    return LEANS[lo], LEANS[hi], max(h[:i0 + 1]) - h[i0], max(h[i0:]) - h[i0]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--play", type=float, default=1.0, help="half width of the free ankle play (deg)")
    ap.add_argument("--battery-y", type=float, default=0.0)
    ap.add_argument("--battery-z", type=float, default=50.0)
    a = ap.parse_args()
    plan = mix4()                                   # the plan as it runs on the robot (planned WITHOUT the battery)
    add_battery(a.battery_y, a.battery_z)           # before the pool forks, so the workers see it
    out = V / "runs" / "touchdown"
    out.mkdir(parents=True, exist_ok=True)
    keys, jobs = [], []
    for st in plan["stages"]:
        n = len(st["samples"]) - 1
        for i, o in enumerate(st["samples"]):
            if "down" not in st["name"] and i % (2 if "slide" in st["name"] else 1) == 0:
                for play in (0.0, a.play):
                    keys.append((st["name"], round(i / n, 3), o["feet"]["L"][1], o["feet"]["R"][1], play))
                    jobs.append((o["q"], play))
    with multiprocessing.get_context("fork").Pool(min(12, multiprocessing.cpu_count() - 2)) as pool:
        res = pool.map(band, jobs, chunksize=2)
    with open(out / "rest_states.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["stage", "s", "L_toe_deg", "R_toe_deg", "ankle_play_half_deg", "band_back_deg", "band_fwd_deg",
                    "barrier_back_mm", "barrier_fwd_mm"])
        w.writerows([*k, *(round(x, 3) for x in r)] for k, r in zip(keys, res))
    D = dict(zip(keys, res))
    L = ["# Rest leans of the mix4 plan (18 deg, H 174 mm)", "", __doc__.split("\n\n")[2], "",
         f"Battery {BATTERY_G:.2f} g at (0, {a.battery_y}, {a.battery_z}) mm (ASSUMED). Barriers in mm of CoM height; band = "
         f"leans within {TOL} mm of the minimum.", "",
         f"| stage | s | toe L / R (°) | no play: barrier back / fwd | ±{a.play}° ankle play: free lean band (°) | barrier back / fwd |",
         "|---|---|---|---|---|---|"]
    for k in keys[::2]:
        r0, r1 = D[k], D[(*k[:4], a.play)]
        L.append(f"| {k[0]} | {k[1]:.2f} | {k[2]:.1f} / {k[3]:.1f} | {r0[2]:.2f} / {r0[3]:.2f} | {r1[0]:+.1f} … {r1[1]:+.1f} | "
                 f"{r1[2]:.2f} / {r1[3]:.2f} |")
    (out / "report.md").write_text("\n".join(L) + "\n")
    print("\n".join(L))


if __name__ == "__main__":
    main()
