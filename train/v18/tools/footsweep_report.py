"""v18 foot sweep: collect the runs runs/gait/wheel_*_fs_<variant>_<gait>_<T> into a table, score and charts.

Score = the largest bearing drag T per axle (mN·m, 4 clutches, same T front and rear) at which the gait still walks,
with every lower T on the ladder walking too. "Walks" (as the bearing-drag study): stands 60 s, slide ≥ 58.5 mm
(90 % of 65), left/right symmetry < 10 %, support-foot forward slip < 6.5 mm (10 % of the step).

Pure numpy / matplotlib (Isaac Sim's bundled Python):
    env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV ~/Desktop/IsaacLab/_isaac_sim/python.sh tools/footsweep_report.py
Writes runs/footsweep/report.md, results.json and the charts in runs/footsweep/.
"""
from __future__ import annotations

import glob
import json
import re
from pathlib import Path

import numpy as np

VD = Path(__file__).resolve().parents[1]
FS = VD / "runs" / "footsweep"
LADDER = [0.25, 0.5, 0.75, 1.0, 1.5, 2.0]


def metrics(d: Path) -> dict:
    s = json.loads((d / "summary.json").read_text())
    a = (d / "acceptance.md").read_text() if (d / "acceptance.md").exists() else ""

    def g(pat, default=float("nan")):
        m = re.search(pat, a)
        return float(m.group(1)) if m else default
    out = {"fell": bool(s["fell"]), "survived_s": float(s["survived_s"]), "back_mm": float(s["backward_distance_mm"]),
           "slide_mm": g(r"Distance per slide[^|]*\| ([-\d.]+) mm mean"), "sym_pct": g(r"→ ([\d.]+) %;"),
           "slip_fwd_mm": g(r"forward max ([\d.]+) mm, backward"),
           "margin_min": g(r"slide: min ([-\d.]+)"), "margin_p5": g(r"slide: min [-\d.]+, p5 ([-\d.]+)")}
    m = re.search(r"pelvis pitch mean [-+\d.]+°, range ([-+\d.]+) … ([-+\d.]+)°", a)
    out["pitch_lo"], out["pitch_hi"] = (float(m.group(1)), float(m.group(2))) if m else (float("nan"),) * 2
    tr = np.load(d / "trace.npz", allow_pickle=True)
    t = tr["t"]
    ts, cyc = float(tr["t_startup"]), float(tr["cycle"])
    names, kf = list(tr["kf_names"]), tr["kf_t"]
    fr = (t - ts) % (cyc / 2) / (cyc / 2)
    msk = (t > ts + cyc) & (fr > kf[names.index("slide")]) & (fr < kf[names.index("lower")])
    sup = np.array([0 if str(x) == "L" else 1 for x in tr["support"]])
    ntot = tr["f_feet"].sum(1) + tr["f_wheels"].sum(1)
    ns = tr["f_feet"][np.arange(len(t)), sup] + tr["f_wheels"][np.arange(len(t)), sup]
    sh = ns[msk] / np.maximum(ntot[msk], 1e-6)
    out["share_p5"] = float(np.percentile(sh, 5) * 100) if msk.any() else float("nan")
    out["share_mean"] = float(sh.mean() * 100) if msk.any() else float("nan")
    out["walks"] = (not out["fell"]) and out["slide_mm"] >= 58.5 and out["sym_pct"] < 10 and out["slip_fwd_mm"] < 6.5
    return out


def collect(sfx: str = ""):
    R = {}
    for d in sorted(glob.glob(str(VD / "runs" / "gait" / f"wheel_*_fs{sfx}_*"))):
        m = re.search(rf"_fs{sfx}_(.+)_(toe|flat)_([\d.]+)$", d)
        if not m or not (Path(d) / "summary.json").exists():
            continue
        v, gname, T = m.group(1), m.group(2), float(m.group(3))
        try:
            R.setdefault(v, {}).setdefault(gname, {})[T] = metrics(Path(d)) | {"dir": str(Path(d).relative_to(VD))}
        except Exception as e:      # incomplete run (still being validated)
            print("skip", d, e)
    return R


def score(runs: dict, ladder=LADDER) -> float:
    best = 0.0
    for T in ladder:
        r = runs.get(T)
        if r is None or not r["walks"]:
            break
        best = T
    return best


def main():
    import yaml
    R = collect()
    desc = {Path(f).stem: yaml.safe_load(Path(f).read_text()).get("desc", "")
            for f in glob.glob(str(FS / "variants" / "*.yaml"))}
    plan = {}
    for f in glob.glob(str(VD / "plan" / "footsweep" / "*_report.md")):
        m = re.search(r"planned path: margin min ([-\d.]+) mm \(nominal lean\), ([-\d.]+) mm \(lean -1.5\), ([-\d.]+)",
                      Path(f).read_text())
        if m:
            plan[Path(f).name[:-len("_report.md")]] = min(float(m.group(2)), float(m.group(3)))
    rows, res = [], {}
    for v in sorted(R, key=lambda k: (k != "base", k)):
        for gname in ("toe", "flat"):
            runs = R[v].get(gname, {})
            if not runs:
                continue
            sc = score(runs)
            ref = runs.get(sc) if sc else None
            res.setdefault(v, {})[gname] = {"score": sc, "runs": {str(k): x for k, x in runs.items()}}
            cells = " ".join(("✔" if runs[T]["walks"] else "✘") if T in runs else "·" for T in LADDER)
            r = ref or {}
            fmt = lambda k, f="{:.1f}": (f.format(r[k]) if r and not np.isnan(r.get(k, np.nan)) else "-")
            rows.append(f"| {v} | {gname} | {plan.get(f'{v}_{gname}', float('nan')):.1f} | {cells} | **{sc:g}** | "
                        f"{fmt('slide_mm')} | {fmt('slip_fwd_mm', '{:.2f}')} | {fmt('margin_min')} | "
                        f"{(f'{r['pitch_lo']:+.1f} … {r['pitch_hi']:+.1f}') if r else '-'} | "
                        f"{fmt('share_p5', '{:.0f}')}/{fmt('share_mean', '{:.0f}')} |")
    (FS / "results.json").write_text(json.dumps(res, indent=1))
    hdr = ["| foot | gait | planned margin (worst lean) mm | ladder " + " / ".join(f"{t:g}" for t in LADDER) +
           " mN·m | score mN·m | slide mm | sup slip fwd mm | sim margin slide min mm | pelvis pitch ° | support share p5/mean % |",
           "|---|---|---|---|---|---|---|---|---|---|"]
    md = ["# v18 foot sweep: results", "", "Metrics at the score's drag (the highest walking T).", ""] + hdr + rows
    md += ["", "## Variants", ""] + [f"- **{k}**: {desc[k]}" for k in sorted(desc, key=lambda k: (k != "base", k))]
    (FS / "report.md").write_text("\n".join(md) + "\n")
    # round 2: tyre μ 0.8, floor μ 1.0 (the drag_flat8 candidate's wheels)
    R2 = collect("T08")
    lad2 = [1.0, 1.25, 1.5, 2.0, 2.5, 3.0]
    if R2:
        md += ["", "## Round 2: tyre μ 0.8, floor μ 1.0, flat gait", "",
               "| foot | ladder " + " / ".join(f"{t:g}" for t in lad2) + " mN·m | score mN·m | slide mm | sup slip fwd mm | "
               "sim margin slide min mm | pelvis pitch ° |", "|---|---|---|---|---|---|---|"]
        for v in sorted(R2, key=lambda k: (k != "base", k)):
            runs = R2[v].get("flat", {})
            sc = score(runs, lad2)
            r = runs.get(sc, {})
            cells = " ".join(("✔" if runs[T]["walks"] else "✘") if T in runs else "·" for T in lad2)
            md.append(f"| {v} | {cells} | **{sc:g}** | {r.get('slide_mm', float('nan')):.1f} | "
                      f"{r.get('slip_fwd_mm', float('nan')):.2f} | {r.get('margin_min', float('nan')):.1f} | "
                      + (f"{r['pitch_lo']:+.1f} … {r['pitch_hi']:+.1f} |" if r else "- |"))
            res.setdefault(v, {})["flat_T08"] = {"score": sc, "runs": {str(k): x for k, x in runs.items()}}
        (FS / "results.json").write_text(json.dumps(res, indent=1))
        (FS / "report.md").write_text("\n".join(md) + "\n")
    print("\n".join(hdr + rows))
    chart(res)
    chart_slide(R, R2)


def chart(res):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    vs = sorted(res, key=lambda v: (v != "base", -max(res[v].get(g, {"score": 0})["score"] for g in ("toe", "flat")), v))
    x = np.arange(len(vs))
    fig, ax = plt.subplots(figsize=(12, 4.8), dpi=130)
    series = (("toe", "#257de0", "toe gait, stock tyre μ 0.4"), ("flat", "#f47230", "flat gait, stock tyre μ 0.4"),
              ("flat_T08", "#00b894", "flat gait, tyre μ 0.8 / floor μ 1.0"))
    w = 0.27
    for i, (gname, col, lab) in enumerate(series):
        y = [res[v].get(gname, {"score": np.nan})["score"] for v in vs]
        ax.bar(x + (i - 1) * w, y, w - 0.02, color=col, label=lab)
        for xi, yi in zip(x, y):
            if not np.isnan(yi):
                ax.text(xi + (i - 1) * w, yi + 0.03, f"{yi:g}", ha="center", va="bottom", fontsize=7)
    ax.set_xticks(x, vs, rotation=30, ha="right")
    ax.set_ylabel("max bearing drag that still walks (mN·m per axle)")
    ax.set_title("Foot variants on cad/v7 r1: bearing-drag tolerance (60 s, 1 env, no harness, PhysX, 4 clutches; blank = not run)",
                 fontsize=10)
    ax.axhline(0.7, color="#888", ls="--", lw=1, label="~0.7 mN·m: rough estimate of the real bearing")
    ax.legend(frameon=False, fontsize=8, loc="upper right")
    ax.spines[["top", "right"]].set_visible(False)
    fig.tight_layout()
    fig.savefig(FS / "score.png")
    print("wrote", FS / "score.png")


HL = {"base": ("#4a4a4a", "base (r1)"), "d16": ("#257de0", "d16"), "comboB": ("#f47230", "comboB"),
      "d20": ("#00b894", "d20"), "comboC": ("#f2a600", "comboC")}


def chart_slide(R, R2):
    """Slide per step and support-foot forward slip vs bearing drag, one column per gait (+ round 2); the best feet
    highlighted, the rest grey. A fall is drawn as slide 0 / slip at the top of the axis."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    panels = [("toe", R, "toe gait, stock tyre μ 0.4"), ("flat", R, "flat gait, stock tyre μ 0.4")]
    if R2:
        panels.append(("flat", R2, "flat gait, tyre μ 0.8 / floor μ 1.0"))
    rows = [("slide_mm", "slide per step (mm, 0 = fell)", 58.5, "walks: slide ≥ 58.5 mm", 0.0),
            ("slip_fwd_mm", "support foot forward slip (mm, top = fell)", 6.5, "walks: slip < 6.5 mm", 40.0)]
    fig, axs = plt.subplots(2, len(panels), figsize=(5.0 * len(panels), 7.4), dpi=130, sharey="row", squeeze=False)
    for j, (gname, RR, title) in enumerate(panels):
        for i, (key, ylab, thr, tlab, fallv) in enumerate(rows):
            ax = axs[i, j]
            for v in sorted(RR, key=lambda v: v in HL):
                runs = RR[v].get(gname, {})
                if not runs:
                    continue
                T = sorted(runs)
                y = [fallv if runs[t]["fell"] or np.isnan(runs[t][key]) else (min(runs[t][key], 40.0) if key == "slip_fwd_mm" else runs[t][key]) for t in T]
                if v in HL:
                    c, lab = HL[v]
                    ax.plot(T, y, color=c, lw=2, marker="o", ms=5, label=lab, zorder=3)
                else:
                    ax.plot(T, y, color="#c4c4c4", lw=1, marker="o", ms=3, zorder=1)
            ax.axhline(thr, color="#888", ls="--", lw=1)
            ax.text(0.02, thr + (1.0 if i == 0 else 0.8), tlab, transform=ax.get_yaxis_transform(), fontsize=7.5,
                    color="#555")
            if i == 0:
                ax.set_title(title, fontsize=9.5)
            else:
                ax.set_xlabel("bearing drag per axle (mN·m)")
            if j == 0:
                ax.set_ylabel(ylab)
            ax.grid(axis="y", color="#eee")
            ax.spines[["top", "right"]].set_visible(False)
    hh = {}
    for ax in axs.flat:
        for h, l in zip(*ax.get_legend_handles_labels()):
            hh.setdefault(l, h)
    hh["other feet"] = plt.Line2D([], [], color="#c4c4c4", lw=1, marker="o", ms=3)
    fig.legend(hh.values(), hh.keys(), loc="lower center", ncol=len(hh), frameon=False, fontsize=8)
    fig.suptitle("Foot variants: slide and support slip vs bearing drag (60 s, 1 env, no harness, PhysX, 4 clutches, "
                 "k_enc 6 / limit 5°)", fontsize=10)
    fig.tight_layout(rect=(0, 0.04, 1, 0.97))
    fig.savefig(FS / "slide_vs_drag.png")
    print("wrote", FS / "slide_vs_drag.png")


if __name__ == "__main__":
    main()
