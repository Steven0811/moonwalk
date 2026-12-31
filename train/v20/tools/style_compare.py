"""v13: human (video) vs robot style profiles on the common half-cycle phase axis -> one PNG of small multiples.

    python3 tools/style_compare.py <out.png> human_style.json:Human v12r1_style.json:"v12 r1" v13r1_style.json:"v13 r1"

Inputs are tools/style_features.py --out files. Colors: reference categorical slots 1-3 in fixed order.
"""
import json
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

COLORS = ("#2a78d6", "#eb6834", "#1baf7a")
PANELS = (("v_slide", "Sliding-foot backward speed / mean"), ("rel", "Sliding foot ahead of support foot (legs)"),
          ("knee_slide", "Sliding knee (deg)"), ("knee_sup", "Support knee (deg)"),
          ("hip_slide", "Sliding hip pitch (deg)"), ("lean", "Forward lean (deg)"))

out, srcs = sys.argv[1], [s.split(":", 1) for s in sys.argv[2:]]
data = [(json.load(open(p)), name) for p, name in srcs]
plt.rcParams.update({"font.size": 9, "axes.edgecolor": "#52514e", "axes.labelcolor": "#0b0b0b",
                     "xtick.color": "#52514e", "ytick.color": "#52514e"})
fig, axs = plt.subplots(2, 3, figsize=(12, 7), facecolor="#fcfcfb")
for ax, (key, title) in zip(axs.flat, PANELS):
    ax.set_facecolor("#fcfcfb")
    for (f, name), c in zip(data, COLORS):
        ax.plot(f["phi"], f["profile"][key], color=c, lw=2, marker="o", ms=3, label=name)
    ax.set_title(title, fontsize=10, color="#0b0b0b", loc="left")
    ax.grid(color="#e4e3df", lw=0.6)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    ax.set_xlim(0, 1)
for ax in axs[1]:
    ax.set_xlabel("phase of one slide (0 = slide starts, 1 = other foot starts)")
axs[0, 0].legend(frameon=False, loc="upper left")
summ = "\n".join(f"{name}: duty {f['summary']['duty'][0]:.2f}, half cycle {f['summary']['half_s'][0]:.2f} s, "
                   f"slide {f['summary']['slide_leg'][0]:.2f} leg" for f, name in data)
fig.suptitle("Moonwalk style: human video vs robot (median per phase bin)\n" + summ, fontsize=10, color="#0b0b0b")
fig.tight_layout()
fig.savefig(out, dpi=130, facecolor=fig.get_facecolor())
print("->", out)
