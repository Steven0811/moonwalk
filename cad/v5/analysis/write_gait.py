"""v4: write the phase-1B results (out/analysis/phase1.json) into config/gait.yaml for r1 … r5: hip_height,
half_cycle (fsw states and timing, pelvis_y = the planned pelvis path at the keyframes) and the standing pose.

    conda run -n cad python cad/v4/analysis/write_gait.py
"""
import json
import re
import sys
from pathlib import Path

VDIR = Path(__file__).resolve().parents[1]
G = VDIR / "config" / "gait.yaml"


def main():
    ph1 = json.loads((VDIR / "out" / "analysis" / "phase1.json").read_text())
    s = G.read_text()
    fsw = re.search(r"  fsw: &fsw_kf\n((?:    - .*\n)+)", s).group(1).splitlines()
    for v, d in ph1.items():
        s = re.sub(rf"(?m)^  {v}: [0-9.]+\n", f"  {v}: {d['H']:.1f}\n", s, count=1)          # hip_height
        rows = []
        for line, py in zip(fsw, d["keyframe_pelvis_y"] + [None]):
            rows.append(re.sub(r"pelvis_y: [-+0-9.]+", f"pelvis_y: {py:.1f}", line) if py is not None else line)
        block = f"  {v}:\n" + "\n".join(rows) + "\n"
        s = re.sub(rf"(?m)^  {v}: \*fsw_kf\n|^  {v}:\n(?:    - .*\n)+", lambda _m: block, s, count=1)
        st = re.search(r"(?m)^standing:\n((?:  .*\n)+)", s).group(1)
        new = st
        for key, val in (("hip_height", f"{d['standing_H']:.1f}"), ("pelvis_y", f"{d['standing_pelvis_y']:+.1f}"),
                         ("foot_state", d["foot_state"])):
            line = re.search(rf"(?m)^  {key}: \{{(.*?)\}}", new).group(1)
            items = [x for x in (i.strip() for i in line.split(",")) if x and not x.startswith(f"{v}:")]
            new = re.sub(rf"(?m)^  {key}: \{{.*?\}}", f"  {key}: {{{', '.join(items + [f'{v}: {val}'])}}}", new, count=1)
        s = s.replace(st, new)
    G.write_text(s)
    print("gait.yaml updated for", ", ".join(ph1))


if __name__ == "__main__":
    sys.exit(main())
