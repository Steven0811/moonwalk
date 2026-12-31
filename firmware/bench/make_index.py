"""Index every real-robot bench run by hardware epoch, for sim calibration.

Writes dataset_index.csv next to this file: one row per run folder (hold_* folders included, flagged), with the
hardware epoch, the stage, its outcome and the plan / assist settings it ran with. Folders are not moved.

Hardware epochs (cad/v7 r1 as built):
  A_joined_axles  before 2026-12-30 13:00: each wheel set on one axle through a one-way and a plain bearing
                  (bound up, high rolling friction)
  B_split_axles   from 2026-12-30 13:00 (user): left and right wheel of each set on separate axles, one bearing
                  each (one one-way, one plain, both cantilevered)
There are no runs between 2026-12-30 01:43 and 13:29, so the boundary falls in a gap.
Servo behaviour (tracking, lag, compliance) does not depend on the axles, so epoch A still serves for the servo
model; wheel / contact parameters use epoch B only.

Run: python3 make_index.py
"""
import csv
import json
import os
import re
from datetime import datetime

HERE = os.path.dirname(os.path.abspath(__file__))
SPLIT = datetime(2026, 12, 30, 13, 0, 0)
STAMP = re.compile(r"^(\d{8})_(\d{6})(?:_(.*))?$")
COLS = ["kind", "folder", "start", "epoch", "is_hold", "step", "outcome", "ran_s", "wall_s", "gait", "play_model",
        "theta_deg", "H_mm", "D_mm", "toe_support", "stage_s", "assists_on", "files"]


def _load(path):
    try:
        with open(path) as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def rows():
    for kind in sorted(os.listdir(HERE)):
        kdir = os.path.join(HERE, kind)
        if not os.path.isdir(kdir):
            continue
        for name in sorted(os.listdir(kdir)):
            m = STAMP.match(name)
            if not m or not os.path.isdir(os.path.join(kdir, name)):
                continue
            t = datetime.strptime(m.group(1) + m.group(2), "%Y%m%d%H%M%S")
            s = _load(os.path.join(kdir, name, "summary.json")) or {}
            res = s.get("result") if isinstance(s.get("result"), dict) else s
            plan = s.get("plan") if isinstance(s.get("plan"), dict) else {}
            a = (res or {}).get("assist") or {}
            on = sorted(k for k, v in (a.get("settings") or {}).items() if v is True)
            yield {
                "kind": kind, "folder": f"{kind}/{name}", "start": t.isoformat(),
                "epoch": "A_joined_axles" if t < SPLIT else "B_split_axles",
                "is_hold": int("hold" in (m.group(3) or "")),
                "step": (res or {}).get("step") or s.get("step") or (m.group(3) or ""),
                "outcome": (res or {}).get("outcome", ""),
                "ran_s": (res or {}).get("ran_s", ""), "wall_s": a.get("wall_s", ""),
                "gait": plan.get("gait", ""), "play_model": plan.get("play_model", ""),
                "theta_deg": plan.get("theta", ""), "H_mm": plan.get("H", ""), "D_mm": plan.get("D", ""),
                "toe_support": plan.get("toe_on_axle", ""), "stage_s": (res or {}).get("duration_s", ""),
                "assists_on": " ".join(on),
                "files": " ".join(sorted(f for f in os.listdir(os.path.join(kdir, name)) if f.endswith(".csv"))),
            }


def main():
    out = os.path.join(HERE, "dataset_index.csv")
    rs = list(rows())
    with open(out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=COLS)
        w.writeheader()
        w.writerows(rs)
    n = {}
    for r in rs:
        k = (r["epoch"], r["kind"], "hold" if r["is_hold"] else "run")
        n[k] = n.get(k, 0) + 1
    for k in sorted(n):
        print(*k, n[k])
    print("wrote", out, len(rs), "rows")


if __name__ == "__main__":
    main()
