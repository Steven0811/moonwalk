"""Index every real-robot bench run by hardware epoch, for sim calibration.

Writes dataset_index.csv next to this file: one row per run folder (hold_* folders included, flagged), with the
hardware epoch, the stage, its outcome and the plan / assist settings it ran with. Folders are not moved.

Hardware epochs (cad/v7 r1 as built):
  A_joined_axles  before 2026-12-30 13:00: each wheel set on one axle through a one-way and a plain bearing
                  (bound up, high rolling friction)
  B_split_axles   from 2026-12-30 13:00 (user): left and right wheel of each set on separate axles, one bearing
                  each (one one-way, one plain, both cantilevered); bench PSU through the buck, the PSU cable (and
                  the USB cable) dragged behind the robot
  C_battery       from 2027-01-01 14:30 (user): same mechanics as B; 2S 300 mAh LiPo on the robot through the buck
                  (4.8 V), total mass 430.86 g (B: 414.9 g), no cables; host link over Wi-Fi (UDP) from ~15:10.
                  The IMU was re-soldered and fully recalibrated at 15:28-15:33 (accel fit, Level / Forward axis;
                  play-band centre -0.2 deg, no correction): lean before that uses the old mount
  C_battery_5v5   from 2027-01-01 18:23 (user): same as C_battery, but the buck output raised from 4.8 V to 5.5 V
                  to test whether the L ankle (end of the daisy chain, 4.2-4.5 V under load at 4.8 V) fails to hold
                  the toe in 3 R slide because of voltage sag. Servos are stronger and faster than the official
                  4.8 V ratings: fit the servo model per epoch; the per-row *_voltage_V columns give the real value.
                  Back to 4.8 V at ~2027-01-01 18:30 (user; the board was off from 18:29 and the first 4.8 V log is
                  18:32:13): runs from then on are C_battery again. The hypothesis was rejected (5.5 V: L ankle
                  4.9-5.2 V, error still +1.6..+2.9 deg, same backward tip at s 0.40-0.45)
  C_L_ankle_free  from 2027-01-01 22:56 (user): same as C_battery, but the screw joining the L ankle link to the
                  foot lug was loosened. It had been clamped so tight that link and lug rubbed on every turn: with the
                  L ankle as the toe ankle (turning under load) its current was 5-7x the R ankle's in the mirror
                  stage (2 L up 148 vs 2 R up 23, 3 R slide 200 vs 3 L slide 27, medians 22:10-22:31), while standing
                  still both read ~20. Before this, L ankle lag / "play" and the L-R asymmetry are this friction:
                  do not fit it as servo or backlash behaviour.
There are no runs between 2026-12-30 01:43 and 13:29, so the boundary falls in a gap.
Servo behaviour (tracking, lag, compliance) does not depend on the axles, so epoch A still serves for the servo
model; wheel / contact parameters use epochs B and C. Mass / CoM, the IMU mount and the cable drag differ between B
and C: fit each with its own settings, and judge replay acceptance on epoch C.

Run: python3 make_index.py
"""
import csv
import json
import os
import re
from datetime import datetime

HERE = os.path.dirname(os.path.abspath(__file__))
SPLIT = datetime(2026, 12, 30, 13, 0, 0)
BATTERY = datetime(2027, 1, 1, 14, 30, 0)
V5V5 = datetime(2027, 1, 1, 18, 23, 0)
V4V8_AGAIN = datetime(2027, 1, 1, 18, 30, 0)
L_ANKLE_FREE = datetime(2027, 1, 1, 22, 56, 0)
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
                "epoch": ("A_joined_axles" if t < SPLIT else "B_split_axles" if t < BATTERY else
                         "C_battery_5v5" if V5V5 <= t < V4V8_AGAIN else
                         "C_battery" if t < L_ANKLE_FREE else "C_L_ankle_free"),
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
