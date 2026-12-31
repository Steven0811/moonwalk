"""v20 step 2: summary of floor replays over sessions (score.json of tools/replay_score.py), per grid entry.

    python3 tools/replay_summary.py runs/replay/G4_* > runs/replay/G4_summary.md

Per env (same grid in every run folder): stage outcomes real vs sim (fell = |lean change| > 8 deg in the stage),
brief §2 failure 1 / failure 2 reproduction, median lean / foot-pitch RMS. Stages after the first sim fall of a
session are not counted (the sim robot is on the floor).
"""
import json
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np


def main():
    runs = [Path(p) for p in sys.argv[1:] if (Path(p) / "score.json").exists()]
    per = defaultdict(lambda: {"tab": defaultdict(int), "f1": [0, 0, 0], "f2": [0, 0, 0], "lean": [], "fp": [],
                               "stage_rows": []})
    names = {}
    for run in runs:
        d = json.loads((run / "score.json").read_text())
        for e in d["envs"]:
            k = e["env"]
            names[k] = e["grid"].get("name", str(k))
            P = per[k]
            fallen = False
            for s in e["stages"]:
                if fallen:
                    P["tab"][("after sim fall", "real " + ("done" if s["real"] == "done" else "fail"))] += 1
                    continue
                real_ok = s["real"] == "done"
                key = ("real done" if real_ok else "real fail", "sim fell" if s["sim_fell"] else "sim ok")
                P["tab"][key] += 1
                P["stage_rows"].append((run.name, s["step"], s["real"][:30], s["sim_fell"]))
                if not s["sim_fell"]:
                    P["lean"].append(s["dlean_rms"])
                    P["fp"].append(np.mean(s["foot_pitch_rms"]))
                for fk, idx in (("f1", "fail1"), ("f2", "fail2")):
                    r, sm = s[idx]
                    if r == "yes":
                        P[fk][0] += 1
                        P[fk][1] += sm == "yes"
                    elif r == "no":
                        P[fk][2] += sm == "yes"
                if s["sim_fell"]:
                    fallen = True
    print(f"# Floor replay summary ({len(runs)} sessions)\n")
    print("Fell = |lean change since the stage start| > 8 deg (the host guard's abort level). Stages after a sim fall "
          "are not compared. Lean Δ RMS = RMS of (sim - real) lean change since the stage start, stages where the "
          "sim stood.\n")
    print("| env | real done: sim ok | real done: sim fell | real fail: sim fell | real fail: sim ok | not compared "
          "(after sim fall) | fail-1 real→sim (false +) | fail-2 real→sim (false +) | lean Δ RMS median (°) | "
          "foot pitch RMS median (°) |")
    print("|---|---|---|---|---|---|---|---|---|---|")
    for k in sorted(per):
        P, t = per[k], per[k]["tab"]
        nc = t[("after sim fall", "real done")] + t[("after sim fall", "real fail")]
        print(f"| {names[k]} | {t[('real done', 'sim ok')]} | {t[('real done', 'sim fell')]} | "
              f"{t[('real fail', 'sim fell')]} | {t[('real fail', 'sim ok')]} | {nc} | "
              f"{P['f1'][1]}/{P['f1'][0]} ({P['f1'][2]}) | {P['f2'][1]}/{P['f2'][0]} ({P['f2'][2]}) | "
              f"{np.median(P['lean']) if P['lean'] else float('nan'):.2f} | "
              f"{np.median(P['fp']) if P['fp'] else float('nan'):.2f} |")
    print()
    for k in sorted(per):
        bad = [r for r in per[k]["stage_rows"] if (r[2] == "done") == r[3]]
        print(f"- {names[k]}: mismatches " + "; ".join(f"{r[0].split('_', 1)[1]} {r[1]} (real {r[2]}, sim "
                                                     f"{'fell' if r[3] else 'ok'})" for r in bad))


if __name__ == "__main__":
    main()
