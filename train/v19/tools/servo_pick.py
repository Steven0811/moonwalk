"""v18 stage 1: per-joint choice of (Kp, band) from playback grids at several speeds (pure numpy).

    python.sh tools/servo_pick.py <key> runs/servo_fit/pbC_1.0x runs/servo_fit/pbC_0.5x [runs/servo_fit/pbC_0.25x]

key = the grid field holding the band ('h' dead band or 'hf' friction band). For each joint and grid entry:
cost = max over the speeds of |lag_sim - lag_real| (ms) + 5 * max |p99_sim - p99_real| (deg)."""
import sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent)); sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from servo_score import score_playback, J  # noqa: E402
key = sys.argv[1]
res = [score_playback(Path(d)) for d in sys.argv[2:]]
grid = res[0][0]
for g2, _, _ in res[1:]:
    assert len(g2) == len(grid)
N = len(grid)
for jj, j in enumerate(J):
    dl = np.stack([np.abs(sim[:, jj, 0] - real[jj, 0]) for _, real, sim in res], 1)       # (N, speeds)
    dp = np.stack([np.abs(sim[:, jj, 2] - real[jj, 2]) for _, real, sim in res], 1)
    cost = dl.max(1) + 5 * dp.max(1)
    best = np.argsort(cost)[:3]
    print(f"{j}: real lag {[round(float(r[jj, 0])) for _, r, _ in res]} p99 {[round(float(r[jj, 2]), 1) for _, r, _ in res]}")
    for b in best:
        extra = " ".join(f"{k} {v}" for k, v in grid[b].items() if not isinstance(v, dict) and k not in ("kp", key))
        print(f"    kp {grid[b]['kp']:4} {key} {grid[b][key]:4} ({extra}): lag {[round(float(s[b, jj, 0])) for _, _, s in res]} "
              f"p99 {[round(float(s[b, jj, 2]), 1) for _, _, s in res]}  cost {cost[b]:.1f}")
