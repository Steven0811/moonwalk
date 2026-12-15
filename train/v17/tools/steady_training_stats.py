"""v6: training curves restricted to the steady gait, from existing TensorBoard logs (no re-training, no re-evaluation).

    ~/Desktop/IsaacLab/isaaclab.sh -p tools/steady_training_stats.py OUT.csv runs/rl/<run> [<run> ...]

The per-iteration metrics rsl_rl logs mix the start-up (standing hold, 2 s start-up, clock ease-in) with the steady gait:
all envs reset together (fixed episode, no falls), so every ~81 iterations the batch is all start-up and the curves
spike (stop % up, speed down, sharper with a long ease-in). Because the resets are synchronous, the episode step of
each iteration is known: iteration j of a run covers steps j*32 .. j*32+31 after the run's first reset. An iteration is
kept only if, in every env, the whole window lies after  hold_max + 2 s start-up + ease-in R + one cycle T  and before
the episode's end. A run in which any env fell (fall_frac > 0) breaks the synchrony and is refused.
v7: `--allow-falls N` accepts runs with at most N falls in total (fall_frac x envs x 32 steps summed over iterations);
each fallen env leaves the synchronous schedule, i.e. at most N / num_envs of the batch is in the wrong phase.

Output (CSV it, tag, v): one row per run and kept episode window (it = window centre):
  stall_pct, forward_pct      time the pelvis is below 2 / -2 mm/s (EMA 0.05 s), %
  v_back_mm_s, v_ratio        mean backward speed, and that speed / planned speed (step / cycle)
  step_reward                 mean per-step reward (sum of the rew/* terms)
  margin_min_mm               mean of the per-env min(fore-aft, lateral) static margin
plus mean_std per iteration (not phase dependent).
"""
import glob
import json
import sys

from tensorboard.backend.event_processing.event_accumulator import EventAccumulator

STEPS, EP = 32, 2600


def main():
    args = sys.argv[1:]
    allow = 0
    if '--allow-falls' in args:
        i = args.index('--allow-falls')
        allow = int(args[i + 1])
        del args[i:i + 2]
    out, runs = args[0], args[1:]
    rows = []
    for r in runs:
        cfg = json.load(open(r + '/config.json'))
        e = cfg['env_cfg']
        start = int(cfg['resume'].split('model_')[1].split('.')[0]) if cfg.get('resume') else 0
        T, hold, ramp = e.get('cycle_s') or 4.0, e.get('hold_max_s') or 4.0, e.get('ramp_s') or 1.0
        ep = int(round(e['episode_length_s'] / 0.01))
        first = int(round((hold + 2.0 + ramp + T) / 0.01))
        v_plan = (e.get('step_mm') or 40.0) / T     # v7: step from the run config (v6 was fixed at 40 mm)
        ea = EventAccumulator(glob.glob(r + '/events*')[0], size_guidance={'scalars': 0})
        ea.Reload()
        S = {t: {x.step: x.value for x in ea.Scalars(t)} for t in ea.Tags()['scalars']}
        falls = round(sum(S['metric/fall_frac'].values()) * cfg['num_envs'] * STEPS)
        if falls > allow:
            raise SystemExit(f'{r}: {falls} falls -> resets are not synchronous, phase filter invalid')
        if falls:
            print(f'{r}: {falls} fall(s) accepted (--allow-falls {allow}), {falls}/{cfg["num_envs"]} envs off the schedule')
        rew_tags = [t for t in S if t.startswith('rew/')]
        windows = {}
        for it in sorted(S['metric/stall_frac']):
            off = ((it - start - 1) * STEPS) % ep
            if off < first or off + STEPS > ep:
                continue
            windows.setdefault((it - start - 1) * STEPS // ep, []).append(it)
        for w, its in sorted(windows.items()):
            if len(its) < 5:
                continue
            c = sum(its) / len(its)
            m = lambda t: sum(S[t][i] for i in its) / len(its)
            rows += [(c, 'stall_pct', 100 * m('metric/stall_frac')), (c, 'forward_pct', 100 * m('metric/forward_frac')),
                     (c, 'v_back_mm_s', m('metric/v_back_mm_s')), (c, 'v_ratio', m('metric/v_back_mm_s') / v_plan),
                     (c, 'step_reward', sum(m(t) for t in rew_tags)), (c, 'margin_min_mm', m('metric/margin_min_mm'))]
        rows += [(i, 'mean_std', v) for i, v in sorted(S['Policy/mean_std'].items())]
        print(f'{r}: start {start}, T {T} s, ramp {ramp} s, hold <= {hold} s -> steady from step {first} of {ep}; '
              f'{len(windows)} episode windows')
    with open(out, 'w') as f:
        f.write('it,tag,v\n')
        for c, t, v in rows:
            f.write(f'{c:.1f},{t},{v:.5f}\n')
    print(f'-> {out} ({len(rows)} rows)')


if __name__ == '__main__':
    main()
