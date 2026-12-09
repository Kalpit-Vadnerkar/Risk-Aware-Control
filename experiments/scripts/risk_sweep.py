#!/usr/bin/env python3
"""Sweep one risk-loop setting and measure what it buys (2026-12-08).

  cycle    decision period 0.1 ... 1.0 s (default 0.5 s)
  horizon  prediction horizon 1 ... 8 s (default 8 s; the terminal can-still-stop tail is kept)
  margin   deferral margin 0 / 0.25 / 0.5 m (default 0.25 m)

For every value, on the same inputs:
  bench    risk_bench.py's default sweep (52 hazard cases x levers / edits; onset scene oracle):
           collisions, near misses, time lost, override share
  nominal  risk_loop_offline.py's 78 fault-free drives (gt_edits): override episodes per hour,
           share of time overriding
  compute  wall time of one loop step (mean / p95, per agent count) against the cycle budget

The confirmation before overriding (on_cycles / off_cycles) is held at ~0.5 s of time, not a
count of cycles, so the cycle sweep measures the decision period and not a changed hysteresis.

  python3 experiments/scripts/risk_sweep.py --param cycle --jobs 6
  python3 experiments/scripts/risk_sweep.py --param horizon --jobs 6
  python3 experiments/scripts/risk_sweep.py --plot          # figure from the saved sweeps
Output: experiments/analysis/risk_sweep/<param>.json, <param>.md, sweep.png / .pdf
"""
import argparse
import glob
import json
import math
import os
import sys
from collections import defaultdict
from multiprocessing import Pool

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path[:0] = [HERE, os.path.join(REPO, 'experiments', 'lib')]
import risk_bench as B  # noqa: E402
import risk_loop as RL  # noqa: E402
import risk_loop_offline as O  # noqa: E402

OUT = os.path.join(REPO, 'experiments', 'analysis', 'risk_sweep')
VALUES = {
    'cycle': [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.8, 1.0],
    'horizon': [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0],
    'margin': [0.0, 0.25, 0.5],
    # joint grid for the Pareto front (edits arm only): every combination of the three settings
    # and the candidate set, scored on all objectives at once
    # (ordered so the 8 s horizon, both candidate sets, comes first; the run resumes from
    # pareto.partial.json)
    'pareto': [{'cycle': c, 'margin': m, 'horizon': h, 'candidates': k}
               for h in (8.0, 4.0) for k in ('templates', 'lattice')
               for c in (0.2, 0.5, 0.1, 0.3, 1.0) for m in (0.0, 0.25, 0.5)],
}


def params_for(param, val):
    if param == 'pareto':
        out = params_for('cycle', val['cycle'])
        out.update(defer_margin_m=val['margin'], horizon_s=val['horizon'], candidates=val['candidates'])
        return out
    if param == 'cycle':
        n = 1 + int(math.floor(0.5 / val + 0.5))          # confirmation ~0.5 s of time
        return {'cycle_s': val, 'on_cycles': n, 'off_cycles': n}
    if param == 'horizon':
        return {'horizon_s': val}
    if param == 'margin':
        return {'defer_margin_m': val}
    raise ValueError(param)


def run(param, jobs, tag='', resume=True):
    goals = ['goal_007', 'goal_012']
    keys = sorted(os.path.basename(f)[:-4] for f in glob.glob(os.path.join(O.PLAN, 'nominal__*.npz'))
                  if os.path.exists(os.path.join(O.SCENE, os.path.basename(f))))
    out = []
    arms = ('edits',) if param == 'pareto' else ('levers', 'edits')
    part = os.path.join(OUT, f'{param}{tag}.partial.json')
    if resume and os.path.exists(part):
        out = json.load(open(part))
    done = [json.dumps(r['value'], sort_keys=True) for r in out]
    os.makedirs(OUT, exist_ok=True)
    with Pool(min(jobs, 6)) as pool:
        for val in VALUES[param]:
            if json.dumps(val, sort_keys=True) in done:
                continue
            pp = params_for(param, val)
            # the decision clock's phase against the hazard's trigger decides a few tight cases;
            # average over up to 5 evenly spaced phase offsets so the period is compared fairly
            n_dec = max(1, int(round(pp.get('cycle_s', 0.5) / RL.DT)))
            phases = sorted(set(int(round(i * n_dec / 5)) for i in range(5))) if n_dec > 1 else [0]
            cases = [(g, s, arm, 0, False, {'oracle': 'onset', 'params': pp, 'phase': ph})
                     for g in goals for s in B.SWEEPS['default'] for arm in arms for ph in phases]
            bench = list(pool.imap_unordered(B.run_case, cases))
            npha = len(phases)
            cyc = pp.get('cycle_s', 0.5)
            nom = list(pool.imap_unordered(O.run_trial, [(k, 'gt_edits', cyc, pp) for k in keys]))
            row = {'param': param, 'value': val, 'params': pp}
            for arm in arms:
                g = [r for r in bench if r['arm'] == arm]
                # per 52 hazard runs, averaged over the phase offsets
                row[arm] = {
                    'runs': len(g), 'phases': npha,
                    'collisions': round(sum(r['collision'] for r in g) / npha, 2),
                    'consequential': round(sum(r['tier'] == 'consequential' for r in g) / npha, 2),
                    'by_kind': {k: round(sum(r['collision'] for r in g if r['scenario']['kind'] == k) / npha, 2)
                                for k in ('stalled', 'lead_brake', 'cut_in', 'crossing')},
                    'near_by_kind': {k: round(sum(r['tier'] == 'consequential' and not r['collision'] for r in g
                                                  if r['scenario']['kind'] == k) / npha, 2)
                                     for k in ('stalled', 'lead_brake', 'cut_in', 'crossing')},
                    'time_lost_sum_s': round(sum(r['time_lost_s'] for r in g) / npha, 1),
                    'stops': round(sum(r['stops'] for r in g) / npha, 2),
                    'override_share': round(float(np.mean([r['override_share'] for r in g])), 3)}
            n_cyc = sum(len(x[2]) for x in nom)
            hours = n_cyc * cyc / 3600
            eps = [e for x in nom for e in O.episodes(x[2], cyc)]
            ov = sum(1 for x in nom for r in x[2] if r['override'])
            ms = np.array([m for x in nom for m in x[4]]) if nom else np.zeros((0, 2))
            row['nominal'] = {'hours': round(hours, 2), 'episodes': len(eps),
                              'per_hour': round(len(eps) / max(hours, 1e-9), 2),
                              'time_overriding_pct': round(100 * ov / max(n_cyc, 1), 2),
                              'step_ms_mean': round(float(ms[:, 0].mean()), 1),
                              'step_ms_p95': round(float(np.percentile(ms[:, 0], 95)), 1),
                              'step_ms_p99': round(float(np.percentile(ms[:, 0], 99)), 1),
                              'agents_mean': round(float(ms[:, 1].mean()), 1),
                              'cpu_share': round(float(ms[:, 0].mean()) / (cyc * 1e3), 3)}
            out.append(row)
            json.dump(out, open(part, 'w'), indent=1)
            e, n = row['edits'], row['nominal']
            print(f"{param} {val}: edits collisions {e['collisions']} consequential {e['consequential']} "
                  f"lost {e['time_lost_sum_s']} | levers collisions {row.get('levers', {}).get('collisions')} | "
                  f"nominal {n['per_hour']}/h {n['time_overriding_pct']} % | step {n['step_ms_mean']} ms "
                  f"(p95 {n['step_ms_p95']})", flush=True)
    os.makedirs(OUT, exist_ok=True)
    json.dump(out, open(os.path.join(OUT, f'{param}{tag}.json'), 'w'), indent=1)
    lines = [f'# Risk loop sweep: {param}', '',
             f'Bench: 52 hazard cases per arm (onset oracle), averaged over up to 5 phase offsets of the '
             f'decision clock. Nominal: {len(keys)} fault-free drives (gt_edits). Confirmation held at ~0.5 s.', '',
             '| value | edits collisions | edits near misses | edits time lost (sum s) | levers collisions | '
             'nominal episodes / h | nominal time overriding | step ms mean / p95 | CPU share of cycle |',
             '|---|---|---|---|---|---|---|---|---|']
    for r in out:
        e, n = r['edits'], r['nominal']
        lines.append(f"| {r['value']} | {e['collisions']} {e['by_kind']} | {e['consequential'] - e['collisions']} | "
                     f"{e['time_lost_sum_s']} | {r.get('levers', {}).get('collisions', '-')} | {n['per_hour']} | "
                     f"{n['time_overriding_pct']} % | {n['step_ms_mean']} / {n['step_ms_p95']} | {n['cpu_share']} |")
    open(os.path.join(OUT, f'{param}{tag}.md'), 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))


def plot():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    def src(p):
        ph = os.path.join(OUT, f'{p}_phase.json')        # the phase-averaged sweep, when present
        return ph if os.path.exists(ph) else os.path.join(OUT, f'{p}.json')
    have = [p for p in ('cycle', 'horizon') if os.path.exists(src(p))]
    fig, axes = plt.subplots(3, len(have), figsize=(5.2 * len(have), 8.4), squeeze=False, sharex='col')
    ink = {'edits': '#c2410c', 'levers': '#2563eb', 'nominal': '#0f766e', 'ms': '#6b21a8'}
    xl = {'cycle': 'decision period (s)', 'horizon': 'prediction horizon (s)'}
    default = {'cycle': 0.5, 'horizon': 8.0}
    for j, p in enumerate(have):
        rows = json.load(open(src(p)))
        x = [r['value'] for r in rows]
        ax = axes[0, j]
        for arm in ('levers', 'edits'):
            ax.plot(x, [r[arm]['collisions'] for r in rows], 'o-', color=ink[arm], label=f'{arm}: collisions')
            ax.plot(x, [r[arm]['consequential'] for r in rows], 's--', color=ink[arm], alpha=0.5,
                    label=f'{arm}: collision or near miss')
        ax.set_ylabel('bench hazard runs (of 52)\n' + ('mean over decision phases' if p == 'cycle' else ''))
        ax.set_ylim(0, 17)
        ax.legend(fontsize=7, frameon=False, ncol=2, loc='upper center')
        ax = axes[1, j]
        ax.plot(x, [r['edits']['time_lost_sum_s'] for r in rows], 'o-', color=ink['edits'], label='edits: time lost, all 52 runs (s)')
        ax.set_ylabel('time lost (s)')
        ax2 = ax.twinx()
        ax2.plot(x, [r['nominal']['per_hour'] for r in rows], 'D-', color=ink['nominal'], label='fault-free: override episodes / h')
        ax2.set_ylabel('episodes / h (fault-free)', color=ink['nominal'])
        h1, l1 = ax.get_legend_handles_labels()
        h2, l2 = ax2.get_legend_handles_labels()
        ax.legend(h1 + h2, l1 + l2, fontsize=7, frameon=False)
        ax = axes[2, j]
        ax.plot(x, [r['nominal']['step_ms_mean'] for r in rows], 'o-', color=ink['ms'], label='step time mean (ms)')
        ax.plot(x, [r['nominal']['step_ms_p95'] for r in rows], 's--', color=ink['ms'], alpha=0.6, label='step time p95 (ms)')
        if p == 'cycle':
            ax.plot(x, [v * 1e3 for v in x], ':', color='#555', label='cycle budget (ms)')
            ax.set_yscale('log')
        ax.set_ylabel('ms per loop step')
        ax.set_xlabel(xl[p])
        ax.legend(fontsize=7, frameon=False)
        for a in axes[:, j]:
            a.axvline(default[p], color='#999', lw=0.8, ls=':')
            a.grid(alpha=0.25)
        axes[0, j].set_title({'cycle': 'How often to decide', 'horizon': 'How far to look ahead'}[p], fontsize=10)
    fig.tight_layout()
    for ext in ('png', 'pdf'):
        fig.savefig(os.path.join(OUT, f'sweep.{ext}'), dpi=160)
    print(os.path.join(OUT, 'sweep.png'))


def pareto_front(rows, keys):
    """Indices of rows not dominated on keys (all minimised)."""
    out = []
    for i, a in enumerate(rows):
        dom = any(all(b[k] <= a[k] for k in keys) and any(b[k] < a[k] for k in keys)
                  for j, b in enumerate(rows) if j != i)
        if not dom:
            out.append(i)
    return out


def plot_pareto(tag=''):
    """Joint grid: collisions vs intrusiveness and vs time lost; Pareto front marked."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    src = os.path.join(OUT, f'pareto{tag}.json')
    if not os.path.exists(src):
        src = os.path.join(OUT, f'pareto{tag}.partial.json')
    rows = json.load(open(src))
    pts = []
    for r in rows:
        v, e, n = r['value'], r['edits'], r['nominal']
        pts.append({**v, 'coll': e['collisions'], 'cons': e['consequential'], 'eph': n['per_hour'],
                    'lost': e['time_lost_sum_s'], 'p95': n['step_ms_p95'],
                    # live budget: the offline p95 step x 3 (live cycles measured 25-85 ms against
                    # 17-30 ms offline) must fit in the cycle
                    'fits': n['step_ms_p95'] * 3 <= v['cycle'] * 1e3})
    feas = [q for q in pts if q['fits']]
    front = [feas[i] for i in pareto_front(feas, ('coll', 'eph', 'lost'))]
    fig, axes = plt.subplots(1, 2, figsize=(11.5, 4.8))
    cyc = sorted({q['cycle'] for q in pts})
    cmap = plt.get_cmap('viridis')
    col = {c: cmap(i / max(len(cyc) - 1, 1)) for i, c in enumerate(cyc)}
    mk = {'templates': 'o', 'lattice': 's'}
    for ax, xk, xl in ((axes[0], 'eph', 'override episodes per hour, fault-free drives'),
                       (axes[1], 'lost', 'time lost over the 52 hazard runs (s)')):
        for q in pts:
            onf = q in front
            ax.scatter(q[xk], q['coll'], s=30 + 40 * (q['horizon'] == 8.0) + 40 * (q['margin'] / 0.25),
                       marker=mk[q['candidates']], facecolor=col[q['cycle']] if onf else 'none',
                       edgecolor=col[q['cycle']] if q['fits'] else '#bbb', lw=1.2, alpha=0.9, zorder=3 if onf else 2)
        fr = sorted(front, key=lambda q: (q[xk], q['coll']))
        # the 2-D front of this projection (lower-left staircase)
        stair, best = [], float('inf')
        for q in sorted(feas, key=lambda q: (q[xk], q['coll'])):
            if q['coll'] < best:
                stair.append(q)
                best = q['coll']
        ax.step([q[xk] for q in stair], [q['coll'] for q in stair], where='post', color='#c2410c', lw=1, alpha=0.6)
        d = [q for q in pts if q['cycle'] == 0.5 and q['margin'] == 0.25 and q['horizon'] == 8.0
             and q['candidates'] == 'templates']
        if d:
            ax.annotate('current default', (d[0][xk], d[0]['coll']), xytext=(12, 12), textcoords='offset points',
                        fontsize=8, arrowprops=dict(arrowstyle='->', lw=0.7))
        ax.set_xlabel(xl)
        ax.set_ylabel('collisions per 52 hazard runs (edits)')
        ax.grid(alpha=0.25)
    from matplotlib.lines import Line2D
    h = [Line2D([], [], ls='', marker='o', mfc=col[c], mec=col[c], label=f'period {c:g} s') for c in cyc]
    h += [Line2D([], [], ls='', marker=mk[k], mfc='none', mec='k', label=f'{k} candidates') for k in mk]
    h += [Line2D([], [], ls='', marker='o', mfc='k', mec='k', label='filled = Pareto-optimal'),
          Line2D([], [], ls='', marker='o', mfc='none', mec='#bbb', label='grey edge = over the live budget'),
          Line2D([], [], ls='', marker='o', mfc='none', mec='k', ms=9, label='bigger = longer horizon / margin')]
    fig.legend(handles=h, loc='lower center', ncol=5, fontsize=7.5, frameon=False)
    fig.tight_layout(rect=(0, 0.1, 1, 1))
    for ext in ('png', 'pdf'):
        fig.savefig(os.path.join(OUT, f'pareto{tag}.{ext}'), dpi=160)
    json.dump({'points': pts, 'front': front}, open(os.path.join(OUT, f'pareto{tag}_front.json'), 'w'), indent=1)
    print(os.path.join(OUT, f'pareto{tag}.png'))
    for q in sorted(front, key=lambda q: (q['coll'], q['eph'])):
        print(q)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--param', choices=sorted(VALUES))
    ap.add_argument('--jobs', type=int, default=6)
    ap.add_argument('--plot', action='store_true')
    ap.add_argument('--plot-pareto', action='store_true')
    ap.add_argument('--tag', default='', help='output name suffix')
    a = ap.parse_args()
    if a.param:
        run(a.param, a.jobs, a.tag)
    if a.plot:
        plot()
    if a.plot_pareto:
        plot_pareto(a.tag)


if __name__ == '__main__':
    main()
