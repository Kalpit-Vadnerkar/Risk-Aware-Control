#!/usr/bin/env python3
"""Every paper / slide figure, from one registry, in one style (experiments/lib/figstyle.py).

  python3 experiments/scripts/figures.py list
  python3 experiments/scripts/figures.py make all                  # paper size (PDF + PNG)
  python3 experiments/scripts/figures.py make peak_dev delays --mode slide
  python3 experiments/scripts/figures.py make all --mode both

Output: experiments/analysis/figures/<mode>/<name>.png/.pdf, provenance in
experiments/analysis/figures/manifest.json (inputs, git commit, time). Results figures read
experiments/analysis/paper_results/table.json: run paper_results.py / paper_table.py first
(`make` warns when the table is older than the trial data). The v3 method figures are made by
plot_v3.py and registered here as `v3`.

Add a figure: write a function `def fig_<name>(T)` (T = the loaded table) that builds it with
S.figure(...) and returns S.save(...), and decorate it with @figure('<name>', '<what it shows>').
"""
import argparse
import glob
import json
import os
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..'))
sys.path.insert(0, os.path.join(REPO, 'experiments', 'lib'))
import figstyle as S  # noqa: E402

TABLE = os.path.join(REPO, 'experiments', 'analysis', 'paper_results', 'table.json')

# display names, in the order faults appear in every figure (IMU then LiDAR, mild to severe)
FAULTS = [
    ('imu_bias_003', 'Gyro bias 0.03 rad/s'),
    ('imu_bias_008', 'Gyro bias 0.08 rad/s'),
    ('imu_scale', 'Gyro scale x1.8'),
    ('imu_stuck', 'Gyro stuck'),
    ('lidar_extr_yaw_all_20', 'LiDAR yaw 2 deg (all)'),
    ('lidar_extr_yaw_all_50', 'LiDAR yaw 5 deg (all)'),
    ('lidar_extr_yaw_top_50', 'LiDAR yaw 5 deg (top)'),
    ('lidar_extr_dy_all_10', 'LiDAR shift 1 m (all)'),
    ('lidar_range_all_08', 'LiDAR range 8 m (all)'),
    ('lidar_dropout_all_20', 'LiDAR dropout 20 s (all)'),
]
LABEL = dict(FAULTS)
REGISTRY = {}


def figure(name, desc):
    def deco(fn):
        REGISTRY[name] = (fn, desc)
        return fn
    return deco


def load_table():
    if not os.path.exists(TABLE):
        sys.exit(f'{TABLE} missing: run paper_results.py and paper_table.py first')
    newest = max((os.path.getmtime(p) for p in glob.glob(os.path.join(REPO, 'experiments', 'data', 'live_*',
                                                                        'goal_*', 't*', 'result.json'))), default=0)
    if newest > os.path.getmtime(TABLE):
        print('WARNING: trial data newer than table.json; re-run paper_table.py', file=sys.stderr)
    t = json.load(open(TABLE))
    rows = {r['control']: r for r in t['table'] if r['campaign'] != 'live_nominal'}
    return [(k, LABEL[k], rows[k]) for k, _ in FAULTS if k in rows and rows[k]['live_n']]


def _legend_harm(ax, loc='lower right'):
    from matplotlib.lines import Line2D
    h = [Line2D([], [], marker='o', ls='', color=S.C['stock'], label='stock Autoware'),
         Line2D([], [], marker='o', ls='', color=S.C['live'], label='with supervisor'),
         Line2D([], [], marker='o', ls='', mfc='none', mec=S.C['muted'], label='not harmful'),
         Line2D([], [], marker='X', ls='', color=S.C['muted'], label='harmful (left margin / lane)')]
    ax.legend(handles=h, loc='upper center', bbox_to_anchor=(0.5, -0.16), ncol=4)


@figure('peak_dev', 'Peak lateral deviation per trial, stock vs supervisor, per fault (harmful trials marked)')
def fig_peak_dev(T):
    fig, ax = S.figure('double_tall')
    for i, (k, lab, r) in enumerate(T):
        y = len(T) - 1 - i
        for arm, trials, dy in (('stock', r['stock_trials'], 0.16), ('live', r['live_trials'], -0.16)):
            for j, tr in enumerate(trials):
                if tr.get('peak') is None:
                    continue
                jit = (j - (len(trials) - 1) / 2) * 0.03
                harm = bool(tr.get('harmful'))
                ax.plot(tr['peak'], y + dy + jit, marker='X' if harm else 'o', ls='',
                        mfc=S.C[arm] if harm else 'none', mec=S.C[arm], mew=1.2)
    ax.set_yticks(range(len(T)))
    ax.set_yticklabels([lab for _, lab, _ in T][::-1])
    ax.set_xscale('log')
    ax.set_xlabel('peak lateral deviation from the lane centre within 60 s of onset (m, log)')
    ax.set_title('Peak deviation per trial: stock Autoware vs with the supervisor')
    ax.grid(axis='y', visible=False)
    _legend_harm(ax)
    ax.set_xlabel(ax.get_xlabel(), labelpad=2)
    return S.save(fig, 'peak_dev', inputs=[TABLE], note='table.json stock_trials / live_trials peak, harmful')


@figure('harm_rate', 'Share of trials harmful within 60 s of onset, stock vs supervisor, per fault')
def fig_harm_rate(T):
    fig, ax = S.figure('double')
    for i, (k, lab, r) in enumerate(T):
        y = len(T) - 1 - i
        st = [t for t in r['stock_trials'] if t.get('harmful') is not None]
        lv = [t for t in r['live_trials'] if t.get('harmful') is not None]
        if not st or not lv:
            continue
        fs, fl = np.mean([t['harmful'] for t in st]), np.mean([t['harmful'] for t in lv])
        ax.plot([fs, fl], [y, y], color=S.C['grid'], lw=3, zorder=1)
        ax.plot(fs, y, 'o', color=S.C['stock'], zorder=2)
        ax.plot(fl, y, 'o', color=S.C['live'], zorder=3)
        ax.text(1.04, y, f'{sum(t["harmful"] for t in st)}/{len(st)} -> {sum(t["harmful"] for t in lv)}/{len(lv)}',
                va='center', fontsize='small', color=S.C['muted'], transform=ax.get_yaxis_transform())
    ax.set_yticks(range(len(T)))
    ax.set_yticklabels([lab for _, lab, _ in T][::-1])
    ax.set_xlim(-0.03, 1.03)
    ax.set_xlabel('share of trials harmful (road-edge departure or lane exit, onset + 60 s)')
    ax.set_title('Harmful trials: stock Autoware (orange) vs with the supervisor (blue)')
    ax.grid(axis='y', visible=False)
    return S.save(fig, 'harm_rate', inputs=[TABLE], note='stock n differs per fault (1-7 trials)')


@figure('twin_confusion', "Twin's harm prediction on stock recordings vs the recorded outcome")
def fig_twin_confusion(T):
    from matplotlib.colors import LinearSegmentedColormap
    cm = np.zeros((2, 2), int)
    for _, _, r in T:
        t = r['twin_on_stock']
        cm += np.array([[t['TP'], t['FN']], [t['FP'], t['TN']]])
    fig, ax = S.figure('single')
    cmap = LinearSegmentedColormap.from_list('twin', ['#ffffff', S.C['twin']])
    ax.imshow(cm, cmap=cmap, vmin=0, vmax=cm.max())
    for i in range(2):
        for j in range(2):
            ax.text(j, i, str(cm[i, j]), ha='center', va='center', color=S.C['ink'], fontsize='x-large')
    ax.set_xticks([0, 1], ['harmful', 'harmless'])
    ax.set_xlabel('twin prediction')
    ax.set_yticks([0, 1], ['harmful', 'harmless'])
    ax.set_ylabel('recorded outcome (stock)')
    ax.grid(False)
    for s in ax.spines.values():
        s.set_visible(False)
    n = cm.sum()
    ax.set_title(f'Twin vs recorded outcome, {n} stock trials')
    return S.save(fig, 'twin_confusion', inputs=[TABLE],
                  note='prediction = any hypothesis consequential under monitor (0.08 m guard)')


@figure('delays', 'Detection delay after onset and release delay after the fault ends, per fault')
def fig_delays(T):
    fig, axs = S.figure('double_tall', 1, 2, sharey=True)
    for ax, key, title in ((axs[0], 'delays', 'detection: alarm after onset (s)'),
                           (axs[1], 'release', 'release after the fault ended (s)')):
        for i, (k, lab, r) in enumerate(T):
            y = len(T) - 1 - i
            v = [x for t in r['live_trials'] for x in t[key]]
            if v:
                jit = np.linspace(-0.18, 0.18, len(v)) if len(v) > 1 else [0]
                ax.plot(v, y + np.asarray(jit), 'o', mfc='none', mec=S.C['live'], mew=1)
                ax.plot(np.median(v), y, '|', color=S.C['ink'], ms=12, mew=2)
        ax.set_xscale('symlog', linthresh=1.0)
        ax.set_xlabel(title)
        ax.grid(axis='y', visible=False)
    axs[0].set_yticks(range(len(T)))
    axs[0].set_yticklabels([lab for _, lab, _ in T][::-1])
    axs[0].set_title('Detection and release timing (every fault episode; bar = median)')
    return S.save(fig, 'delays', inputs=[TABLE], note='IMU faults cycle 15 s on / 10 s off: several episodes per trial')


@figure('v3', 'Method figures (signatures, fits, futures, twin per action, timelines) via plot_v3.py')
def fig_v3(T):
    out = os.path.join(S.OUT, S.mode(), 'v3')
    subprocess.run([sys.executable, os.path.join(HERE, 'plot_v3.py'), 'all', '--hold-correct', '--out', out], check=True)
    return [out]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    sub.add_parser('list')
    m = sub.add_parser('make')
    m.add_argument('names', nargs='+', help="figure names or 'all' ('all' skips v3; name it to run it)")
    m.add_argument('--mode', default='paper', choices=('paper', 'slide', 'both'))
    a = ap.parse_args()
    if a.cmd == 'list':
        for n, (_, d) in REGISTRY.items():
            print(f'{n:16} {d}')
        return
    names = [n for n in REGISTRY if n != 'v3'] if a.names == ['all'] else a.names
    bad = [n for n in names if n not in REGISTRY]
    if bad:
        sys.exit(f'unknown figure(s): {bad}; see `figures.py list`')
    T = load_table()
    for md in (('paper', 'slide') if a.mode == 'both' else (a.mode,)):
        S.use(md)
        for n in names:
            print(md, n, '->', REGISTRY[n][0](T))


if __name__ == '__main__':
    main()
