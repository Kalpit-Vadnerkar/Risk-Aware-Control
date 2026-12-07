#!/usr/bin/env python3
"""Figures for fix A (estimate - NDT pose as the 2b reference), from the
caches and filter_check.json that ndt_delta_check.py / ndt_filter_check.py
write. No ROS needed (needs the venv for layer2_envelope's imports).

  experiments/analysis/ndt_delta/
    filter_comparison.png  one trial per IMU campaign: true pose error vs the
                           filter's estimate with the current delta = 0 update
                           and with fix A; red = fault on, grey = NDT lost lock
    nvtl_separation.png    NDT's own error vs its NVTL score, every sample of
                           every nominal and IMU trial, with the gate
    error_left.png         RMS error left in the fault window per trial:
                           Autoware / current / A (log scale)

  STGAT_GRAPH_FRAME=ego_v6 python3 experiments/scripts/plot_ndt_reference.py
"""
import glob
import json
import os
import sys

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, SCRIPT_DIR)
import ndt_filter_check as NF  # noqa: E402

OUT = NF.OUT_DIR
CACHE = os.path.join(OUT, 'cache')
SHOW = [('imu_bias_003', 'goal_012', 't1'), ('imu_bias_008', 'goal_012', 't1'),
        ('imu_scale', 'goal_012', 't2'), ('imu_stuck', 'goal_012', 't1')]
C = {'true': 'black', 'current': '#ff7f0e', 'A': '#1f77b4', 'autoware': '#7f7f7f'}


def grid(camp, goal=None, trial=None):
    pat = f'{camp}__{goal or "*"}__{trial or "t"}*.grid.npz'
    return [(os.path.basename(p), dict(np.load(p))) for p in sorted(glob.glob(os.path.join(CACHE, pat)))]


def filter_comparison(bias_all, cal, R, ref):
    fig, axes = plt.subplots(len(SHOW), 2, figsize=(13, 2.7 * len(SHOW)), squeeze=False)
    for r, (camp, goal, tri) in enumerate(SHOW):
        items = grid(camp, goal, tri)
        if not items:
            continue
        x = items[0][1]
        t0 = x['fw'][0, 0]
        m = x['t'] >= t0 - 20
        t = x['t'][m] - t0
        est = {v: NF.run(x, bias_all, cal, R, ref, v)[m] for v in ('current', 'A')}
        # lost lock: NVTL below the gate, or no NDT pose in the last 0.5 s
        lost = np.nan_to_num(x['nvtl'], nan=np.inf) < ref['nvtl_min']
        have = np.isfinite(x['nvtl']).astype(float)
        lost |= np.convolve(have, np.ones(5), mode='full')[:len(have)] == 0
        for c, (i, lab, unit, f) in enumerate(((0, 'heading', 'deg', lambda a: np.degrees(NF.W(a))),
                                                   (2, 'lateral', 'm', lambda a: a))):
            ax = axes[r, c]
            for a, b in x['fw']:
                ax.axvspan(a - t0, min(b, x['t'][-1]) - t0, color='#d62728', alpha=0.08, lw=0)
            lo = lost[m]
            ax.fill_between(t, 0, 1, where=lo, transform=ax.get_xaxis_transform(), color='grey', alpha=0.25, lw=0)
            ax.plot(t, f(x['true'][m, i]), color=C['true'], lw=1.4, label='true error (estimate - truth)')
            ax.plot(t, f(est['current'][:, i]), color=C['current'], lw=1.1, label='filter, current (delta = 0 when healthy)')
            ax.plot(t, f(est['A'][:, i]), color=C['A'], lw=1.1, ls='--', label='filter, fix A (estimate - NDT)')
            ax.set_ylabel(f'{lab} [{unit}]', fontsize=8)
            ax.tick_params(labelsize=7)
            ax.set_title(f'{camp} {goal}/{tri}: {lab}', fontsize=9)
    axes[0, 0].legend(fontsize=7, loc='upper left')
    for ax in axes[-1]:
        ax.set_xlabel('s since first fault onset', fontsize=8)
    fig.suptitle('2b pose-error estimate: current update vs fix A (heading wrapped to +-180 deg; red = fault on, '
                 'grey = NDT lost lock or silent, no update)', fontsize=11)
    fig.tight_layout(rect=[0, 0, 1, 0.97])
    fig.savefig(os.path.join(OUT, 'filter_comparison.png'), dpi=130)
    plt.close(fig)


def nvtl_separation(ref):
    fig, axes = plt.subplots(1, 2, figsize=(13, 4.6))
    for ax, (i, lab, unit, f) in zip(axes, ((0, 'heading', 'deg', np.degrees), (2, 'lateral', 'm', lambda a: a))):
        for kind, pat, col, s in (('nominal (78 trials)', 'nominal__*', '#7f7f7f', 2),
                                  ('IMU faults (24 trials)', 'imu_*', '#d62728', 4)):
            nv, er = [], []
            for p in glob.glob(os.path.join(CACHE, pat + '.grid.npz')):
                x = np.load(p)
                ok = np.isfinite(x['nvtl']) & np.isfinite(x['z']).all(1)
                nv.append(x['nvtl'][ok])
                e = x['true'][ok, i] - x['z'][ok, i]
                er.append(np.abs(f(NF.W(e) if i == 0 else e)))
            nv, er = np.concatenate(nv), np.concatenate(er)
            ax.scatter(nv, np.maximum(er, 1e-4), s=s, alpha=0.35, color=col, lw=0, label=kind)
        ax.axvline(ref['nvtl_min'], color='black', ls='--', lw=1.2, label=f'gate: nominal minimum {ref["nvtl_min"]:.2f}')
        ax.set_yscale('log')
        ax.set_xlabel('NDT NVTL score', fontsize=9)
        ax.set_ylabel(f'|NDT error| {lab} [{unit}]', fontsize=9)
        ax.tick_params(labelsize=8)
    axes[0].legend(fontsize=8, loc='upper right', markerscale=3)
    fig.suptitle("NDT's own error vs its NVTL score: right of the gate NDT is accurate, left of it NDT has lost lock",
                 fontsize=11)
    fig.tight_layout(rect=[0, 0, 1, 0.94])
    fig.savefig(os.path.join(OUT, 'nvtl_separation.png'), dpi=130)
    plt.close(fig)


def error_left():
    res = json.load(open(os.path.join(OUT, 'filter_check.json')))['faults']
    rows = [(c, k, v) for c, d in res.items() for k, v in d.items()]
    fig, axes = plt.subplots(2, 1, figsize=(13, 7), sharex=True)
    x = np.arange(len(rows))
    for ax, (key, lab) in zip(axes, (('psi_rms', 'heading RMS [deg]'), ('lat_rms', 'lateral RMS [m]'))):
        for j, (var, mk) in enumerate((('autoware', 'o'), ('current', 's'), ('A', 'D'))):
            ax.scatter(x + (j - 1) * 0.22, [max(r[2][var][key], 1e-3) for r in rows], marker=mk, s=28,
                       color=C[var], label={'autoware': 'Autoware (no correction)', 'current': 'current update',
                                            'A': 'fix A'}[var], zorder=3)
        ax.set_yscale('log')
        ax.set_ylabel(lab, fontsize=9)
        ax.grid(axis='y', alpha=0.3)
        camps = [r[0] for r in rows]
        for b in [i for i in range(1, len(camps)) if camps[i] != camps[i - 1]]:
            ax.axvline(b - 0.5, color='grey', lw=0.8)
    axes[0].legend(fontsize=8, loc='upper left', ncol=3)
    axes[1].set_xticks(x)
    axes[1].set_xticklabels([f'{r[0].replace("imu_", "")}\n{r[1]}' for r in rows], fontsize=6.5, rotation=90)
    axes[0].set_title('Pose error left in the fault window (onset to 10 s after the last window), every IMU trial; '
                      'TL campaigns not collected yet', fontsize=10)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, 'error_left.png'), dpi=130)
    plt.close(fig)


def main():
    nom = [x for _, x in grid('nominal')]
    bias_all, _, cal, R, ref = NF.calibrate(nom)
    filter_comparison(bias_all, cal, R, ref)
    nvtl_separation(ref)
    error_left()
    print(f'Saved figures in {OUT}')


if __name__ == '__main__':
    main()
