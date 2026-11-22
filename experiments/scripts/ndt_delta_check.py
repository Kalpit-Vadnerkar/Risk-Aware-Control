#!/usr/bin/env python3
"""Fix A for the 2b pose-error filter: does estimate - NDT measure the pose
error delta? Model-free, raw bags only (new recording: the NDT pose before
fusion is in every bag since 2026-11-21).

At every NDT pose (scan time, header clock):
  meas  = EKF estimate - NDT pose      (what the filter could use)
  true  = EKF estimate - AWSIM truth   (what it should measure)
  noise = true - meas = NDT - truth    (NDT's own error)
all as (psi, x, y) in the estimate's heading frame (pose_gaps convention).

The filter today updates with the pseudo-measurement delta = 0 whenever NDT
looks healthy; that is the same as assuming meas = 0. This script asks:
  nominal  how large is NDT's own error (sets R for a real measurement)?
  faults   does meas follow true, or does NDT stay with the EKF prior
           (slope of meas on true: 1 = measures delta, 0 = copies the EKF)?
           while the error is outside the nominal band, how often does NDT
           still look healthy (the "healthy => delta = 0" failure) and how
           often does meas flag it?

Outputs in experiments/analysis/ndt_delta/: summary.json, one figure per
fault campaign, per-trial caches (cache/).
  source ROS + Autoware; python3 experiments/scripts/ndt_delta_check.py
"""
import argparse
import json
import os
import sys
from multiprocessing import Pool

import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_DIR = os.path.dirname(os.path.dirname(SCRIPT_DIR))
sys.path.insert(0, os.path.join(REPO_DIR, 'experiments', 'lib'))
import pose_gaps as PG  # noqa: E402
from trials import campaign_of, campaigns, fault_campaigns, fault_log, goal_of, trial_dirs  # noqa: E402

OUT_DIR = os.path.join(REPO_DIR, 'experiments', 'analysis', 'ndt_delta')
AFTER_S = 10.0          # a fault window counts until this long after the fault turns off
COMP = ('psi', 'x', 'y')


def trial_key(d):
    return f'{campaign_of(d)}__{goal_of(d)}__{os.path.basename(d)}'


def fault_windows(d):
    on, out = None, []
    for e in fault_log(d):
        if e.get('event', '').endswith('_on'):
            on = e['sim_time_sec']
        elif e.get('event', '').endswith('_off') and on is not None:
            out.append((on, e['sim_time_sec']))
            on = None
    if on is not None:
        out.append((on, np.inf))
    return out


def load(d, no_cache=False):
    path = os.path.join(OUT_DIR, 'cache', trial_key(d) + '.npz')
    if os.path.exists(path) and not no_cache:
        return dict(np.load(path))
    bag = os.path.join(d, 'rosbag')
    B = PG.read_bag(bag, clock='header')
    N = PG.read_ndt(bag)
    ts, meas, true = PG.ndt_delta(B, N)
    est = B[PG.EST_TOPIC]
    v = np.interp(ts, est[:, 0], est[:, 4])
    z = {'t': ts, 'meas': meas, 'true': true, 'v': v,
         **{k: np.interp(ts, N[k][:, 0], N[k][:, 1]) if len(N[k]) else np.full(len(ts), np.nan)
            for k in PG.NDT_SCALARS},
         'fw': np.array(fault_windows(d)).reshape(-1, 2)}
    os.makedirs(os.path.dirname(path), exist_ok=True)
    np.savez(path, **z)
    return z


def _load_one(args):
    d, no_cache = args
    try:
        return d, load(d, no_cache)
    except Exception as e:  # noqa: BLE001  report and keep going
        print(f'  FAILED {trial_key(d)}: {e}', flush=True)
        return d, None


def in_fault(z):
    m = np.zeros(len(z['t']), bool)
    for a, b in z['fw']:
        m |= (z['t'] >= a) & (z['t'] <= b + AFTER_S)
    return m


def deg(a, c):
    return np.degrees(a) if c == 0 else a


def nominal_stats(nom):
    moving = [z['v'] > 1.0 for z in nom]
    noise = np.concatenate([(z['true'] - z['meas'])[m] for z, m in zip(nom, moving)])
    true = np.concatenate([z['true'][m] for z, m in zip(nom, moving)])
    meas = np.concatenate([z['meas'][m] for z, m in zip(nom, moving)])
    nvtl = np.concatenate([z['nvtl'][m] for z, m in zip(nom, moving)])
    s = {'n_samples': int(len(noise)),
         'ndt_error_abs': {c: {q: float(deg(np.quantile(np.abs(noise[:, i]), q / 100), i)) for q in (50, 95, 99)}
                           for i, c in enumerate(COMP)},
         'ndt_error_mean': {c: float(deg(noise[:, i].mean(), i)) for i, c in enumerate(COMP)},
         'ndt_error_std': {c: float(deg(noise[:, i].std(), i)) for i, c in enumerate(COMP)},
         'true_abs_q99': {c: float(deg(np.quantile(np.abs(true[:, i]), .99), i)) for i, c in enumerate(COMP)},
         'meas_abs_q99': {c: float(deg(np.quantile(np.abs(meas[:, i]), .99), i)) for i, c in enumerate(COMP)},
         'nvtl_q01': float(np.nanquantile(nvtl, .01)), 'nvtl_q50': float(np.nanquantile(nvtl, .5))}
    s['_band'] = {'true': np.quantile(np.abs(true), .99, 0), 'meas': np.quantile(np.abs(meas), .99, 0)}
    return s


def fault_stats(z, ns):
    m = in_fault(z) & np.isfinite(z['meas']).all(1)
    if not m.any():
        return None
    me = z['meas'][m]
    tr = z['true'][m]
    bt, bm = ns['_band']['true'], ns['_band']['meas']
    out = {'n': int(m.sum())}
    for i, c in enumerate(COMP):
        k = int(np.argmax(np.abs(tr[:, i])))
        big = np.abs(tr[:, i]) > bt[i]
        out[c] = {'true_max': float(deg(tr[k, i], i)), 'meas_at_max': float(deg(me[k, i], i)),
                  'slope': float((me[:, i] @ tr[:, i]) / max(tr[:, i] @ tr[:, i], 1e-12)),
                  'ndt_err_rms': float(deg(np.sqrt(np.mean((tr[:, i] - me[:, i]) ** 2)), i)),
                  'n_outside_band': int(big.sum()),
                  'flagged_by_meas': float(np.mean(np.abs(me[big, i]) > bm[i])) if big.any() else None,
                  'ndt_healthy_while_outside': (float(np.mean(z['nvtl'][m][big] >= ns['nvtl_q01']))
                                                if big.any() else None)}
    return out


def plot_campaign(camp, items, ns, out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    n = len(items)
    fig, axes = plt.subplots(n, 2, figsize=(13, 2.1 * n), squeeze=False)
    for r, (d, z) in enumerate(items):
        t0 = z['fw'][0, 0] if len(z['fw']) else z['t'][0]
        x = z['t'] - t0
        for c, (i, lab, unit) in enumerate(((0, 'heading', 'deg'), (2, 'lateral', 'm'))):
            ax = axes[r, c]
            for a, b in z['fw']:
                ax.axvspan(a - t0, min(b, z['t'][-1]) - t0, color='#d62728', alpha=0.10, lw=0)
            ax.axhspan(-deg(ns['_band']['true'][i], i), deg(ns['_band']['true'][i], i), color='grey', alpha=0.15, lw=0)
            ax.plot(x, deg(z['true'][:, i], i), color='black', lw=1.1, label='true (EKF - truth)')
            ax.plot(x, deg(z['meas'][:, i], i), color='#1f77b4', lw=0.9, alpha=0.85, label='measured (EKF - NDT)')
            ax.set_ylabel(f'{lab} [{unit}]', fontsize=8)
            ax.tick_params(labelsize=7)
            if r == 0:
                ax.set_title(f'{lab} error', fontsize=10)
            ax.text(0.01, 0.85, f'{goal_of(d)}/{os.path.basename(d)[:2]}', transform=ax.transAxes, fontsize=7)
    axes[0, 0].legend(fontsize=7, loc='upper right')
    for ax in axes[-1]:
        ax.set_xlabel('s since first fault onset', fontsize=8)
    fig.suptitle(f'{camp}: pose error measured by EKF - NDT vs true (red = fault on, grey = nominal 99% band)', fontsize=11)
    fig.tight_layout(rect=[0, 0, 1, 0.98])
    fig.savefig(out, dpi=120)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--workers', type=int, default=4)
    ap.add_argument('--no-cache', action='store_true')
    args = ap.parse_args()
    os.makedirs(OUT_DIR, exist_ok=True)

    nom_dirs = [d for c in campaigns('nominal') for d in trial_dirs(c)]
    fault_dirs = {c: trial_dirs(c) for c in fault_campaigns()}
    todo = nom_dirs + [d for ds in fault_dirs.values() for d in ds]
    print(f'{len(nom_dirs)} nominal, {sum(map(len, fault_dirs.values()))} fault trials', flush=True)
    with Pool(args.workers) as p:
        data = dict(p.map(_load_one, [(d, args.no_cache) for d in todo], chunksize=1))

    nom = [data[d] for d in nom_dirs if data.get(d) is not None]
    ns = nominal_stats(nom)
    summary = {'nominal': {k: v for k, v in ns.items() if k != '_band'}, 'faults': {}}
    print('\nNominal (moving), NDT error = NDT - truth in the estimate frame:')
    for c, unit in zip(COMP, ('deg', 'm', 'm')):
        e = ns['ndt_error_abs'][c]
        print(f'  {c:3s}: |err| p50 {e[50]:.3f}  p95 {e[95]:.3f}  p99 {e[99]:.3f} {unit}; '
              f'mean {ns["ndt_error_mean"][c]:+.3f}; true |delta| p99 {ns["true_abs_q99"][c]:.3f}')

    for camp, ds in fault_dirs.items():
        items = [(d, data[d]) for d in ds if data.get(d) is not None]
        if not items:
            print(f'\n{camp}: no trials')
            summary['faults'][camp] = {}
            continue
        print(f'\n{camp}  (n={len(items)})   per trial: max true / measured at that time, slope meas~true, '
              f'share outside band flagged by meas, share NDT healthy while outside')
        summary['faults'][camp] = {}
        for d, z in items:
            s = fault_stats(z, ns)
            summary['faults'][camp][f'{goal_of(d)}/{os.path.basename(d)}'] = s
            if s is None:
                print(f'  {goal_of(d)}/{os.path.basename(d)[:2]}: no samples in fault windows')
                continue
            row = []
            for c, unit in (('psi', 'deg'), ('y', 'm')):
                q = s[c]
                fl = '-' if q['flagged_by_meas'] is None else f"{q['flagged_by_meas']:.0%}"
                hl = '-' if q['ndt_healthy_while_outside'] is None else f"{q['ndt_healthy_while_outside']:.0%}"
                row.append(f"{c} {q['true_max']:+6.2f}/{q['meas_at_max']:+6.2f}{unit} slope {q['slope']:.2f} "
                           f"flag {fl} healthy {hl}")
            print(f'  {goal_of(d)}/{os.path.basename(d)[:2]}: ' + ' | '.join(row))
        plot_campaign(camp, items, ns, os.path.join(OUT_DIR, f'{camp}.png'))

    with open(os.path.join(OUT_DIR, 'summary.json'), 'w') as f:
        json.dump(summary, f, indent=1)
    print(f'\nSaved {OUT_DIR}/summary.json and per-campaign figures')


if __name__ == '__main__':
    main()
