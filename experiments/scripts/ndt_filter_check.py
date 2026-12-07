#!/usr/bin/env python3
"""Fix A through the 2b pose-error filter, model-free, against AWSIM truth
(follow-up of ndt_delta_check.py).

Same pose_error_filter (layer2_envelope.py), same input (per-step gaps,
pose_gaps.step_gaps, minus their nominal mean, leave-one-trial-out), on a
10 Hz grid on the header clock. Only the update differs:
  open     no update (the gaps alone)
  current  pseudo-measurement delta = 0, weight graded by NDT transform
           probability between its nominal median and 1% tail (the TP half of
           reference_health; the EKF-gate half needs /diagnostics, left out)
  A        measurement z = estimate - NDT pose at the scan time, R = NDT's own
           nominal error variance; used only while NVTL >= its nominal minimum
           (below it NDT has lost lock: ndt_delta_check.py, every sample with
           NDT error > 0.5 deg / 0.3 m had NVTL below the nominal minimum)
  A_nogate the same without the NVTL gate (why the gate is needed)
Layer 1 distrust is not used: the filter's update does not use it
(reference_health ignores D), so this is the same estimator layer2_envelope
runs, minus the EKF-gate half of the health weight.

Scores: nominal |delta_hat - delta_true| p50 / p99 and the p99.9 of
|delta_hat| (what the envelope gate would be); faults RMS / max of
|delta_true - delta_hat| from the first onset to 10 s after the last fault
window (or trial end). 'autoware' = no correction (delta_hat = 0).

  source ROS + Autoware + .venv; STGAT_GRAPH_FRAME=ego_v6 python3 experiments/scripts/ndt_filter_check.py
"""
import json
import os
import sys
from multiprocessing import Pool

import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, SCRIPT_DIR)
import layer2_envelope as LE  # noqa: E402
import ndt_delta_check as ND  # noqa: E402
import pose_gaps as PG  # noqa: E402
from step_gap_filter_check import bands_from  # noqa: E402
from trials import campaigns, fault_campaigns, goal_of, trial_dirs  # noqa: E402

OUT_DIR = ND.OUT_DIR
W = PG.wrap
VARIANTS = ('open', 'current', 'A', 'A_nogate')
NDT_MATCH_S = 0.05      # a grid step gets z when an NDT scan time is this close


def grid_data(d):
    path = os.path.join(OUT_DIR, 'cache', ND.trial_key(d) + '.grid.npz')
    if os.path.exists(path):
        return d, dict(np.load(path))
    try:
        bag = os.path.join(d, 'rosbag')
        B = PG.read_bag(bag, clock='header')
        N = PG.read_ndt(bag)
        est = B[PG.EST_TOPIC]
        ta = np.arange(est[0, 0], est[-1, 0], LE.DT)
        g, true = PG.step_gaps(B, ta)
        rh = PG.step_yaw_rate(B, ta)
        v = np.interp(ta, est[:, 0], est[:, 4])
        nt = N['pose'][:, 0]
        j = np.clip(np.searchsorted(nt, ta), 1, len(nt) - 1)
        j = np.where(np.abs(nt[j - 1] - ta) < np.abs(nt[j] - ta), j - 1, j)
        hit = np.abs(nt[j] - ta) <= NDT_MATCH_S
        _, meas, _ = PG.ndt_delta(B, N, nt[j])
        z = np.where(hit[:, None], meas, np.nan)
        sc = {k: np.where(hit, np.interp(nt[j], N[k][:, 0], N[k][:, 1]), np.nan) for k in ('nvtl', 'tp')}
        out = {'t': ta, 'g': g, 'true': true, 'rh': rh, 'v': v, 'z': z, **sc,
               'fw': np.array(ND.fault_windows(d)).reshape(-1, 2)}
        np.savez(path, **out)
        return d, out
    except Exception as e:  # noqa: BLE001
        print(f'  FAILED {ND.trial_key(d)}: {e}', flush=True)
        return d, None


def run(x, bias, cal, R, ref, var):
    t, n = x['t'], len(x['t'])
    g = x['g'] - bias
    if var == 'open':
        w, z = np.zeros(n), None
    elif var == 'current':
        p01, p50 = ref['tp']
        w, z = np.nan_to_num(np.clip((x['tp'] - p01) / max(p50 - p01, 1e-6), 0, 1)), None
    else:
        ok = np.isfinite(x['nvtl']) & ((x['nvtl'] >= ref['nvtl_min']) if var == 'A' else True)
        w, z = ok.astype(float), x['z']
    d, _ = LE.pose_error_filter(t, g, x['v'], w, cal, r_hat=x['rh'], mid=True, z=z, R=R)
    return d


def calibrate(nom):
    """Nominal step-gap bias (pooled and leave-one-trial-out), drift bands,
    NDT error variance R and the update references."""
    moving = [x['v'] > 1.0 for x in nom]
    gsum = sum(x['g'][m].sum(0) for x, m in zip(nom, moving))
    gn = sum(int(m.sum()) for m in moving)
    bias_all = gsum / gn
    bias_loo = [(gsum - x['g'][m].sum(0)) / (gn - m.sum()) for x, m in zip(nom, moving)]
    cal = {'bands': bands_from([(x['t'] - x['t'][0], x['g'] - b) for x, b in zip(nom, bias_loo)])}
    nv = np.concatenate([x['nvtl'][m] for x, m in zip(nom, moving)])
    tp = np.concatenate([x['tp'][m] for x, m in zip(nom, moving)])
    noise = np.concatenate([(x['true'] - x['z'])[m] for x, m in zip(nom, moving)])
    noise = noise[np.isfinite(noise).all(1)]
    noise[:, 0] = W(noise[:, 0])
    ref = {'nvtl_min': float(np.nanmin(nv)), 'tp': (float(np.nanquantile(tp, .01)), float(np.nanquantile(tp, .5)))}
    return bias_all, bias_loo, cal, np.diag(noise.var(0)), ref


def main():
    os.makedirs(os.path.join(OUT_DIR, 'cache'), exist_ok=True)
    nom_dirs = [d for c in campaigns('nominal') for d in trial_dirs(c)]
    fault_dirs = {c: trial_dirs(c) for c in fault_campaigns()}
    with Pool(4) as p:
        data = dict(p.map(grid_data, nom_dirs + [d for ds in fault_dirs.values() for d in ds], chunksize=1))
    nom = [data[d] for d in nom_dirs if data.get(d) is not None]
    bias_all, bias_loo, cal, R, ref = calibrate(nom)
    moving = [x['v'] > 1.0 for x in nom]
    bands = cal['bands']
    print(f'{len(nom)} nominal trials; step band at 3 s: heading {np.degrees(LE.drift_band(bands, 3, "Psi")):.2f} deg, '
          f'lateral {LE.drift_band(bands, 3, "Y"):.2f} m; R std {np.degrees(np.sqrt(R[0, 0])):.3f} deg, '
          f'{np.sqrt(R[1, 1]):.3f} / {np.sqrt(R[2, 2]):.3f} m; NVTL gate {ref["nvtl_min"]:.2f}')

    res = {'ref': ref, 'R_std': [float(np.sqrt(R[i, i])) for i in range(3)], 'nominal': {}, 'faults': {}}
    for var in VARIANTS:
        E, M = [], []
        for x, b, m in zip(nom, bias_loo, moving):
            dh = run(x, b, cal, R, ref, var)
            E.append(np.abs(np.stack([W(dh[:, 0] - x['true'][:, 0]), dh[:, 2] - x['true'][:, 2]], -1))[m])
            M.append(np.abs(dh[:, [0, 2]])[m])
        E, M = np.concatenate(E), np.concatenate(M)
        res['nominal'][var] = {'psi_p50_deg': float(np.degrees(np.median(E[:, 0]))),
                               'psi_p99_deg': float(np.degrees(np.quantile(E[:, 0], .99))),
                               'lat_p50_m': float(np.median(E[:, 1])), 'lat_p99_m': float(np.quantile(E[:, 1], .99)),
                               'gate_psi_deg': float(np.degrees(np.quantile(M[:, 0], .999))),
                               'gate_lat_m': float(np.quantile(M[:, 1], .999))}
    T = np.concatenate([np.abs(x['true'][m]) for x, m in zip(nom, moving)])
    res['nominal']['autoware'] = {'psi_p50_deg': float(np.degrees(np.median(T[:, 0]))),
                                  'psi_p99_deg': float(np.degrees(np.quantile(T[:, 0], .99))),
                                  'lat_p50_m': float(np.median(T[:, 2])), 'lat_p99_m': float(np.quantile(T[:, 2], .99))}
    print('\nNOMINAL (moving): |estimate - true pose error|; gate = p99.9 of |estimate|')
    for k, v in res['nominal'].items():
        print(f'  {k:9s} ' + ', '.join(f'{a} {b:.3f}' for a, b in v.items()))

    cols = ('autoware',) + VARIANTS
    print('\nFAULTS: error left (heading deg / lateral m), RMS [max] from first onset to 10 s after the last window')
    print(f"{'trial':28s} " + ' '.join(f'{c:>22s}' for c in cols))
    for camp, ds in fault_dirs.items():
        res['faults'][camp] = {}
        if not ds:
            print(f'{camp}: no trials')
            continue
        for d in ds:
            x = data.get(d)
            if x is None or not len(x['fw']):
                continue
            m = (x['t'] >= x['fw'][0, 0]) & (x['t'] <= min(x['fw'][-1, 1], x['t'][-1]) + ND.AFTER_S)
            r = {}
            for c in cols:
                dh = np.zeros_like(x['true']) if c == 'autoware' else run(x, bias_all, cal, R, ref, c)
                ep = np.degrees(np.abs(W(x['true'][m, 0] - dh[m, 0])))
                el = np.abs(x['true'][m, 2] - dh[m, 2])
                r[c] = {'psi_rms': float(np.sqrt((ep ** 2).mean())), 'lat_rms': float(np.sqrt((el ** 2).mean())),
                        'psi_max': float(ep.max()), 'lat_max': float(el.max())}
            key = f'{goal_of(d)}/{os.path.basename(d)[:2]}'
            res['faults'][camp][key] = r
            print(f'{camp[:13] + " " + key:28s} ' + ' '.join(
                f"{r[c]['psi_rms']:5.1f}/{r[c]['lat_rms']:4.2f} [{r[c]['psi_max']:5.1f}/{r[c]['lat_max']:4.1f}]"
                for c in cols))
    with open(os.path.join(OUT_DIR, 'filter_check.json'), 'w') as f:
        json.dump(res, f, indent=1)
    print(f'\nSaved {OUT_DIR}/filter_check.json')


if __name__ == '__main__':
    main()
