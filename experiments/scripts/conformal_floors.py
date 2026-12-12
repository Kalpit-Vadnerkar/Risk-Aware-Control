#!/usr/bin/env python3
"""Split-conformal alarm thresholds for the three v3 residuals (2026-12-11, "v3.1").

Replaces the v3 rule "1.2 x the largest value seen in 6 nominal drives" (framework_eval_floors.json,
explain_v3.floor_k) with a conformal quantile. Nothing else in v3 changes.

Score: one per 1 s block of fault-free driving (moving, v > 1 m/s, first 5 s skipped), per residual
r in {C (|R1|, deg), K (|K1|, deg), Y (|L1|, m)}: the block maximum of |r|. Threshold for residual r:
the ceil((n+1)(1 - alpha/3))-th smallest of its n calibration scores. If blocks are exchangeable,
a new fault-free block alarms on residual r with probability <= alpha/3, so the union alarm
(any of the three) fires in a fault-free second with probability <= alpha (Bonferroni).
alpha = 0.0003 (2026-12-11): with n = 12571 calibration seconds the quantile is the calibration
maximum, the smallest level these data support: per residual P <= 1/(n+1), all three <= 0.024 % of
fault-free seconds, < 0.9 false alarms per hour. alpha = 0.001 (thresholds 0.195 deg / 1.11 deg /
0.115 m) was checked first: 4 one-sample pre-onset alarms (2 in live trials), each a real small NDT
jump the explanation confirmed as NDT, so it would have corrected NDT in fault-free driving.

Calibration set (fault-free, never the held-out check):
  every nominal drive (78, 26 routes; caches from extract_nominal_residual_cache.py, a separate dir)
  + lidar_relay_nominal (7) + the pre-onset part
  (start + 5 s .. onset - 1 s) of every trial in the development split (v3_eval_idp_live_hc_gr8).
Held-out check: live_nominal (6 drives, 10 Dec) + the pre-onset part of the held-out split.

  python3 conformal_floors.py fit [--alpha 0.0003]   # writes experiments/configs/framework_eval_floors_conformal.json
  python3 conformal_floors.py show

Use:  import conformal_floors as CF; CF.apply()   # before any detect / supervisor call
apply() swaps R1_deg, L1_m and the K floor in place for the conformal ones (the frozen modules read
them through E.floors() / X.floor_k(), so nothing frozen is edited). lost_s, beta_deg and the gyro
frozen-sd tests are not residual thresholds and stay as they were.
"""
import argparse
import glob
import json
import os
import sys
from multiprocessing import Pool

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
REPO = os.path.dirname(os.path.dirname(HERE))
NOM_CACHE = os.path.join(REPO, 'experiments', 'analysis', 'conformal_floors', 'nominal_cache')
CONF_FILE = os.path.join(REPO, 'experiments', 'configs', 'framework_eval_floors_conformal.json')
FE = os.path.join(REPO, 'experiments', 'analysis', 'framework_eval')
DEV = 'v3_eval_idp_live_hc_gr8.json'
HELDOUT = 'v3_eval_heldout_idp_live_hc_gr8.json'
SCORES = os.path.join(REPO, 'experiments', 'analysis', 'conformal_floors', 'scores.npz')
ALPHA = 0.0003
BLOCK_S = 1.0
_CONF = None


def _rows(f):
    return json.load(open(os.path.join(FE, f)))['rows']


def _blocks(args):
    """(key, end) -> array (n_blocks, 3) of per-block max |R1|, |K1|, |L1|."""
    import predict_imu_sweep as P
    import explain_v3s as XS          # the method's K: slip-aware (explain_v3.SLIP = True)
    X = XS.B
    key, end = args
    f = os.path.join(NOM_CACHE, key + '.npz')
    z = dict(np.load(f, allow_pickle=False)) if os.path.exists(f) else P.load_cache(key)
    ch = X.channels(z)
    t = ch['t']
    m = (t > t[0] + 5) & (ch['s']['v'] > 1.0) & (t < end)
    R, K, L = np.abs(ch['s']['R1']), np.abs(X.k1(ch)), np.abs(ch['s']['L1'])
    out = []
    for a in np.arange(t[0] + 5, min(t[-1], end), BLOCK_S):
        w = m & (t >= a) & (t < a + BLOCK_S)
        if w.sum() >= 3:
            out.append((R[w].max(), K[w].max(), L[w].max()))
    return key, np.array(out).reshape(-1, 3)


def sets():
    import predict_imu_sweep as P
    import framework_offline_eval as E
    names = lambda c: sorted(os.path.basename(k)[:-4] for k in glob.glob(os.path.join(P.CACHE_DIR, f'{c}__*.npz')))
    nom = sorted(os.path.basename(k)[:-4] for k in glob.glob(os.path.join(NOM_CACHE, 'nominal__*.npz')))
    nom = nom or json.load(open(E.FLOOR_FILE))['trials']     # all 78 nominal drives once extracted
    cal = [(k, 1e12) for k in nom + names('lidar_relay_nominal')]
    cal += [(r['trial'], r['onset_t'] - 1.0) for r in _rows(DEV) if r.get('onset_t')]
    ho = [(k, 1e12) for k in names('live_nominal')]
    ho += [(r['trial'], r['onset_t'] - 1.0) for r in _rows(HELDOUT) if r.get('onset_t')]
    return cal, ho


def quantile(scores, alpha):
    n = len(scores)
    k = int(np.ceil((n + 1) * (1 - alpha)))
    return float('inf') if k > n else float(np.sort(scores)[k - 1])


def fit(alpha=ALPHA, jobs=5):
    cal, ho = sets()
    with Pool(jobs) as p:
        C = dict(p.map(_blocks, cal))
        H = dict(p.map(_blocks, ho))
    Ca = np.vstack([v for v in C.values() if len(v)])
    Ha = np.vstack([v for v in H.values() if len(v)])
    os.makedirs(os.path.dirname(SCORES), exist_ok=True)
    np.savez(SCORES, cal=Ca, heldout=Ha)
    q = [quantile(Ca[:, j], alpha / 3) for j in range(3)]
    over = Ha > np.array(q)
    res = {'method': 'split conformal, per-residual quantile at alpha/3 (Bonferroni), 1 s block maxima',
           'alpha_per_s': alpha, 'block_s': BLOCK_S,
           'R1_deg': q[0], 'K1_deg': q[1], 'L1_m': q[2],
           'n_cal_blocks': int(len(Ca)), 'n_cal_trials': len(C),
           'cal_max': [float(x) for x in Ca.max(0)],
           'heldout': {'n_blocks': int(len(Ha)), 'n_trials': len(H),
                       'blocks_over': [int(x) for x in over.sum(0)], 'blocks_any_over': int(over.any(1).sum()),
                       'max': [float(x) for x in Ha.max(0)]},
           'v3_rule': {'R1_deg': None, 'K1_deg': None, 'L1_m': None},
           'cal_trials': sorted(C), 'heldout_trials': sorted(H)}
    import framework_offline_eval as E
    import explain_v3s as XS
    X = XS.B
    old = json.load(open(E.FLOOR_FILE))
    restore()
    res['v3_rule'] = {'R1_deg': old['R1_deg'], 'K1_deg': X.floor_k(), 'L1_m': old['L1_m']}
    json.dump(res, open(CONF_FILE, 'w'), indent=1)
    global _CONF
    _CONF = None
    apply()
    return res


def scores_cached():
    z = np.load(SCORES)
    return {'cal': {'all': z['cal']}, 'heldout': {'all': z['heldout']}}


def load():
    global _CONF
    if _CONF is None:
        _CONF = json.load(open(CONF_FILE))
    return _CONF


def apply():
    """Make E.floors() and X.floor_k() return the conformal thresholds (idempotent).

    Called at import by explain_v3s (v3.1, 2026-12-11), so every user of the v3 decision (offline
    evaluator, supervisor_core, the live node) gets these thresholds. restore() goes back to v3's."""
    import framework_offline_eval as E
    import explain_v3s as XS
    X = XS.B
    c = load()
    F = E.floors()
    F['R1_deg'], F['L1_m'] = c['R1_deg'], c['L1_m']
    F['thresholds'] = 'conformal'
    X.FLOOR_K = c['K1_deg']
    return c


def restore():
    """Back to the v3 thresholds (1.2 x the max of 6 nominal drives), for v3-vs-v3.1 comparisons."""
    import framework_offline_eval as E
    import explain_v3s as XS
    F = E.floors()
    old = json.load(open(E.FLOOR_FILE))
    F['R1_deg'], F['L1_m'] = old['R1_deg'], old['L1_m']
    F.pop('thresholds', None)
    XS.B.FLOOR_K = None          # floor_k() recomputes the v3 rule on next use


def active():
    """'conformal' or 'v3': which thresholds are in force."""
    import framework_offline_eval as E
    return E.floors().get('thresholds', 'v3')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', choices=('fit', 'show'))
    ap.add_argument('--alpha', type=float, default=ALPHA)
    a = ap.parse_args()
    r = fit(a.alpha) if a.cmd == 'fit' else load()
    print({k: v for k, v in r.items() if k not in ('cal_trials', 'heldout_trials')})


if __name__ == '__main__':
    main()
