#!/usr/bin/env python3
"""Review check (2026-12-04): the v3 explain step on the real closed-loop fault trials (dev and
held-out), against v2's saved results: detection, side, and the error model it picks. Explain
step only (no twin, no response)."""
import json, os, sys
from multiprocessing import Pool
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import importlib
MOD = sys.argv[1] if len(sys.argv) > 1 else 'explain_v3'
X = importlib.import_module(MOD)
X = getattr(X, 'B', X)
V, E, P = X.V, X.E, X.P
OUT = os.path.join(E.REPO, 'experiments', 'analysis', 'fault_model_review')


def one(key):
    z = P.load_cache(key)
    camp = key.split('__')[0]
    if camp.startswith('lidar_'):
        lf, lp, onset, off, tw = E.lidar_truth(E.trial_dir(key), z)
        fam = 'lidar'
        truth = lf
        if onset is None:
            return {'trial': key, 'skipped': True}
    else:
        fault = json.loads(str(z['fault']))
        wins = P.windows_from_fault(fault, z['fw'])
        onset = wins[0]['on']
        offs = [w['off'] for w in wins if w['off'] < 1e11]
        off = max(offs) if offs else z['gt'][-1, 0]
        fam, truth = 'imu', fault.get('imu_fault')
    ch = X.channels(z)
    det, chan, pre = X.detect(ch, onset, off)
    r = {'trial': key, 'family': fam, 'truth': truth, 'detect_s': None if det is None else round(det - onset, 2),
         'channel': chan, 'pre_fa': pre}
    if det is None or chan == 'lost':
        return r
    side_t, side, (te, sel, fits) = X.explain(ch, det, z['gt'][-1, 0] - 1)
    r.update(side=X.SIDE[fits[sel['best']]['sensor']] if side not in (None, 'none') else side,
             side_s=None if side_t is None else round(side_t - onset, 2), decision_s=round(te - onset, 2),
             best=sel['best'], plausible=sel['plausible'])
    return r


def main():
    rows = []
    v2 = {}
    for fn in ('v2_eval.json', 'v2_eval_heldout.json'):
        for r in json.load(open(os.path.join(E.OUT, fn)))['rows']:
            v2[r['trial']] = r
    keys = sorted(v2)
    with Pool(6) as pool:
        rows = [r for r in pool.map(one, keys) if not r.get('skipped')]
    split = {k: ('heldout' if k in {r['trial'] for r in json.load(open(os.path.join(E.OUT, 'v2_eval_heldout.json')))['rows']}
                 else 'dev') for k in keys}
    L = [f'# {MOD} explain step on the real fault trials (explain only)', '',
         '| set | trials | detected (v2 / v3) | side decided (v2 / v3) | right side (v2 / v3) | v3 best model (top) | v3 decision s median (v2) |',
         '|---|---|---|---|---|---|---|']
    for grp, sel in (('dev IMU', lambda r: r['family'] == 'imu' and split[r['trial']] == 'dev'),
                     ('dev LiDAR', lambda r: r['family'] == 'lidar' and split[r['trial']] == 'dev'),
                     ('held-out LiDAR', lambda r: r['family'] == 'lidar' and split[r['trial']] == 'heldout')):
        R = [r for r in rows if sel(r)]
        want = 'gyro' if 'IMU' in grp else 'ndt'
        d3 = [r for r in R if r.get('detect_s') is not None]
        d2 = [r for r in R if v2[r['trial']].get('detect_s') is not None]
        s3 = [r for r in R if r.get('side') not in (None,)]
        s2 = [r for r in R if v2[r['trial']].get('side_s') is not None]
        ok3 = [r for r in s3 if r.get('side') == want]
        ok2 = [r for r in s2 if v2[r['trial']].get('side') == want]
        top = {}
        for r in s3:
            top[r['best']] = top.get(r['best'], 0) + 1
        dm3 = np.median([r['decision_s'] for r in s3 if r.get('decision_s') is not None]) if s3 else float('nan')
        dm2 = np.median([v2[r['trial']]['decision_s'] - 0.3 for r in R if v2[r['trial']].get('decision_s') is not None])
        L.append(f"| {grp} | {len(R)} | {len(d2)} / {len(d3)} | {len(s2)} / {len(s3)} | {len(ok2)} / {len(ok3)} | "
                 f"{', '.join(f'{k} {v}' for k, v in sorted(top.items(), key=lambda kv: -kv[1])[:4])} | {dm3:.2f} ({dm2:.2f}) |")
    L += ['', 'Trials where v2 and v3 differ in side:', '']
    for r in rows:
        a, b = v2[r['trial']].get('side'), r.get('side')
        if a != b:
            L.append(f"- {r['trial']} ({r['truth']}): v2 {a} / v3 {b} ({r.get('best')}; channel {r.get('channel')})")
    md = '\n'.join(L) + '\n'
    json.dump(rows, open(os.path.join(OUT, f'{MOD}_real.json'), 'w'), indent=0, default=P._json)
    open(os.path.join(OUT, f'{MOD}_real.md'), 'w').write(md)
    print(md)


if __name__ == '__main__':
    main()
