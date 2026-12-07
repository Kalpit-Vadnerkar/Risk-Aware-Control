#!/usr/bin/env python3
"""Time series for a few framework_eval_v2 scenarios, for the framework brief (2026-12-04).

Same idea as framework_scenario_traces.py (v1), for the v2 evaluator. Reads the saved v2 rows
(v2_eval.json / v2_eval_heldout.json; run framework_eval_v2.py first), rebuilds the estimated
and response fault windows from them and reruns the twin for the series. Output is the flat
format the brief's page reads:
  C, K       heading residual and kinematic residual (deg, rebased just before onset)
  Y          NDT sideways motion (m, rebased)
  truth_lat / belief_lat / belief_psi   recorded
  pred_lat / pred_psi                   twin, estimated fault, no response
  resp_lat                              twin, true fault, under the chosen response (hold-out included)
  map                                   bird's-eye paths + lanelets (as v1)

  python3 experiments/scripts/framework_scenario_traces_v2.py [--out FILE]
"""
import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import framework_eval_v2 as V  # noqa: E402
import framework_scenario_traces as T1  # noqa: E402

E, P = V.E, V.P
SCENARIOS = [
    ('imu_scale__goal_007__t2_20261122_064105', 'dev'),
    ('imu_stuck__goal_007__t3_20261122_072607', 'dev'),
    ('imu_bias_003__goal_007__t1_20261122_051305', 'dev'),
    ('lidar_extr_yaw_all_50__goal_007__t1_20261129_160151', 'dev'),
    ('lidar_extr_yaw_all_50__goal_007__t4_20261129_213831', 'heldout'),
    ('lidar_extr_dy_all_10__goal_012__t3_20261129_205211', 'heldout'),
]


def rows():
    out = {}
    for fn in ('v2_eval.json', 'v2_eval_heldout.json'):
        for r in json.load(open(os.path.join(E.OUT, fn)))['rows']:
            out[r['trial']] = r
    return out


def lst(a, nd=4):
    return [None if x is None or not np.isfinite(x) else round(float(x), nd) for x in a]


def trace(key, split, row):
    z = P.load_cache(key)
    goal = key.split('__')[1]
    route = P._route(goal)
    gt = z['gt']
    onset = row['onset_t']
    det = onset + row['detect_s']
    t_r = onset + row['decision_s']
    t_h = min(gt[-1, 0] - 1, det + E.HORIZON_S)
    hold = row.get('hold') or None
    hold_side = hold['side'] if hold else None
    t_hold = onset + hold['t_s'] if hold else None
    kind = row['estimate']['kind']
    est = V.est_window(kind, row['fits'][kind], t_h) if kind in (row.get('fits') or {}) else None

    if row['family'] == 'imu':
        true_wins = P.windows_from_fault(json.loads(str(z['fault'])), z['fw'])
    else:
        _, _, _, _, tw = E.lidar_truth(E.trial_dir(key), z)
        true_wins = [tw] if tw else []
    runs = {'pred': T1.sim_series(key, [est] if est else [], onset, t_h)}
    rw = V.plan_windows(true_wins, hold_side, t_hold, row['choice'], t_r, est)
    prof = V.stop_profile(gt, t_r, 'gate') if row['choice'] == 'stop' else None
    runs['resp'] = T1.sim_series(key, rw, onset, t_h, prof=prof)

    cons = [E.first_t(row['autoware_horizon']), E.first_t(row['predicted_none'])]
    cons = [c for c in cons if c is not None]
    a, b = -4.0, min((max(cons) + 6.0) if cons else 14.0, t_h - onset)

    tr, psi, _, tlat, _ = P.recorded_series(z, route, P._sdf())
    e = z['est']
    ei = np.searchsorted(e[:, 0], tr).clip(0, len(e) - 1)
    blat = np.zeros(len(tr))
    hint = int(route.s_of_xy(e[ei[0], 1], e[ei[0], 2]) / route.ds)
    for k, i in enumerate(ei):
        hint, _, blat[k], _ = route.nearest(e[i, 1], e[i, 2], hint)
    grid, rec = T1.cut(tr - onset, {'truth_lat': tlat, 'belief_lat': blat, 'belief_psi': np.degrees(psi)}, a, b)

    ch = V.channels(z)
    t0 = onset - 0.3
    base = {c: float(np.interp(t0, ch['t'], ch[c])) for c in ('C', 'K', 'Y')}
    _, res = T1.cut(ch['t'] - onset, {c: ch[c] - base[c] for c in ('C', 'K', 'Y')}, a, b)
    tw = {}
    for name, L in runs.items():
        _, d = T1.cut(L['t'] - onset, {'lat': L['tlat'], 'psi': np.degrees(L['psi'])}, a, b)
        tw[name] = d

    # bird's-eye view (as v1)
    g = np.array(grid)
    gt_t, et = gt[:, 0] - onset, e[:, 0] - onset
    xy = {'truth': [np.interp(g, gt_t, gt[:, i], left=np.nan, right=np.nan) for i in (1, 2)]
          + [np.interp(g, gt_t, np.unwrap(gt[:, 3]), left=np.nan, right=np.nan)],
          'belief': [np.interp(g, et, e[:, i], left=np.nan, right=np.nan) for i in (1, 2)]
          + [np.interp(g, et, np.unwrap(e[:, 3]), left=np.nan, right=np.nan)]}
    for name in ('pred', 'resp'):
        L = runs[name]
        xy[name] = [np.interp(g, L['t'] - onset, L[c], left=np.nan, right=np.nan) for c in ('x', 'y')] + \
                   [np.interp(g, L['t'] - onset, np.unwrap(L['th']), left=np.nan, right=np.nan)]
    t_show = max(row['decision_s'] - 1.0, 0.0)
    i_d = int(np.argmin(np.abs(g - row['decision_s'])))
    x0, y0 = xy['truth'][0][i_d], xy['truth'][1][i_d]
    _, _, _, yaw0 = route.nearest(x0, y0, int(route.s_of_xy(x0, y0) / route.ds))
    t_resp = min(row['decision_s'], hold['t_s']) if hold else row['decision_s']
    keep = {'truth': g >= t_show - 3, 'belief': g >= t_show - 3, 'pred': g >= t_show, 'resp': g >= t_resp - 0.5}
    mp, box, polys = T1.map_patch({k: (*v, keep[k]) for k, v in xy.items()}, x0, y0, yaw0)

    co = lambda o: None if o is None else {k: o.get(k) for k in ('departure_s', 'lane_exit_s', 'peak_dev_m', 'consequential')}
    S = V.sig()
    return {
        'trial': key, 'split': split, 'family': row['family'], 'truth': row['truth'],
        'estimate': row['estimate'], 'selection': {k: row['selection'][k] for k in ('best', 'side', 'side_margin', 'plausible', 'bic')}
        if row.get('selection') else None,
        'detect_s': row['detect_s'], 'side_s': row.get('side_s'), 'hold': hold, 'decision_s': row['decision_s'],
        'early': row.get('early'), 'choice': row['choice'],
        'recorded': co(row['autoware_horizon']), 'predicted': co(row['predicted_none']),
        'response': co(row['chosen_outcome']),
        'stop_gate': co((row.get('cf') or {}).get('stop_gate')), 'stop_mrm': co((row.get('cf') or {}).get('stop_mrm')),
        'aw_first': row['autoware'].get('aw_first_error_s'), 'aw_mrm': row['autoware'].get('aw_mrm_s'),
        'noise': {'C': S['C'], 'K': S['K'], 'Y': S['Y']},
        't': grid, 'C': res['C'], 'K': res['K'], 'Y': res['Y'],
        'truth_lat': rec['truth_lat'], 'belief_lat': rec['belief_lat'], 'belief_psi': rec['belief_psi'],
        'pred_lat': tw['pred']['lat'], 'pred_psi': tw['pred']['psi'], 'resp_lat': tw['resp']['lat'],
        'map': {'paths': mp, 'lanelets': polys, 't_show': t_show},
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default=os.path.join(E.OUT, 'scenarios_v2.json'))
    a = ap.parse_args()
    R = rows()
    out = [trace(k, s, R[k]) for k, s in SCENARIOS]
    json.dump(out, open(a.out, 'w'), separators=(',', ':'))
    for r in out:
        print(r['trial'], r['choice'], 'hold', r['hold'], 'rec', r['recorded']['consequential'],
              'resp', r['response']['consequential'])
    print('wrote', a.out, os.path.getsize(a.out) // 1024, 'KB')


if __name__ == '__main__':
    main()
