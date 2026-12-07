#!/usr/bin/env python3
"""Time series for a few framework_offline_eval scenarios, for plotting (2026-12-03).

For each trial, rerun the frozen chain (framework_offline_eval.evaluate) and keep the
series the summary rows throw away:
  residual   cumulative heading residual (NDT heading change - gyro integral) and the
             1 s sideways NDT motion, with the frozen nominal floors
  belief     what Autoware believes: EKF heading error vs truth, EKF lateral position on
             the path (recorded)
  truth      AWSIM ground truth lateral deviation from the path (recorded)
  predicted  the twin (predict_imu_sweep.simulate) driven by the ESTIMATED fault: its
             true lateral deviation and its EKF heading error
  fidelity   the twin driven by the TRUE fault (the twin's own error, separate from the
             estimation error)
  response   the twin under the chosen response with the TRUE fault (the counterfactual)
             and, for contrast, under a stop
  map        bird's-eye positions and headings of all of the above, in a local frame (u along the
             lane at the decision time, v to the left, metres), plus the nearby lanelet polygons
Times are seconds from fault onset. Writes experiments/analysis/framework_eval/scenarios.json.

  python3 experiments/scripts/framework_scenario_traces.py
"""
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import framework_offline_eval as E  # noqa: E402

P = E.P
sys.path.insert(0, os.path.join(E.REPO, 'experiments', 'lib'))
_MAP = None


def lanelet_map():
    global _MAP
    if _MAP is None:
        from plotting import load_map   # needs ROS + Autoware + venv (lanelet2, MGRS projector)
        _MAP = load_map(P.MAP_FILE)
    return _MAP


def map_patch(series, x0, y0, yaw0, pad=8.0):
    """Rotate every (x, y, yaw) series into (u, v) about (x0, y0), u along yaw0; return the
    rotated series, their bounding box (+pad) and the lanelet polygons that reach into it."""
    c, s_ = np.cos(yaw0), np.sin(yaw0)
    rot = lambda x, y: (c * (x - x0) + s_ * (y - y0), -s_ * (x - x0) + c * (y - y0))
    out, us, vs = {}, [], []
    for k, (x, y, th, keep) in series.items():
        u, v = rot(np.asarray(x, float), np.asarray(y, float))
        h = P.wrap(np.asarray(th, float) - yaw0)
        out[k] = [[None if not (np.isfinite(a) and m) else round(float(a), 2) for a, m in zip(arr, keep)]
                  for arr in (u, v, np.degrees(h))]
        us += list(u[keep & np.isfinite(u)]); vs += list(v[keep & np.isfinite(v)])
    box = [min(us) - pad, max(us) + pad, min(vs) - pad, max(vs) + pad]
    polys = []
    for ll in lanelet_map().laneletLayer:
        pts = [(q.x, q.y) for q in ll.leftBound] + [(q.x, q.y) for q in reversed(list(ll.rightBound))]
        U, V = rot(np.array([q[0] for q in pts]), np.array([q[1] for q in pts]))
        if (U.max() < box[0] - 30 or U.min() > box[1] + 30 or V.max() < box[2] - 30 or V.min() > box[3] + 30):
            continue
        polys.append([[round(float(a), 2), round(float(b), 2)] for a, b in zip(U, V)])
    return out, [round(b, 2) for b in box], polys
SCENARIOS = [
    ('imu_scale__goal_007__t2_20261122_064105', 'dev'),
    ('imu_bias_003__goal_007__t1_20261122_051305', 'dev'),
    ('imu_stuck__goal_007__t3_20261122_072607', 'dev'),
    ('lidar_extr_yaw_all_50__goal_007__t1_20261129_160151', 'dev'),
    ('lidar_extr_yaw_all_50__goal_007__t4_20261129_213831', 'heldout'),
]


def sim_series(key, wins, onset, t_end, prof=None):
    z = P.load_cache(key)
    goal = key.split('__')[1]
    gt = z['gt'] if prof is None else prof
    t0 = max(gt[0, 0] + 1, onset - 15.0)
    return P.simulate(P._route(goal), P._sdf(), gt, t0, t_end, wins, seed=0)


def cut(t, ys, a, b, step=0.1):
    """Resample onto a 0.1 s grid in [a, b] (relative times), NaN outside the data."""
    g = np.round(np.arange(a, b + 1e-9, step), 2)
    out = {}
    for k, y in ys.items():
        v = np.interp(g, t, y, left=np.nan, right=np.nan)
        out[k] = [None if not np.isfinite(x) else round(float(x), 4) for x in v]
    return g.tolist(), out


def trace(key, split):
    row = E.evaluate(key)
    z = P.load_cache(key)
    goal = key.split('__')[1]
    route = P._route(goal)
    onset = row['onset_t']
    det = onset + row['detect_s']
    t_r = onset + row['decision_s']
    gt = z['gt']
    t_h = min(gt[-1, 0] - 1, det + E.HORIZON_S)
    cons = [E.first_t(row['autoware_horizon']), E.first_t(row['predicted_none'])]
    cons = [c for c in cons if c is not None]
    b = min((max(cons) + 6.0) if cons else 30.0, t_h - onset)
    a = -4.0

    # recorded: truth deviation, belief errors
    tr, psi, lat_err, tlat, _ = P.recorded_series(z, route, P._sdf())
    est = z['est']
    ei = np.searchsorted(est[:, 0], tr).clip(0, len(est) - 1)
    blat = np.zeros(len(tr))
    hint = int(route.s_of_xy(est[ei[0], 1], est[ei[0], 2]) / route.ds)
    for k, i in enumerate(ei):
        hint, _, blat[k], _ = route.nearest(est[i, 1], est[i, 2], hint)
    grid, rec = cut(tr - onset, {'truth_lat': tlat, 'belief_lat': blat,
                                 'belief_psi_deg': np.degrees(psi)}, a, b)

    # residual signals
    s = E.signals(z)
    C0 = float(np.interp(onset - 0.3, s['t'], s['C']))   # before the first faulted sample
    _, res = cut(s['t'] - onset, {'C_deg': s['C'] - C0, 'R1_deg': s['R1'], 'L1_m': s['L1']}, a, b)
    F = E.floors()

    # twin runs
    est_win = None
    kind = row['estimate']['kind']
    if kind == 'ndt_lost':
        est_win = {'kind': 'ndt_lost'}
    else:
        _, est_win, _ = E.decide(s, det)
    pw = E.est_windows(est_win, det - 0.5, t_h + 1)
    if row['family'] == 'imu':
        true_wins = P.windows_from_fault(json.loads(str(z['fault'])), z['fw'])
    else:
        _, _, _, _, tw = E.lidar_truth(E.trial_dir(key), z)
        true_wins = [tw] if tw else []
    runs = {'pred': sim_series(key, pw, onset, t_h),
            'fid': sim_series(key, true_wins, onset, t_h),
            'stop': sim_series(key, true_wins, onset, t_h, prof=E.stop_profile(gt, t_r))}
    if row['choice'] == 'correct':
        runs['correct'] = sim_series(key, E.corrected_windows(true_wins, est_win, t_r), onset, t_h)
    # bird's-eye view: positions on the same 0.1 s grid, shown from 1 s before the decision
    g = np.array(grid)
    t_show = max(row['decision_s'] - 1.0, 0.0)
    xy = {}
    gt_t = gt[:, 0] - onset
    xy['truth'] = [np.interp(g, gt_t, gt[:, i], left=np.nan, right=np.nan) for i in (1, 2)] + \
                  [np.interp(g, gt_t, np.unwrap(gt[:, 3]), left=np.nan, right=np.nan)]
    et = est[:, 0] - onset
    xy['belief'] = [np.interp(g, et, est[:, i], left=np.nan, right=np.nan) for i in (1, 2)] + \
                   [np.interp(g, et, np.unwrap(est[:, 3]), left=np.nan, right=np.nan)]
    resp_name = 'correct' if 'correct' in runs else 'stop'
    for name, key2 in (('pred', 'pred'), ('resp', resp_name)):
        L = runs[key2]
        xy[name] = [np.interp(g, L['t'] - onset, L[c], left=np.nan, right=np.nan) for c in ('x', 'y')] + \
                   [np.interp(g, L['t'] - onset, np.unwrap(L['th']), left=np.nan, right=np.nan)]
    i_d = int(np.argmin(np.abs(g - row['decision_s'])))
    x0, y0 = xy['truth'][0][i_d], xy['truth'][1][i_d]
    _, _, _, yaw0 = route.nearest(x0, y0, int(route.s_of_xy(x0, y0) / route.ds))
    keep = {'truth': g >= t_show - 3, 'belief': g >= t_show - 3, 'pred': g >= t_show, 'resp': g >= t_show}
    mp, box, polys = map_patch({k: (*v, keep[k]) for k, v in xy.items()}, x0, y0, yaw0)

    twin = {}
    for name, L in runs.items():
        _, d = cut(L['t'] - onset, {'lat': L['tlat'], 'psi_deg': np.degrees(L['psi'])}, a, b)
        twin[name] = d

    # tracking error of the framework's predicted true state, decision -> consequence/end
    g = np.array(grid)
    m = (g >= row['decision_s']) & (g <= (min(cons) if cons else b))
    pr = np.array([np.nan if x is None else x for x in twin['pred']['lat']])
    tt = np.array([np.nan if x is None else x for x in rec['truth_lat']])
    ok = m & np.isfinite(pr) & np.isfinite(tt)
    rms = float(np.sqrt(np.mean((pr[ok] - tt[ok]) ** 2))) if ok.any() else None

    return {
        'trial': key, 'split': split, 'family': row['family'], 'truth': row['truth'],
        'estimate': row['estimate'], 'detect_s': row['detect_s'], 'decision_s': row['decision_s'],
        'choice': row['choice'], 'channel': row['channel'],
        'recorded': row['autoware_horizon'], 'predicted': row['predicted_none'],
        'fidelity': row.get('fidelity_true_none'), 'chosen_outcome': row['chosen_outcome'],
        'cf_stop': row.get('cf_stop'), 'cf_correct': row.get('cf_correct'),
        'aw_first_error_s': row['autoware'].get('aw_first_error_s'), 'aw_mrm_s': row['autoware'].get('aw_mrm_s'),
        'floors': {'R1_deg': F['R1_deg'], 'L1_m': F['L1_m']},
        'lane_exit_m': P.LANE_EXIT_M, 'track_rms_m': None if rms is None else round(rms, 3),
        't': grid, 'rec': rec, 'res': res, 'twin': twin,
        'map': {'paths': mp, 'box': box, 'lanelets': polys, 't_show': t_show},
    }


def main():
    out = [trace(k, s) for k, s in SCENARIOS]
    fn = os.path.join(E.OUT, 'scenarios.json')
    json.dump(out, open(fn, 'w'), separators=(',', ':'))
    for r in out:
        print(r['trial'], r['choice'], 'rms', r['track_rms_m'], 'rec', r['recorded']['consequential'],
              'chosen', r['chosen_outcome']['consequential'])
    print('wrote', fn, os.path.getsize(fn) // 1024, 'KB')


if __name__ == '__main__':
    main()
