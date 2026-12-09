#!/usr/bin/env python3
"""Risk loop on recorded drives, offline (2026-12-07).

Replays experiments/lib/risk_loop.py over recorded trials at its cycle rate (default 2 Hz) using
  experiments/analysis/scene_cache/<trial>.npz   ego truth and perceived objects; each object's
                                                 RECORDED future is the scene prediction (ground
                                                 truth oracle; Autoware's predictions are not used)
  experiments/analysis/plan_cache/<trial>.npz    Autoware's planned trajectory (extract_plans.py)
and reports, per configuration of the plausible set:

  - interventions on fault-free driving: episodes per hour, share of time overriding, which
    response, and what triggered "follow is unsafe" (agent hypothesis, gap, time ahead);
  - ego-predictor fidelity: "follow Autoware" predicted position vs where the ego really was
    2 / 4 / 8 s later (along- and cross-track), so a false intervention can be told apart from a
    bad ego prediction.

  python3 experiments/scripts/risk_loop_offline.py --campaign nominal --jobs 6
Output: experiments/analysis/risk_loop/<campaign>_<config>.json and summary.md.
"""
import argparse
import glob
import json
import math
import os
import sys
from collections import Counter, defaultdict
from multiprocessing import Pool

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(REPO, 'experiments', 'lib'))
import risk_loop as RL  # noqa: E402

SCENE = os.path.join(REPO, 'experiments', 'analysis', 'scene_cache')
PLAN = os.path.join(REPO, 'experiments', 'analysis', 'plan_cache')
OUT = os.path.join(REPO, 'experiments', 'analysis', 'risk_loop')

CONFIGS = {
    # scene prediction = ground truth (the recorded track's actual future), never Autoware's own
    'gt_levers':      dict(mode='levers', hypotheses=('gt',)),
    'gt_edits':       dict(mode='edits', hypotheses=('gt',)),
    'gt_cv_edits':    dict(mode='edits', hypotheses=('gt', 'cv')),
    'gt_brake4_edits': dict(mode='edits', hypotheses=('gt', 'brake'), brake_mps2=4.0),
}


def agents_at(obj, t, window=0.15):
    """Latest row per track in (t - window, t]: agents (n, 7) and their track ids."""
    w = (obj[:, 0] <= t + 1e-6) & (obj[:, 0] > t - window)
    latest = {}
    for r in np.where(w)[0]:
        tr = int(obj[r, 1])
        if tr not in latest or obj[r, 0] > obj[latest[tr], 0]:
            latest[tr] = r
    idx = sorted(latest.values())
    if not idx:
        return np.zeros((0, 7)), []
    return obj[idx][:, [2, 3, 4, 5, 6, 7, 8]], [int(obj[r, 1]) for r in idx]


def gt_futures(obj, by_track, tracks, t, T):
    """Each track's recorded future at DT steps from t + DT (interpolated; stops where the track
    ends, risk_loop extrapolates the rest at constant velocity)."""
    tq = t + (np.arange(T) + 1) * RL.DT
    out = []
    for tr in tracks:
        rows = by_track[tr]
        ts = obj[rows, 0]
        k = tq <= ts[-1] + 1e-6
        if not k.any():
            out.append(np.zeros((0, 3)))
            continue
        x = np.interp(tq[k], ts, obj[rows, 2])
        y = np.interp(tq[k], ts, obj[rows, 3])
        yaw = np.interp(tq[k], ts, np.unwrap(obj[rows, 4]))
        out.append(np.stack([x, y, yaw], -1))
    return out


def run_trial(args):
    key, cfg_name, cycle = args[:3]
    extra = args[3] if len(args) > 3 else {}
    import time as _time
    step_ms = []
    sc = np.load(os.path.join(SCENE, key + '.npz'), allow_pickle=True)
    pl = np.load(os.path.join(PLAN, key + '.npz'))
    ego, obj = sc['ego'], sc['obj']
    by_track = {}
    for r in np.argsort(obj[:, 0], kind='stable'):
        by_track.setdefault(int(obj[r, 1]), []).append(r)
    by_track = {k: np.array(v) for k, v in by_track.items()}
    p = RL.Params(**{**CONFIGS[cfg_name], **extra})
    loop = RL.Loop(p)
    T = int(round((p.horizon_s + 12.0) / RL.DT))          # horizon + longest terminal tail
    t0 = max(ego[0, 0], pl['t'][0])
    t1 = min(ego[-1, 0], pl['t'][-1])
    rows, fid = [], []
    t = t0
    while t <= t1:
        k = min(int(np.searchsorted(ego[:, 0], t)), len(ego) - 1)
        e = ego[k]
        j = int(np.searchsorted(pl['t'], t, side='right') - 1)
        if j < 0 or pl['n'][j] < 2 or abs(pl['t'][j] - t) > 1.0:
            t += cycle
            continue
        plan = {'xy': pl['xy'][j], 'yaw': pl['yaw'][j], 'v': pl['v'][j], 'n': pl['n'][j]}
        A, tracks = agents_at(obj, e[0])
        F = gt_futures(obj, by_track, tracks, e[0], T)
        try:
            t_w = _time.perf_counter()
            act, res, ef, af = loop.step((e[1], e[2], e[3], e[4]), plan, A, F)
            step_ms.append(((_time.perf_counter() - t_w) * 1e3, len(A)))
        except ValueError:
            t += cycle
            continue
        f = res['follow']
        rows.append({'t': round(float(e[0]), 2), 'v': round(float(e[4]), 2), 'action': act,
                     'override': loop.overriding, 'actionable': bool(loop.actionable),
                     'follow_gap': round(f['gap'], 2), 'hyp': f['hyp'],
                     'agent_label': int(A[f['agent'], 4]) if f['agent'] is not None else None,
                     'agent_track': tracks[f['agent']] if f['agent'] is not None else None,
                     't_ahead': f['t'], 'n_agents': len(A),
                     'gaps': {a: (round(r['gap'], 2) if np.isfinite(r['gap']) else str(r['gap']))
                              for a, r in res.items() if a in ('follow', 'cap_d2', 'cap_d4', 'stop', 'estop')
                              or a == act}})
        fe = ef['follow']
        for h in (2.0, 4.0, 8.0):
            i = int(round(h / RL.DT)) - 1
            if i >= len(fe):                  # a short horizon (sweep) does not reach this far
                continue
            kk = int(np.searchsorted(ego[:, 0], e[0] + h))
            if kk >= len(ego) or abs(ego[kk, 0] - e[0] - h) > 0.15:
                continue
            dx, dy = ego[kk, 1] - fe[i, 0], ego[kk, 2] - fe[i, 1]
            c, s_ = math.cos(fe[i, 2]), math.sin(fe[i, 2])
            fid.append((h, float(c * dx + s_ * dy), float(-s_ * dx + c * dy), float(e[4])))
        t += cycle
    if len(args) > 3:
        return key, cfg_name, rows, fid, step_ms
    return key, cfg_name, rows, fid


def episodes(rows, cycle):
    eps, cur = [], None
    for r in rows:
        if r['override'] and cur is None:
            cur = {'t0': r['t'], 'actions': Counter(), 'hyps': Counter(), 'min_follow_gap': r['follow_gap'],
                   'labels': Counter(), 'v0': r['v']}
        if cur is not None:
            if r['override']:
                cur['actions'][r['action']] += 1
                cur['hyps'][r['hyp']] += 1
                cur['labels'][r['agent_label']] += 1
                cur['min_follow_gap'] = min(cur['min_follow_gap'], r['follow_gap'])
                cur['t1'] = r['t']
            else:
                eps.append(cur)
                cur = None
    if cur is not None:
        eps.append(cur)
    for e in eps:
        e['dur_s'] = round(e['t1'] - e['t0'] + cycle, 1)
    return eps


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--campaign', default='nominal')
    ap.add_argument('--configs', default=','.join(CONFIGS))
    ap.add_argument('--cycle', type=float, default=0.5)
    ap.add_argument('--jobs', type=int, default=6)
    ap.add_argument('--limit', type=int, default=0)
    ap.add_argument('--build-sdf', action='store_true',
                    help='build experiments/analysis/risk_loop/sdf_full.npz from the lanelet2 map (ROS + venv)')
    a = ap.parse_args()
    if a.build_sdf:
        sys.path.insert(0, HERE)
        import margin as M
        from compute_turn_zones import DEFAULT_MAP_FILE
        da = M.DrivableArea(M.load_map(DEFAULT_MAP_FILE))
        os.makedirs(os.path.dirname(RL.SDF_FILE), exist_ok=True)
        np.savez_compressed(RL.SDF_FILE, sdf=da.sdf.astype(np.float16), x0=da.x0, y0=da.y0, res=da.res)
        print(f'wrote {RL.SDF_FILE} {da.sdf.shape}')
        return
    keys = sorted(os.path.basename(f)[:-4] for f in glob.glob(os.path.join(PLAN, a.campaign + '__*.npz'))
                  if os.path.exists(os.path.join(SCENE, os.path.basename(f))))
    if a.limit:
        keys = keys[:a.limit]
    cfgs = a.configs.split(',')
    jobs = [(k, c, a.cycle) for c in cfgs for k in keys]
    os.makedirs(OUT, exist_ok=True)
    by_cfg = defaultdict(dict)
    with Pool(min(a.jobs, 6)) as pool:
        for key, c, rows, fid in pool.imap_unordered(run_trial, jobs):
            by_cfg[c][key] = {'rows': rows, 'fid': fid}
    lines = [f'# Risk loop on {a.campaign} drives (offline, fault-free)', '',
             f'{len(keys)} trials, cycle {a.cycle} s, horizon {RL.Params().horizon_s} s, gap_min '
             f'{RL.Params().gap_min_m} m, override after {RL.Params().on_cycles} unsafe cycles. '
             'Every override here is a false intervention unless the drive really had a near miss.', '',
             '| config | hours | follow unsafe (cycles) | actionable | override episodes | per hour | time overriding | '
             'responses (cycles) | trigger hypotheses | median episode s |',
             '|---|---|---|---|---|---|---|---|---|---|']
    for c in cfgs:
        tr = by_cfg[c]
        n_cyc = sum(len(v['rows']) for v in tr.values())
        hours = n_cyc * a.cycle / 3600
        unsafe = sum(1 for v in tr.values() for r in v['rows'] if r['follow_gap'] < RL.Params().gap_min_m)
        eps = [e for v in tr.values() for e in episodes(v['rows'], a.cycle)]
        ov = sum(1 for v in tr.values() for r in v['rows'] if r['override'])
        acts = Counter(r['action'] for v in tr.values() for r in v['rows'] if r['override'])
        hyps = Counter(r['hyp'] for v in tr.values() for r in v['rows'] if r['follow_gap'] < RL.Params().gap_min_m)
        med = np.median([e['dur_s'] for e in eps]) if eps else 0
        act_n = sum(1 for v in tr.values() for r in v['rows'] if r.get('actionable'))
        lines.append(f'| {c} | {hours:.2f} | {unsafe} ({100 * unsafe / max(n_cyc, 1):.1f} %) | {act_n} | {len(eps)} | '
                     f'{len(eps) / max(hours, 1e-9):.1f} | {100 * ov / max(n_cyc, 1):.1f} % | {dict(acts.most_common(6))} | '
                     f'{dict(hyps)} | {med} |')
        json.dump({k: {'rows': v['rows'], 'episodes': episodes(v['rows'], a.cycle)} for k, v in tr.items()},
                  open(os.path.join(OUT, f'{a.campaign}_{c}.json'), 'w'), default=str)
    # fidelity (same for every config: the follow future does not depend on hypotheses)
    fid = [f for v in by_cfg[cfgs[0]].values() for f in v['fid']]
    lines += ['', '## "Follow Autoware" ego prediction vs the real ego', '',
              '| ahead | n | along-track error p50 / p90 / max abs (m) | cross-track p50 / p90 / max abs (m) | moving (v > 2) along p90 |',
              '|---|---|---|---|---|']
    for h in (2.0, 4.0, 8.0):
        f = np.array([x for x in fid if x[0] == h])
        if not len(f):
            continue
        al, cr = np.abs(f[:, 1]), np.abs(f[:, 2])
        mv = np.abs(f[f[:, 3] > 2, 1])
        lines.append(f'| {h:.0f} s | {len(f)} | {np.median(al):.2f} / {np.percentile(al, 90):.2f} / {al.max():.1f} | '
                     f'{np.median(cr):.2f} / {np.percentile(cr, 90):.2f} / {cr.max():.1f} | '
                     f'{np.percentile(mv, 90) if len(mv) else float("nan"):.2f} |')
    sm = os.path.join(OUT, f'summary_{a.campaign}.md')
    open(sm, 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))
    print(f'wrote {sm}')


if __name__ == '__main__':
    main()
