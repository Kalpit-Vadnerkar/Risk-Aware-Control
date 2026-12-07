#!/usr/bin/env python3
"""Score the live-supervisor campaigns (2026-12-05). Run after a session; needs ROS sourced only to
extract caches of new trials (topic-filtered bag reads, never during a live sim).

Per live trial (experiments/data/live_*/goal_*/t*/):
  outcome     road-edge departure / lane exit from the recording (same definitions as offline),
              onset to onset + 60 s for fault trials and their control arm, the whole drive for
              fault-free trials
  supervisor  alarm, side, early check, decision, commands with the data time they used and the sim
              time they were issued (the real decision latency), errors, relay wiring checks
  offline     framework_eval_v3 (identified twin, live information) on the SAME recording: what the
              offline pipeline would have decided, to check that live and offline agree
Per campaign: against its control arm (the campaign of the same name without live_, stock
Autoware): consequential trials / all.

  python3 live_eval.py [--campaigns live_imu_bias_008,...] [--no-extract] [--no-offline]
Writes experiments/analysis/live_eval/report.md and rows.json
"""
import argparse
import glob
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import framework_eval_v3 as F  # noqa: E402

V, E, P, TW = F.V, F.E, F.P, F.TW
REPO = P.REPO_DIR
DATA = os.path.join(REPO, 'experiments', 'data')
OUT = os.path.join(REPO, 'experiments', 'analysis', 'live_eval')


def trials(campaigns):
    out = []
    for c in campaigns:
        for d in sorted(glob.glob(os.path.join(DATA, c, 'goal_*', 't*'))):
            if os.path.exists(os.path.join(d, 'result.json')) and os.path.isdir(os.path.join(d, 'rosbag')):
                out.append(d)
    return out


def key_of(d):
    return '__'.join(d.split(os.sep)[-3:])


def events(d):
    ev = []
    f = os.path.join(d, 'fault_log.jsonl')
    if os.path.exists(f):
        for line in open(f):
            try:
                ev.append(json.loads(line))
            except json.JSONDecodeError:
                pass
    return ev


def onset_of(key, z, d):
    c = key.split('__')[0]
    if c.startswith('live_lidar_'):
        lf, lp, on, off, tw = E.lidar_truth(d, z)
        return on, off
    fault = json.loads(str(z['fault']))
    if not fault.get('imu_fault'):
        return None, None
    w = P.windows_from_fault(fault, z['fw'])
    offs = [x['off'] for x in w if x['off'] < 1e11]
    return w[0]['on'], (max(offs) if offs else z['gt'][-1, 0])


def supervisor_summary(ev):
    sv = [e for e in ev if e.get('event', '').startswith('supervisor_')]
    first = lambda name: next((e for e in sv if e['event'] == name), None)
    alarm, side, dec, early = first('supervisor_alarm'), first('supervisor_side'), first('supervisor_decision'), \
        first('supervisor_early')
    cmds = [e for e in sv if e['event'] == 'supervisor_command']
    lat = [round(e['sim_time_sec'] - e['t'], 2) for e in cmds if e.get('kind') in ('correct', 'stop', 'release', 'hold')
           and isinstance(e.get('t'), (int, float))]
    return {'armed': first('supervisor_armed') is not None, 'alarm_t': alarm and alarm.get('det'),
            'channel': alarm and alarm.get('channel'), 'side': side and side.get('side'),
            'early': early and early.get('choice'), 'choice': dec and dec.get('choice'), 'best': dec and dec.get('best'),
            'decide_wall_s': dec and dec.get('wall_s'),
            'commands': [{k: e.get(k) for k in ('kind', 't', 'gyro', 'ndt', 'stop')} for e in cmds],
            'latency_s': lat, 'errors': [e.get('error') for e in sv if e['event'] == 'supervisor_error'],
            'wiring_errors': sum(1 for e in ev if e.get('event') == 'relay_wiring_error'),
            'rearms': sum(1 for e in sv if e['event'] == 'supervisor_rearm')}


def score(d, offline=True):
    key = key_of(d)
    z = P.load_cache(key)
    ev = events(d)
    res = {'trial': key, 'status': json.load(open(os.path.join(d, 'result.json'))).get('status')}
    on, off = onset_of(key, z, d)
    gt = z['gt']
    t0 = on if on is not None else gt[0, 0] + 5
    # same window for live and control trials: onset + HORIZON_S (60 s), the offline horizon
    t_end = min(gt[-1, 0] - 1, t0 + E.HORIZON_S) if on is not None else gt[-1, 0] - 1
    rec = E.recorded_outcome(key, t0, t_end)
    res['onset_t'] = on
    res['outcome'] = {k: rec[k] for k in ('consequential', 'departure_s', 'lane_exit_s', 'peak_dev_m')}
    res['stopped'] = bool(len(P.recorded_stops(gt, key.split('__')[1], t0, t_end)))
    res['supervisor'] = supervisor_summary(ev)
    if res['supervisor']['alarm_t'] is not None and on is not None:
        res['supervisor']['detect_s'] = round(res['supervisor']['alarm_t'] - on, 2)
    if offline and on is not None:
        try:
            r = F.evaluate(key)
            res['offline_v3'] = {k: r.get(k) for k in ('detect_s', 'side', 'choice', 'decision_s')}
        except Exception as e:                       # report, never hide
            res['offline_v3'] = {'error': repr(e)}
    return res


def control_arm(c):
    ctrl = c[len('live_'):]
    ks = sorted(os.path.basename(p)[:-4] for p in glob.glob(os.path.join(P.CACHE_DIR, f'{ctrl}__goal_*.npz')))
    out = []
    for k in ks:
        z = P.load_cache(k)
        d = E.trial_dir(k)
        if d is None:
            continue
        try:
            on, off = onset_of('live_' + k, z, d) if not k.startswith('lidar_') else E.lidar_truth(d, z)[2:4]
        except Exception:
            continue
        if on is None:
            continue
        gt = z['gt']
        rec = E.recorded_outcome(k, on, min(gt[-1, 0] - 1, on + E.HORIZON_S))
        out.append(bool(rec['consequential']))
    return ctrl, out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--campaigns', default=None)
    ap.add_argument('--no-extract', action='store_true')
    ap.add_argument('--no-offline', action='store_true')
    a = ap.parse_args()
    F.LIVE_INFO = True
    F.HOLD_NDT, F.GUARD_RELEASE_M = 'correct', 0.08      # the method's defaults since 2026-12-07
    TW.use_plant('identified_planned')
    camps = a.campaigns.split(',') if a.campaigns else sorted(
        os.path.basename(p) for p in glob.glob(os.path.join(DATA, 'live_*')))
    ds = trials(camps)
    if not a.no_extract:
        for d in ds:
            P.extract_one(d)
    rows = [score(d, not a.no_offline) for d in ds]
    os.makedirs(OUT, exist_ok=True)
    json.dump(rows, open(os.path.join(OUT, 'rows.json'), 'w'), indent=1, default=P._json)
    tg = V.tag
    L = ['# Live supervisor campaigns', '',
         '| trial | status | outcome | stopped | alarm (s after onset) | side | early | choice | latency (s) | offline v3 | errors |',
         '|---|---|---|---|---|---|---|---|---|---|---|']
    for r in rows:
        s, o = r['supervisor'], r.get('offline_v3') or {}
        L.append(f"| {r['trial'].replace('__', ' ')} | {r['status']} | {tg(r['outcome'])} | {r['stopped']} | "
                 f"{V.f(s.get('detect_s'), 2)} {s.get('channel') or ''} | {s.get('side') or '-'} | {s.get('early') or '-'} | "
                 f"{s.get('choice') or '-'} | {max(s['latency_s']) if s['latency_s'] else '-'} | "
                 f"{o.get('side', '-')} / {o.get('choice', '-')} | {len(s['errors']) + s['wiring_errors']} |")
    L += ['', '## Against the control arm (stock Autoware, same fault)', '',
          '| campaign | live: consequential / trials | control: consequential / trials | live stops | live choices |',
          '|---|---|---|---|---|']
    for c in camps:
        rs = [r for r in rows if r['trial'].startswith(c + '__')]
        if not rs:
            continue
        ctrl, cs = control_arm(c)
        ch = {}
        for r in rs:
            k = r['supervisor'].get('choice') or 'none'
            ch[k] = ch.get(k, 0) + 1
        L.append(f"| {c} | {sum(r['outcome']['consequential'] for r in rs)}/{len(rs)} | "
                 f"{sum(cs)}/{len(cs)} ({ctrl}) | {sum(r['stopped'] for r in rs)} | {ch} |")
    md = '\n'.join(L) + '\n'
    open(os.path.join(OUT, 'report.md'), 'w').write(md)
    print(md)


if __name__ == '__main__':
    main()
