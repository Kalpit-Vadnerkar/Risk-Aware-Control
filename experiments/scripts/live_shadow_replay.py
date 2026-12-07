#!/usr/bin/env python3
"""Shadow replay of the live supervisor on recorded trials (2026-12-05). No ROS.

Each cached trial's streams (EKF estimate, NDT pose, steering report, the gyro Autoware saw) are fed
to supervisor_core.SupervisorCore message by message in stamp order, with core.step() every 0.1 s of
data time, exactly as the live node does. The core never sees the fault truth. Its commands are then
scored in the twin against the TRUE fault, twice:
  offline timing   the response acts at decision + ACT_S, as framework_eval_v3 assumes
  live timing      the response acts at decision + compute time (rollouts with --pool workers,
                   estimated from the measured per-stage wall time) + ACT_S
Fault-free drives (nominal, relay-nominal) are replayed whole: any alarm there is a false alarm,
over the entire drive (the offline evaluator only checked 60 s before each onset).

  python3 live_shadow_replay.py [--split dev|heldout|all] [--plant identified_planned] [--jobs 6]
                                [--pool 4] [--only SUBSTR] [--no-nominal]
Writes experiments/analysis/live_shadow/<plant>_<split>.json/.md
"""
import argparse
import json
import math
import os
import sys
import time
from multiprocessing import Pool

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import supervisor_core as SC  # noqa: E402

F, V, E, P, TW = SC.F, SC.V, SC.E, SC.P, SC.TW
OUT = os.path.join(P.REPO_DIR, 'experiments', 'analysis', 'live_shadow')
PLANT = 'identified_planned'
POOL = 4


def streams(z):
    g = E.gyro_of(z)
    rows = [(r[0], 'est', tuple(r)) for r in z['est']] + [(r[0], 'ndt', tuple(r)) for r in z['ndt']] + \
           [(r[0], 'steer', tuple(r)) for r in z['steer']] + [(r[0], 'imu_f', tuple(r)) for r in g]
    rows.sort(key=lambda x: x[0])
    return rows


def latency(stages, pool):
    """Wall time of a decision's rollouts with `pool` workers (supervisor_core.schedule_latency:
    all rollouts queued at once, decision at the first result that settles it)."""
    return SC.schedule_latency(stages, pool)


def replay(key):
    TW.use_plant(PLANT)
    z = P.load_cache(key)
    goal = key.split('__')[1]
    events = []
    core = SC.SupervisorCore(goal, plant=PLANT, futures=True,
                             log=lambda ev, d: events.append({'event': ev, **{k: v for k, v in d.items() if k != 'preds'}}))
    cmds = []
    next_step = None
    w0 = time.time()
    for t, k, r in streams(z):
        core.add(k, r)
        if next_step is None:
            next_step = t + SC.STEP_S
        if t >= next_step:
            next_step = t + SC.STEP_S
            n_before = len(core.stages)
            for c in core.step():
                c['latency_s'] = round(latency(core.stages, POOL), 2) if c['kind'] in ('correct', 'stop', 'release') \
                    and core.decision else 0.0
                cmds.append(c)
            if core.state in ('done', 'stopped', 'monitoring_steer') and core.det is not None:
                break
    res = {'trial': key, 'replay_wall_s': round(time.time() - w0, 1), 'state': core.state,
           'det': core.det, 'channel': core.chan,
           'side': core.xs.side if core.xs else ('ndt' if core.chan == 'lost' else None),
           'side_t': core.xs.side_t if core.xs else None, 'decision': core.decision,
           'commands': [{k: v for k, v in c.items() if k != 'table'} for c in cmds], 'events': events}
    if not key.split('__')[0].endswith('nominal'):
        res.update(score(key, z, core, cmds))
    return res


def true_windows(key, z, det):
    if key.startswith('lidar_'):
        lf, lp, onset, off, tw = E.lidar_truth(E.trial_dir(key), z)
        if tw is None and det is not None:
            gaps = E.lost_alarms(E.signals(z))
            g = min(gaps, key=lambda q: abs(q[0] - det)) if gaps else None
            return ([{'on': g[1], 'off': g[2], 'kind': 'ndt_lost'}] if g else None), onset
        return ([tw] if tw else None), onset
    w = P.windows_from_fault(json.loads(str(z['fault'])), z['fw'])
    return w, w[0]['on']


def score(key, z, core, cmds):
    gt = z['gt']
    wins, onset = true_windows(key, z, core.det)
    out = {'onset_t': onset}
    if onset is None:
        return out
    out['detect_s'] = None if core.det is None else round(core.det - onset, 2)
    out['false_alarm_before_onset'] = core.det is not None and core.det < onset - 0.2
    t_h = min(gt[-1, 0] - 1, (core.det if core.det is not None else onset) + E.HORIZON_S)
    rec = E.recorded_outcome(key, onset, t_h)
    out['autoware'] = {k: rec[k] for k in ('consequential', 'departure_s', 'lane_exit_s', 'peak_dev_m')}
    if wins is None:
        return out
    out['twin_true_none'] = E.sim_outcome(key, wins, onset, t_h)
    d = core.decision
    if core.det is None or d is None:
        out['choice'] = 'none'
        out['outcome'] = {'offline_timing': out['autoware'], 'live_timing': out['autoware']}
        return out
    choice = d['choice']
    out['choice'] = choice
    hs, th = core.hold_side, core.t_hold
    lat = latency(core.stages, POOL)
    out['latency_s'] = round(lat, 2)
    te = d.get('te', d['t'])
    res = {}
    for name, t_r in (('offline_timing', te + F.ACT_S), ('live_timing', te + lat + F.ACT_S)):
        if d.get('early'):
            t_r = th + (lat if name == 'live_timing' else 0.0)
        if choice == 'monitor':
            res[name] = F.run(key, F.plan_windows(wins, hs, th, 'monitor', t_r, hold_corr=core.hold_corr), onset, t_h) \
                if hs else out['autoware']
        elif choice == 'correct':
            corr = None
            if hs == 'ndt':
                c = next((c for c in cmds if c['kind'] == 'correct'), None)
                corr = core_corr_window(core) if c else None
            res[name] = F.run(key, F.plan_windows(wins, hs, th, 'correct', t_r, corr, hold_corr=core.hold_corr), onset, t_h)
        else:
            res[name] = F.run(key, F.plan_windows(wins, hs, th, 'stop', t_r, hold_corr=core.hold_corr), onset, t_h,
                              prof=V.stop_profile(gt, t_r, 'gate'))
    out['outcome'] = res
    return out


def core_corr_window(core):
    """The correction the core issued, as a twin window (best model at the decision, untracked:
    the same conservative counterfactual as framework_eval_v3)."""
    te, sel, fits = core.xs.last
    ws = core.det - V.WIN_PRE_S
    w = F.model_window(F.XS.channels(core.z(keep_s=90.0)), fits[sel['best']], ws, te, core.t_h + 1)
    return [w] if w else None


def report(rows, offline):
    off = {r['trial']: r for r in offline}
    F_ = [r for r in rows if not r['trial'].split('__')[0].endswith('nominal')]
    N_ = [r for r in rows if r['trial'].split('__')[0].endswith('nominal')]
    L = [f'# Live supervisor, shadow replay ({PLANT}, rollout pool {POOL})', '',
         'Recorded trials streamed through `supervisor_core.py` (the code the live node runs), scored in the twin '
         'against the true fault. "offline v3" is framework_eval_v3 with the same plant and --live-info.', '',
         '| trial | Autoware | detect (s) | side | choice | latency (s) | outcome: offline timing / live timing | offline v3 choice -> outcome |',
         '|---|---|---|---|---|---|---|---|']
    tg = V.tag
    for r in F_:
        o = off.get(r['trial'], {})
        oc = r.get('outcome') or {}
        L.append(f"| {r['trial'].replace('__', ' ')[:48]} | {tg(r.get('autoware'))} | {V.f(r.get('detect_s'), 2)} | "
                 f"{r.get('side') or '-'} | {r.get('choice', '-')} | {V.f(r.get('latency_s'), 1)} | "
                 f"{tg(oc.get('offline_timing'))} / {tg(oc.get('live_timing'))} | {o.get('choice', '-')} -> {tg(o.get('chosen_outcome'))} |")
    fid = [r for r in F_ if r.get('twin_true_none') and r.get('autoware') and
           r['twin_true_none']['consequential'] == r['autoware']['consequential']]
    L += ['', '## Summary', '']
    for tm in ('offline_timing', 'live_timing'):
        cons = [r for r in fid if r['autoware']['consequential']]
        prev = [r for r in cons if r.get('outcome') and not r['outcome'][tm]['consequential']]
        harm = [r for r in fid if not r['autoware']['consequential']]
        caused = [r for r in harm if r.get('outcome') and r['outcome'][tm]['consequential']]
        L.append(f"- {tm.replace('_', ' ')}: prevented {len(prev)}/{len(cons)}, caused {len(caused)} "
                 f"(of {len(harm)} harmless), on the {len(fid)} trials where the twin reproduces Autoware")
    ch = {}
    for r in F_:
        ch[r.get('choice', 'none')] = ch.get(r.get('choice', 'none'), 0) + 1
    lat = [r['latency_s'] for r in F_ if r.get('latency_s')]
    agree = [r for r in F_ if r['trial'] in off and off[r['trial']].get('choice', 'monitor') == r.get('choice', 'none')]
    L += [f"- choices: {ch}",
          f"- decision compute latency with {POOL} workers: median {np.median(lat):.1f} s, max {max(lat):.1f} s" if lat else '- no decisions',
          f"- same choice as offline v3: {len(agree)}/{sum(1 for r in F_ if r['trial'] in off)}",
          f"- false alarms before onset (whole trial, armed after {SC.ARM_S:.0f} s of driving): "
          f"{sum(1 for r in F_ if r.get('false_alarm_before_onset'))}/{len(F_)}",
          f"- fault-free drives with any alarm: {sum(1 for r in N_ if r['det'] is not None)}/{len(N_)} "
          f"({', '.join(r['trial'] for r in N_ if r['det'] is not None) or 'none'})",
          f"- replay wall time per trial: median {np.median([r['replay_wall_s'] for r in rows]):.0f} s"]
    return '\n'.join(L) + '\n'


def main():
    global PLANT, POOL
    ap = argparse.ArgumentParser()
    ap.add_argument('--split', default='all', choices=('dev', 'heldout', 'all'))
    ap.add_argument('--plant', default=PLANT)
    ap.add_argument('--jobs', type=int, default=6)
    ap.add_argument('--pool', type=int, default=4)
    ap.add_argument('--only', default=None)
    ap.add_argument('--no-nominal', action='store_true')
    ap.add_argument('--offline', default=None, help='framework_eval_v3 json to compare with')
    ap.add_argument('--hold-correct', action='store_true', help='NDT hold-out = correct with the current estimate')
    ap.add_argument('--guard-release', type=float, default=0.0)
    ap.add_argument('--tag', default='')
    a = ap.parse_args()
    PLANT, POOL = a.plant, a.pool
    F.HOLD_NDT = 'correct' if a.hold_correct else 'drop'
    F.GUARD_RELEASE_M = a.guard_release
    TW.use_plant(PLANT)
    ks, ctrl = E.keys_for(['imu', 'lidar'], a.split)
    if not a.no_nominal:
        import glob
        ks += sorted(os.path.basename(q)[:-4] for pre in ('nominal', 'lidar_relay_nominal')
                     for q in glob.glob(os.path.join(P.CACHE_DIR, f'{pre}__goal_*.npz')))
    if a.only:
        ks = [k for k in ks if a.only in k]
    E.floors(); P._sdf(); F.XS.sig(); F.X.floor_k()
    rows = []
    with Pool(min(a.jobs, 6)) as pool:
        for r in pool.imap_unordered(replay, ks):
            rows.append(r)
            print(r['trial'], r.get('detect_s'), r.get('side'), r.get('choice'), r.get('latency_s'),
                  V.tag((r.get('outcome') or {}).get('live_timing')), r['replay_wall_s'], flush=True)
    rows.sort(key=lambda r: r['trial'])
    os.makedirs(OUT, exist_ok=True)
    tag = f"{PLANT}_{a.split}" + ('_hc' if a.hold_correct else '') + \
        (f'_gr{int(round(a.guard_release * 100))}' if a.guard_release > 0 else '') + (f"_{a.only}" if a.only else '') + a.tag
    json.dump({'plant': PLANT, 'pool': POOL, 'rows': rows}, open(os.path.join(OUT, tag + '.json'), 'w'),
              indent=1, default=P._json)
    offline = json.load(open(a.offline))['rows'] if a.offline and os.path.exists(a.offline) else []
    md = report(rows, offline)
    open(os.path.join(OUT, tag + '.md'), 'w').write(md)
    print(md[md.index('## Summary'):])


if __name__ == '__main__':
    main()
