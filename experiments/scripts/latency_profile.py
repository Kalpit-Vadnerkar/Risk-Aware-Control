#!/usr/bin/env python3
"""Where does the live supervisor's time go? (2026-12-07, revision notes 12)

Replays fault trials through supervisor_core exactly as live_shadow_replay does, with timers
around every stage of the decision path, on an otherwise idle machine, one trial at a time:

  per 0.1 s step   channels (from the 90 s buffers), detect, fit_all (all models x tau grid),
                   select, effect (settling check)
  per decision     hypotheses (plausible models + futures), live speed profile, rollouts per
                   stage (count, mean time per rollout), early check
  counts           models fitted, tau candidates per fit, steps alarm -> side -> settled,
                   plausible models, futures, rollouts per decision
  budget           Autoware's time from onset to its consequence (road-edge departure or lane
                   exit) on the same trial: how long the response may take

  python3 latency_profile.py [--split dev|heldout|all] [--only SUBSTR] [--limit N]
Writes experiments/analysis/latency_profile/<tag>.json/.md (tag = --tag, default 'baseline').
"""
import argparse
import json
import os
import sys
import time
from collections import defaultdict

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import supervisor_core as SC  # noqa: E402
import live_shadow_replay as LR  # noqa: E402

F, V, E, P, TW, X, XS = SC.F, SC.V, SC.E, SC.P, SC.TW, SC.X, SC.XS
OUT = os.path.join(P.REPO_DIR, 'experiments', 'analysis', 'latency_profile')

T = defaultdict(list)          # stage -> list of wall times (current trial)
COUNT = defaultdict(list)


def timed(mod, name, stage, count=None):
    fn = getattr(mod, name)

    def w(*a, **k):
        t0 = time.perf_counter()
        r = fn(*a, **k)
        T[stage].append(time.perf_counter() - t0)
        if count:
            COUNT[stage].append(count(a, k, r))
        return r
    setattr(mod, name, w)
    return fn


def install():
    timed(XS, 'channels', 'channels')
    timed(XS, 'detect', 'detect')
    timed(X, 'fit_all', 'fit_all', lambda a, k, r: (len(r[0]) - 1) if r[0] else 0)
    timed(X, 'select', 'select')
    timed(X, 'effect', 'effect')
    timed(F, 'hypotheses', 'hypotheses', lambda a, k, r: len(r[0]))
    timed(F, 'live_prof', 'live_prof')
    timed(SC, 'rollout', 'rollout')


def taus_at(ch, det):
    ws = det - V.WIN_PRE_S
    t = ch['t']
    tm = t[(t >= ws) & (t <= det + 5)]
    taus = 0.5 * (tm[1:] + tm[:-1])
    return 1 + int(np.sum(taus <= det + 1e-9))


def profile(key):
    T.clear(); COUNT.clear()
    w0 = time.time()
    res = LR.replay(key)
    wall = time.time() - w0
    ev = {e['event']: e for e in res['events']}
    dec, early, side = ev.get('supervisor_decision'), ev.get('supervisor_early'), ev.get('supervisor_side')
    det = res.get('det')
    out = {'trial': key, 'wall_s': round(wall, 1), 'det': det, 'side': res.get('side'),
           'choice': (res.get('decision') or {}).get('choice'),
           'autoware': res.get('autoware'), 'detect_s': res.get('detect_s'),
           'stages': {k: {'n': len(v), 'mean_ms': 1e3 * float(np.mean(v)), 'max_ms': 1e3 * float(np.max(v)),
                          'total_s': float(np.sum(v))} for k, v in T.items() if v},
           'models_fitted': int(np.median(COUNT['fit_all'])) if COUNT['fit_all'] else None,
           'hyps': COUNT['hypotheses'][-1] if COUNT['hypotheses'] else None}
    if det is not None:
        z = P.load_cache(key)
        out['taus'] = taus_at(XS.channels(z), det)
    if side and det is not None:
        out['side_after_alarm_s'] = round(side['side_t'] - det, 2)
    if dec:
        out['settle_after_alarm_s'] = round(dec['te'] - det, 2) if dec.get('te') else None
        out['decision_stages'] = dec.get('stages')
        out['decision_hyps'] = (res.get('decision') or {}).get('hyps')
    if early:
        out['early_stages'] = early.get('stages')
    aw = res.get('autoware') or {}
    ts = [x for x in (aw.get('departure_s'), aw.get('lane_exit_s')) if x is not None]
    out['budget_s'] = min(ts) if ts else None          # onset -> Autoware's consequence
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--split', default='dev')
    ap.add_argument('--only', default=None)
    ap.add_argument('--limit', type=int, default=None)
    ap.add_argument('--every', type=int, default=1, help='every n-th trial (a spread subset)')
    ap.add_argument('--tag', default='baseline')
    ap.add_argument('--loop-fit', action='store_true', help='the original per-tau fit loop (before 2026-12-07)')
    ap.add_argument('--staged', action='store_true',
                    help='latency as before 2026-12-07: monitor stage, then correct stage, whole rounds')
    ap.add_argument('--hold-correct', action='store_true')
    a = ap.parse_args()
    X.FAST_FIT = not a.loop_fit
    F.HOLD_NDT = 'correct' if a.hold_correct else 'drop'
    if a.staged:
        import math
        LR.latency = lambda st, pool: sum(math.ceil(s_['n'] / pool) * (s_['wall_s'] / max(s_['n'], 1)) for s_ in st)
    TW.use_plant(LR.PLANT)
    SC.init_worker(LR.PLANT)
    TW.set_fast(True)
    install()
    keys = [k for k in E.keys_for(['imu', 'lidar'], a.split)[0] if not a.only or a.only in k]
    E.floors(); P._sdf(); XS.sig(); X.floor_k()
    keys = keys[::a.every]
    keys = keys[:a.limit] if a.limit else keys
    rows = []
    for k in keys:
        r = profile(k)
        rows.append(r)
        print(k, r.get('detect_s'), r.get('side'), r.get('choice'), r.get('budget_s'),
              {s: round(v['total_s'], 2) for s, v in r['stages'].items()}, flush=True)
    os.makedirs(OUT, exist_ok=True)
    json.dump(rows, open(os.path.join(OUT, f'{a.tag}.json'), 'w'), indent=1, default=P._json)
    open(os.path.join(OUT, f'{a.tag}.md'), 'w').write(report(rows, a))
    print(report(rows, a))


def report(rows, a):
    dec = [r for r in rows if r.get('decision_stages')]
    agg = defaultdict(list)
    for r in rows:
        for s, v in r['stages'].items():
            agg[s].append(v)
    L = [f'# Supervisor latency profile ({a.tag}, split {a.split}, {len(rows)} trials, 1 process; '
         f'fit {"loop" if a.loop_fit else "batched"}, rollouts {"staged" if a.staged else "concurrent, early exit"}, '
         f'NDT hold {F.HOLD_NDT})', '',
         '## Per call', '', '| stage | calls / trial (median) | mean (ms) | max (ms) |', '|---|---|---|---|']
    for s, vs in sorted(agg.items()):
        L.append(f"| {s} | {np.median([v['n'] for v in vs]):.0f} | {np.mean([v['mean_ms'] for v in vs]):.1f} | "
                 f"{max(v['max_ms'] for v in vs):.0f} |")
    q = lambda xs: f"{np.median(xs):.2f} / {np.max(xs):.2f}" if xs else '-'
    nroll = [sum(s['n'] for s in r['decision_stages']) for r in dec]
    serial = [sum(s['wall_s'] for s in r['decision_stages']) for r in dec]
    pool6 = [LR.latency(r['decision_stages'], 6) for r in dec]
    L += ['', '## Counts and times (median / max over trials with a decision)', '',
          f"- models fitted per step: {q([r['models_fitted'] for r in rows if r.get('models_fitted')])}",
          f"- tau candidates per model: {q([r['taus'] for r in rows if r.get('taus')])}",
          f"- alarm -> side decided (s of data): {q([r['side_after_alarm_s'] for r in rows if r.get('side_after_alarm_s') is not None])}",
          f"- alarm -> settled (s of data): {q([r['settle_after_alarm_s'] for r in dec if r.get('settle_after_alarm_s') is not None])}",
          f"- hypotheses per decision: {q([len(r['decision_hyps'] or []) for r in dec])}",
          f"- rollouts per decision: {q(nroll)}",
          f"- rollout wall per decision, serial: {q(serial)} s; with 6 workers: {q(pool6)} s",
          f"- per rollout: {q([s['wall_s'] / s['n'] for r in dec for s in r['decision_stages'] if s['n']])} s",
          f"- fit_all per 0.1 s step: {q([r['stages']['fit_all']['mean_ms'] / 1e3 for r in rows if 'fit_all' in r['stages']])} s (mean per trial)",
          f"- channels per 0.1 s step: {q([r['stages']['channels']['mean_ms'] / 1e3 for r in rows if 'channels' in r['stages']])} s",
          '', '## Budget: Autoware onset -> consequence on the same trial (s)', '',
          '| trial | budget | alarm | side | settled | decision (6 workers) | response at (onset +) |', '|---|---|---|---|---|---|---|']
    for r in sorted(dec, key=lambda r: (r['budget_s'] is None, r['budget_s'] or 0)):
        if r['budget_s'] is None:
            continue
        lat = LR.latency(r['decision_stages'], 6)
        at = (r['detect_s'] or 0) + (r.get('settle_after_alarm_s') or 0) + lat + F.ACT_S
        L.append(f"| {r['trial'][:48]} | {r['budget_s']:.1f} | {r['detect_s']} | {r.get('side_after_alarm_s')} | "
                 f"{r.get('settle_after_alarm_s')} | {lat:.1f} | {at:.1f}{' LATE' if at > r['budget_s'] else ''} |")
    return '\n'.join(L) + '\n'


if __name__ == '__main__':
    main()
