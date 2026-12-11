#!/usr/bin/env python3
"""Check the v3.1 conformal thresholds (conformal_floors.py) against v3's 1.2 x max rule, offline.

  detect   every fault trial in the dev and held-out splits and every live trial: detection delay
           and pre-onset false alarm under both rules (cheap, detect only)
  replay   the live trials through framework_eval_v3.evaluate (identified twin, live information,
           the live_eval settings) under the conformal rule; compared with live_eval's offline_v3
           (v3 rule) and with what the live supervisor did

  python3 conformal_replay_check.py detect|replay [--jobs 5]
Writes experiments/analysis/conformal_floors/{detect,replay}.json and report.md lines on stdout.
"""
import argparse
import json
import os
import sys
from multiprocessing import Pool

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
REPO = os.path.dirname(os.path.dirname(HERE))
OUT = os.path.join(REPO, 'experiments', 'analysis', 'conformal_floors')
FE = os.path.join(REPO, 'experiments', 'analysis', 'framework_eval')
LIVE = os.path.join(REPO, 'experiments', 'analysis', 'live_eval', 'rows.json')


def _detect(args):
    key, onset, off, rule = args
    import framework_eval_v3 as F
    import conformal_floors as CF
    CF.apply() if rule == 'conformal' else CF.restore()
    ch = F.XS.channels(F.P.load_cache(key))
    det, chan, pre = F.XS.detect(ch, onset, off)
    return key, rule, None if det is None else round(det - onset, 2), chan, bool(pre)


def detect(jobs):
    rows = []
    for f in ('v3_eval_idp_live_hc_gr8.json', 'v3_eval_heldout_idp_live_hc_gr8.json'):
        for r in json.load(open(os.path.join(FE, f)))['rows']:
            if r.get('onset_t'):
                rows.append((r['trial'], r['onset_t'], r['onset_t'] + r.get('window_s', 60)))
    for r in json.load(open(LIVE)):
        if r.get('onset_t'):
            rows.append((r['trial'], r['onset_t'], r['onset_t'] + 60))
    res = []
    for rule in ('v3', 'conformal'):              # one pool per rule: apply() patches module state
        with Pool(jobs) as p:
            res += p.map(_detect, [(k, on, off, rule) for k, on, off in rows], chunksize=4)
    out = {}
    for k, rule, d, c, pre in res:
        out.setdefault(k, {})[rule] = {'detect_s': d, 'channel': c, 'pre_fa': pre}
    return out


def _replay(key):
    import framework_eval_v3 as F
    import conformal_floors as CF
    F.LIVE_INFO = True
    F.HOLD_NDT, F.GUARD_RELEASE_M = 'correct', 0.08
    F.TW.use_plant('identified_planned')
    CF.apply()
    try:
        r = F.evaluate(key)
        return key, {k: r.get(k) for k in ('detect_s', 'channel', 'side', 'choice', 'decision_s')}
    except Exception as e:
        return key, {'error': repr(e)}


def replay(jobs):
    live = [r for r in json.load(open(LIVE)) if r.get('onset_t')]
    with Pool(jobs, maxtasksperchild=4) as p:
        res = dict(p.map(_replay, [r['trial'] for r in live], chunksize=1))
    out = {}
    for r in live:
        out[r['trial']] = {'conformal': res[r['trial']], 'v3_offline': r.get('offline_v3'),
                           'live': {k: r['supervisor'].get(k) for k in ('detect_s', 'channel', 'side', 'choice')}}
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', choices=('detect', 'replay'))
    ap.add_argument('--jobs', type=int, default=5)
    a = ap.parse_args()
    os.makedirs(OUT, exist_ok=True)
    out = detect(a.jobs) if a.cmd == 'detect' else replay(a.jobs)
    json.dump(out, open(os.path.join(OUT, a.cmd + '.json'), 'w'), indent=1)
    if a.cmd == 'detect':
        camp = {}
        for k, v in out.items():
            c = k.split('__')[0]
            camp.setdefault(c, []).append(v)
        print('| campaign | n | detected v3 / conf | median delay v3 / conf (s) | pre-onset FA v3 / conf |')
        for c, vs in sorted(camp.items()):
            d = {r: [x[r]['detect_s'] for x in vs if x[r]['detect_s'] is not None] for r in ('v3', 'conformal')}
            med = lambda a: round(float(np.median(a)), 2) if a else None
            print(f"| {c} | {len(vs)} | {len(d['v3'])} / {len(d['conformal'])} | {med(d['v3'])} / {med(d['conformal'])} | "
                  f"{sum(x['v3']['pre_fa'] for x in vs)} / {sum(x['conformal']['pre_fa'] for x in vs)} |")
    else:
        for k, v in out.items():
            print(k[:50], 'conf', v['conformal'].get('detect_s'), v['conformal'].get('choice'),
                  '| v3', (v['v3_offline'] or {}).get('detect_s'), (v['v3_offline'] or {}).get('choice'),
                  '| live', v['live'].get('detect_s'), v['live'].get('choice'))


if __name__ == '__main__':
    main()
