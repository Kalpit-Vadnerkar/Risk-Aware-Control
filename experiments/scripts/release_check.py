#!/usr/bin/env python3
"""Release check (2026-12-09): replay every cached IMU / LiDAR fault trial and fault-free drive
through supervisor_core with the live settings (NDT hold = correct, guard_release 0.08 m) and
compare each release with the TRUE fault window:

  premature   released while the true fault was still on (the correction dropped too early)
  delay       release - true fault end, for releases after the fault ended
  held        never released, though the fault ended before the trial did
  ndt / gyro  per side

The core never sees the fault truth. The same streams as live_shadow_replay.py (no ROS).
  python3 experiments/scripts/release_check.py [--split all] [--jobs 6] [--only SUBSTR]
Writes experiments/analysis/live_shadow/release_check_<split>.json / .md
"""
import argparse
import json
import os
import sys
from multiprocessing import Pool

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import live_shadow_replay as LR  # noqa: E402

SC, F, V, E, P, TW = LR.SC, LR.F, LR.V, LR.E, LR.P, LR.TW


def run(key):
    try:
        return _run(key)
    except Exception as exc:                     # noqa: BLE001  one trial's crash is a finding, not the end
        import traceback
        return {'trial': key, 'error': repr(exc), 'tb': traceback.format_exc()[-1500:], 'releases': []}


def _run(key):
    F.HOLD_NDT, F.GUARD_RELEASE_M = 'correct', 0.08
    TW.use_plant(LR.PLANT)
    z = P.load_cache(key)
    goal = key.split('__')[1]
    ev = []
    core = SC.SupervisorCore(goal, plant=LR.PLANT, futures=True,
                             log=lambda e, d: ev.append({'event': e, **{k: v for k, v in d.items()
                                                                       if k not in ('preds', 'stages', 'table')}}))
    nxt = None
    for t, k, r in LR.streams(z):
        core.add(k, r)
        if nxt is None:
            nxt = t + SC.STEP_S
        if t >= nxt:
            nxt = t + SC.STEP_S
            core.step()
    t_end = float(z['gt'][-1, 0])
    out = {'trial': key, 'events': [e for e in ev if e['event'] in (
        'supervisor_alarm', 'supervisor_side', 'supervisor_decision', 'supervisor_release', 'supervisor_change',
        'supervisor_change_ignored', 'supervisor_rearm', 'supervisor_monitor_hold')], 't_end': t_end}
    if key.split('__')[0].endswith('nominal'):
        out['alarms'] = sum(e['event'] == 'supervisor_alarm' for e in ev)
        return out
    try:
        wins, onset = LR.true_windows(key, z, core.det)
    except Exception as exc:                     # noqa: BLE001
        out['error'] = repr(exc)
        return out
    out['windows'] = [(float(w['on']), float(w['off'])) for w in (wins or [])]
    rows = []
    det = None
    for e in ev:
        if e['event'] == 'supervisor_alarm':
            det = e['det']
        if e['event'] == 'supervisor_release':
            on_now = [w for w in out['windows'] if w[0] <= e['t'] < w[1]]
            ended = [w for w in out['windows'] if w[1] <= e['t']]
            rows.append({'t': e['t'], 'side': e['side'], 'det': det, 'reason': e['reason'],
                         'premature': bool(on_now),
                         'delay_s': round(e['t'] - max(w[1] for w in ended), 2) if ended and not on_now else None})
    out['releases'] = rows
    held = [e for e in ev if (e['event'] == 'supervisor_decision' and e.get('choice') == 'correct')
            or e['event'] == 'supervisor_monitor_hold']
    out['monitor_holds'] = sum(e['event'] == 'supervisor_monitor_hold' for e in ev)
    last_off = max((w[1] for w in out['windows']), default=None)
    # recorded without v3: when NDT stopped (lost lock) before the fault ended, nothing can be judged
    out['ndt_end'] = float(z['ndt'][-1, 0])
    out['not_judgeable'] = last_off is None or out['ndt_end'] < last_off + 5
    out['held_at_end'] = (not out['not_judgeable']) and bool(held) and (not rows or rows[-1]['t'] < (held[-1]['t'] if held else 0)) \
        and last_off is not None and last_off < t_end - 5
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--split', default='all', choices=('dev', 'heldout', 'all'))
    ap.add_argument('--jobs', type=int, default=6)
    ap.add_argument('--only', default=None)
    a = ap.parse_args()
    ks, _ = E.keys_for(['imu', 'lidar'], a.split)
    import glob
    ks += sorted(os.path.basename(q)[:-4] for pre in ('nominal', 'lidar_relay_nominal')
                 for q in glob.glob(os.path.join(P.CACHE_DIR, f'{pre}__goal_*.npz')))
    if a.only:
        ks = [k for k in ks if a.only in k]
    E.floors(); P._sdf(); F.XS.sig(); F.X.floor_k()
    rows = []
    with Pool(min(a.jobs, 6)) as pool:
        for r in pool.imap_unordered(run, ks):
            rows.append(r)
            print(r['trial'], 'alarms' if 'alarms' in r else '', r.get('alarms', ''),
                  [(x['side'], 'PREMATURE' if x['premature'] else x['delay_s']) for x in r.get('releases', [])],
                  'HELD' if r.get('held_at_end') else '', f"mon-hold {r['monitor_holds']}" if r.get('monitor_holds') else '', 'NDT-ended' if r.get('not_judgeable') else '',
                  r.get('error', ''), flush=True)
    rows.sort(key=lambda r: r['trial'])
    out = os.path.join(LR.OUT, f'release_check_{a.split}')
    json.dump(rows, open(out + '.json', 'w'), indent=1, default=P._json)
    F_ = [r for r in rows if 'releases' in r]
    N_ = [r for r in rows if 'alarms' in r]
    rel = [x for r in F_ for x in r['releases']]
    pre = [x for x in rel if x['premature']]
    d = [x['delay_s'] for x in rel if x['delay_s'] is not None]
    lines = [f'# Release check ({a.split})', '',
             f'- fault trials {len(F_)}, releases {len(rel)} (gyro {sum(x["side"] == "gyro" for x in rel)}, '
             f'ndt {sum(x["side"] == "ndt" for x in rel)})',
             f'- premature (fault still on): {len(pre)}',
             f'- delay after the fault ended: median {np.median(d) if d else None}, max {max(d) if d else None} s',
             f'- held to the end although the fault ended: {sum(bool(r.get("held_at_end")) for r in F_)} '
             f'(not judgeable, NDT stopped in the recording before the fault ended: '
             f'{sum(bool(r.get("not_judgeable")) for r in F_)})',
             f'- fault-free drives {len(N_)}, with an alarm: {sum(r["alarms"] > 0 for r in N_)}',
             f'- monitor verdicts held until the fault cleared (2026-12-10): {sum(r.get("monitor_holds", 0) for r in F_)} in '
             f'{sum(bool(r.get("monitor_holds")) for r in F_)} trials',
             f'- crashed: {[r["trial"] for r in rows if r.get("error")]}', '',
             '| trial | releases (side: delay s / PREMATURE) | held at end |', '|---|---|---|']
    F_ = sorted(F_, key=lambda r: r['trial'])
    for r in F_:
        lines.append(f"| {r['trial']} | " + ', '.join(f"{x['side']}: {'PREMATURE' if x['premature'] else x['delay_s']}"
                                                    for x in r['releases']) + f" | {'yes' if r.get('held_at_end') else ('n/a, NDT stopped' if r.get('not_judgeable') else '')} |")
    open(out + '.md', 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines[:8]))


if __name__ == '__main__':
    main()
