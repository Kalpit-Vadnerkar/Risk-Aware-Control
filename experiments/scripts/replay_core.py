#!/usr/bin/env python3
"""Replay one cached trial through the CURRENT supervisor_core (no ROS) and print its events in
seconds after the fault onset, next to what the live supervisor logged for the same trial.

Use it to test a change to the core on a trial that went wrong live. On a LIVE recording the
replay is only faithful up to the live supervisor's first command (after it, the recording
contains the live response); --until cuts the replay there by default.

  python3 experiments/scripts/replay_core.py live_lidar_extr_yaw_top_50__goal_007__t3_20261210_043726
  python3 experiments/scripts/replay_core.py KEY [KEY ...] [--until-s 30] [--full]
"""
import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import live_shadow_replay as LR  # noqa: E402

SC, F, P, TW = LR.SC, LR.F, LR.P, LR.TW
KEEP = ('supervisor_alarm', 'supervisor_side', 'supervisor_early', 'supervisor_decision', 'supervisor_release',
        'supervisor_rearm', 'supervisor_change', 'supervisor_monitor_hold')
CMD_KINDS = ('hold', 'stop', 'release', 'freeze')


def trial_dir(key):
    return os.path.join(P.REPO_DIR, 'experiments', 'data', *key.split('__'))


def live_events(key):
    p = os.path.join(trial_dir(key), 'fault_log.jsonl')
    ev = []
    if os.path.exists(p):
        for line in open(p):
            j = json.loads(line)
            if j.get('event') in KEEP or (j.get('event') == 'supervisor_command' and j.get('kind') in CMD_KINDS):
                ev.append(j)
            if j.get('event', '').endswith('_on') and j['event'].startswith(('lidar_fault', 'imu_')):
                ev.append(j)
    return ev


def onset(ev):
    return next((e['sim_time_sec'] for e in ev if e['event'].endswith('_on')), None)


def fmt(e, on):
    name = e['event'].replace('supervisor_', '')
    t = e.get('t', e.get('sim_time_sec'))
    extra = e.get('channel') or e.get('choice') or e.get('kind') or e.get('side') or ''
    best = e.get('best')
    return f"{name}:{extra}{'(' + best + ')' if best else ''}@{t - (on or 0):.1f}"


def replay(key, until_s=None):
    F.HOLD_NDT, F.GUARD_RELEASE_M = 'correct', 0.08
    TW.use_plant(LR.PLANT)
    z = P.load_cache(key)
    ev = []
    core = SC.SupervisorCore(key.split('__')[1], plant=LR.PLANT, futures=True,
                             log=lambda e, d: ev.append({'event': e, **{k: v for k, v in d.items()
                                                                       if k not in ('preds', 'stages', 'table')}}))
    core.key = key
    nxt = None
    stop_t = None
    for t, k, r in LR.streams(z):
        if until_s is not None and stop_t is not None and t > stop_t:
            break
        core.add(k, r)
        if nxt is None:
            nxt = t + SC.STEP_S
        if t >= nxt:
            nxt = t + SC.STEP_S
            for c in core.step() or []:
                ev.append({'event': 'supervisor_command', **{k: v for k, v in c.items() if k != 'table'}})
        if stop_t is None and until_s is not None and LR_onset.get(key) is not None:
            stop_t = LR_onset[key] + until_s
    return [e for e in ev if e['event'] in KEEP or (e['event'] == 'supervisor_command' and e.get('kind') in CMD_KINDS)]


LR_onset = {}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('keys', nargs='+')
    ap.add_argument('--until-s', type=float, default=None,
                    help='stop the replay this long after onset (default: the live first command)')
    ap.add_argument('--full', action='store_true', help='replay the whole recording')
    a = ap.parse_args()
    for key in a.keys:
        lv = live_events(key)
        on = onset(lv)
        LR_onset[key] = on
        first_cmd = next((e['t'] - on for e in lv if e['event'] == 'supervisor_command' and on is not None
                          and e['t'] >= on), None)
        until = None if a.full else (a.until_s if a.until_s is not None else first_cmd)
        rp = replay(key, until)
        print(f'== {key}  (onset {"none" if on is None else f"{on:.2f}"}; replay to {"end" if until is None else f"onset + {until:.1f} s"})')
        print('  live  :', ' '.join(fmt(e, on) for e in lv if not e['event'].endswith('_on')))
        print('  replay:', ' '.join(fmt(e, on) for e in rp))


if __name__ == '__main__':
    main()
