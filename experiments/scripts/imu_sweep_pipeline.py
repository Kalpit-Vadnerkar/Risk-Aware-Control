#!/usr/bin/env python3
"""IMU severity sweep: freeze the evaluator, track collection, then score it once (2026-12-04).

The sweep is the clean held-out test of framework_eval_v2: no v2 setting may change after
the freeze. `freeze` records a hash of every file that decides v2's output; `score` refuses
to run if any of them changed (pass --allow-changed only to look, never to report).

  python3 experiments/scripts/imu_sweep_pipeline.py freeze            # once, before collection; commit the json
  python3 experiments/scripts/imu_sweep_pipeline.py status            # per block: collected / extracted / verified
  python3 experiments/scripts/imu_sweep_pipeline.py extract [--jobs 3] # needs ROS + Autoware sourced; no sim running
  python3 experiments/scripts/imu_sweep_pipeline.py verify            # onset-gate arming check per campaign
  python3 experiments/scripts/imu_sweep_pipeline.py score [--jobs 4]  # v2 --split heldout --families imu + controls

Collection itself is ./experiments/scripts/collect_imu_sweep.sh (blocks in BLOCKS order).
"""
import argparse
import glob
import hashlib
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
DATA = os.path.join(REPO, 'experiments', 'data')
CACHE = os.path.join(REPO, 'experiments', 'analysis', 'imu_sweep_predictions', 'cache')
FREEZE = os.path.join(REPO, 'experiments', 'configs', 'framework_eval_v2_freeze.json')
OUT = os.path.join(REPO, 'experiments', 'analysis', 'framework_eval')

# Collection order (runbook session 2). Each block is one ./collect.sh call; collect.sh resumes.
BLOCKS = [
    ('control', ['imu_sweep_nominal']),
    ('stuck', ['imu_sweep_stuck_ttt03', 'imu_sweep_stuck_ttt06', 'imu_sweep_stuck_ttt12']),
    ('scale', ['imu_sweep_scale_11', 'imu_sweep_scale_13', 'imu_sweep_scale_15',
               'imu_sweep_scale_18', 'imu_sweep_scale_22']),
    ('bias', ['imu_sweep_bias_001', 'imu_sweep_bias_002', 'imu_sweep_bias_003',
              'imu_sweep_bias_005', 'imu_sweep_bias_008', 'imu_sweep_bias_012']),
    ('drift_pulse', ['imu_sweep_drift', 'imu_sweep_pulse']),
    ('harmless', ['imu_sweep_stuck_clear', 'imu_sweep_scale_clear', 'h2_bias005_clear']),
    ('h2', ['h2_bias005_none20_long', 'h2_bias005_ttt03', 'h2_bias005_ttt06', 'h2_bias005_braking',
            'h2_bias005_curve', 'h2_stuck_braking', 'h2_stuck_curve']),
]
CAMPAIGNS = [c for _, cs in BLOCKS for c in cs]

# Every file whose content decides v2's held-out output.
FROZEN = [
    'experiments/scripts/framework_eval_v2.py',
    'experiments/scripts/framework_offline_eval.py',
    'experiments/scripts/predict_imu_sweep.py',
    'experiments/configs/framework_eval_v2_noise.json',
    'experiments/configs/framework_eval_floors.json',
    'experiments/configs/framework_eval_heldout.json',
]


def sha(path):
    return hashlib.sha256(open(os.path.join(REPO, path), 'rb').read()).hexdigest()


def git_head():
    try:
        return subprocess.check_output(['git', '-C', REPO, 'rev-parse', '--short', 'HEAD'], text=True).strip()
    except Exception:
        return None


def cmd_freeze(a):
    if os.path.exists(FREEZE) and not a.force:
        sys.exit(f'{FREEZE} exists; the evaluator is already frozen (use --force only to re-freeze '
                 'before any sweep trial is scored, and say so in docs/framework_eval_v2.md)')
    dirty = subprocess.run(['git', '-C', REPO, 'diff', '--quiet', '--'] + FROZEN).returncode
    if dirty:
        sys.exit('commit the frozen files first (git diff is not empty for them)')
    rec = {'frozen': a.date, 'commit': git_head(), 'files': {f: sha(f) for f in FROZEN},
           'rule': 'framework_eval_v2 is frozen for the IMU sweep. Score the sweep once with '
                   'imu_sweep_pipeline.py score; no setting changes after this date. Any later '
                   'change gets a new version name and is reported beside, not instead of, the frozen score.',
           'campaigns': CAMPAIGNS}
    json.dump(rec, open(FREEZE, 'w'), indent=1)
    print('wrote', FREEZE, '-> commit it')


def check_freeze():
    rec = json.load(open(FREEZE))
    bad = [f for f, h in rec['files'].items() if sha(f) != h]
    return rec, bad


def trials(c):
    out = []
    for d in sorted(glob.glob(os.path.join(DATA, c, 'goal_0*', 't*'))):
        try:
            ok = json.load(open(os.path.join(d, 'result.json'))).get('valid', False)
        except Exception:
            ok = False
        if ok and os.path.isdir(os.path.join(d, 'rosbag')):
            out.append(d)
    return out


def key_of(d):
    p = d.rstrip(os.sep).split(os.sep)
    return f'{p[-3]}__{p[-2]}__{p[-1]}'


def cmd_status(a):
    sys.path.insert(0, HERE)
    import framework_offline_eval as E
    dev = E.imu_dev_keys() or set()
    print(f"{'block':12s} {'campaign':26s} {'valid':>5s} {'cached':>6s} {'dev':>4s}")
    tot = [0, 0]
    for b, cs in BLOCKS:
        for c in cs:
            ts = trials(c)
            n_c = sum(os.path.exists(os.path.join(CACHE, key_of(d) + '.npz')) for d in ts)
            n_d = sum(key_of(d) in dev for d in ts)
            tot[0] += len(ts); tot[1] += n_c
            print(f'{b:12s} {c:26s} {len(ts):5d} {n_c:6d} {n_d:4d}')
    print(f"{'':12s} {'total':26s} {tot[0]:5d} {tot[1]:6d}")
    if os.path.exists(FREEZE):
        rec, bad = check_freeze()
        print(f"\nfrozen {rec['frozen']} at {rec['commit']}: " + ('intact' if not bad else 'CHANGED: ' + ', '.join(bad)))
    else:
        print('\nNOT FROZEN: run `freeze` before scoring any sweep trial')


def cmd_extract(a):
    todo = [c for c in CAMPAIGNS if trials(c)]
    if not todo:
        sys.exit('no collected sweep trials yet')
    if a.jobs > 6:
        sys.exit('--jobs above 6 risks OOM on this machine')
    # Guard: never read bags while the sim records (nominal-bags skill / runbook).
    if subprocess.run(['pgrep', '-f', 'run_experiments.py'], capture_output=True).returncode == 0:
        sys.exit('run_experiments.py is running: extract after the session, not during it')
    cmd = [sys.executable, os.path.join(HERE, 'predict_imu_sweep.py'), 'extract',
           '--jobs', str(a.jobs), '--campaigns', ','.join(todo)]
    print(' '.join(cmd), flush=True)
    sys.exit(subprocess.call(cmd))


def cmd_verify(a):
    todo = [c for c in CAMPAIGNS if trials(c) and c != 'imu_sweep_nominal']
    cmd = [sys.executable, os.path.join(HERE, 'verify_imu_zone_arming.py')]
    for c in todo:
        cmd += ['--campaign', c]
    print(' '.join(cmd), flush=True)
    sys.exit(subprocess.call(cmd))


def cmd_score(a):
    if not os.path.exists(FREEZE):
        sys.exit('not frozen: run `freeze` (and commit) before scoring')
    rec, bad = check_freeze()
    if bad and not a.allow_changed:
        sys.exit('frozen files changed since ' + rec['frozen'] + ': ' + ', '.join(bad) +
                 '\nthe held-out score must come from the frozen evaluator (git checkout ' + str(rec['commit']) +
                 ' -- <file>), or pass --allow-changed and do not report it as the frozen result')
    sys.path.insert(0, HERE)
    import framework_offline_eval as E
    ks, ctrl = E.keys_for(['imu'], 'heldout')
    missing = [key_of(d) for c in CAMPAIGNS for d in trials(c)
               if not os.path.exists(os.path.join(CACHE, key_of(d) + '.npz'))]
    print(f'{len(ks)} held-out IMU fault trials, {len(ctrl)} controls; {len(missing)} collected but not extracted')
    if missing and not a.allow_missing:
        sys.exit('extract first (or --allow-missing for a partial look)')
    r = subprocess.call([sys.executable, os.path.join(HERE, 'framework_eval_v2.py'),
                         '--split', 'heldout', '--families', 'imu', '--jobs', str(a.jobs)])
    if r:
        sys.exit(r)
    # Cost on fault-free drives: alarms per hour (each alarm = a brief gyro hold-out under v2).
    rows = [E.control_alarms(k) for k in ctrl]
    hrs = sum(x['drive_s'] for x in rows) / 3600 or float('nan')
    n = sum(x['consistency_alarms'] + x['lost_alarms'] for x in rows)
    out = {'controls': rows, 'drive_h': round(hrs, 3), 'alarms': n, 'alarms_per_h': round(n / hrs, 2) if rows else None,
           'freeze': rec, 'changed_files': bad}
    fn = os.path.join(OUT, 'v2_imu_sweep_controls.json')
    json.dump(out, open(fn, 'w'), indent=1)
    print(f'controls: {len(rows)} drives, {hrs:.2f} h, {n} alarms -> {fn}')
    if bad:
        print('WARNING: scored with changed files; not the frozen result')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', choices=('freeze', 'status', 'extract', 'verify', 'score'))
    ap.add_argument('--jobs', type=int, default=3)
    ap.add_argument('--date', default='2026-12-04')
    ap.add_argument('--force', action='store_true')
    ap.add_argument('--allow-changed', action='store_true')
    ap.add_argument('--allow-missing', action='store_true')
    a = ap.parse_args()
    {'freeze': cmd_freeze, 'status': cmd_status, 'extract': cmd_extract,
     'verify': cmd_verify, 'score': cmd_score}[a.cmd](a)


if __name__ == '__main__':
    main()
