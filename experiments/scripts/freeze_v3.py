#!/usr/bin/env python3
"""Freeze framework v3 before the held-out live sweep (2026-12-08), as framework_eval_v2 was frozen
for the IMU sweep (configs/framework_eval_v2_freeze.json).

  python3 experiments/scripts/freeze_v3.py freeze     # after committing the files below
  python3 experiments/scripts/freeze_v3.py check      # before scoring: every hash must still match

The freeze records the commit and a sha256 of every file the live v3 decision depends on. Score the
held-out campaigns once against it; any later change gets a new version name and is reported beside,
not instead of, the frozen score.
"""
import argparse
import datetime
import hashlib
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
FREEZE = os.path.join(REPO, 'experiments', 'configs', 'framework_v3_freeze.json')
FROZEN = [
    # decision: detect, explain, hypotheses, twin, choose (the frozen v2 files it builds on are
    # already pinned by framework_eval_v2_freeze.json and listed again here)
    'experiments/scripts/framework_eval_v3.py',
    'experiments/scripts/explain_v3.py',
    'experiments/scripts/explain_v3s.py',
    'experiments/scripts/twin_v3.py',
    'experiments/scripts/supervisor_core.py',
    'experiments/scripts/framework_eval_v2.py',
    'experiments/scripts/framework_offline_eval.py',
    'experiments/scripts/predict_imu_sweep.py',
    'experiments/configs/twin_plant_v3.json',
    'experiments/configs/framework_eval_v2_noise.json',
    'experiments/configs/framework_eval_floors.json',
    # live wiring: node and actuation
    'experiments/lib/live_supervisor.py',
    'experiments/lib/response_relay.py',
    'experiments/lib/lidar_fault_injector.py',
    'experiments/lib/lidar_faults.py',
]
CAMPAIGNS = ['live_shadow_sweep_nominal', 'live_shadow_sweep_bias_001', 'live_shadow_sweep_bias_002',
             'live_shadow_sweep_bias_003', 'live_shadow_sweep_bias_005', 'live_shadow_sweep_bias_008',
             'live_shadow_sweep_bias_012', 'live_shadow_sweep_scale_13', 'live_shadow_sweep_scale_18',
             'live_shadow_sweep_scale_22', 'live_shadow_sweep_scale_straight', 'live_shadow_sweep_stuck_ttt03',
             'live_shadow_sweep_stuck_ttt06', 'live_shadow_sweep_stuck_straight', 'live_shadow_sweep_drift',
             'live_shadow_sweep_pulse']


def sha(rel):
    return hashlib.sha256(open(os.path.join(REPO, rel), 'rb').read()).hexdigest()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('action', choices=('freeze', 'check'))
    ap.add_argument('--force', action='store_true', help='re-freeze (only before any held-out trial is scored)')
    a = ap.parse_args()
    if a.action == 'check':
        if not os.path.exists(FREEZE):
            sys.exit('not frozen yet: run freeze_v3.py freeze')
        rec = json.load(open(FREEZE))
        bad = [f for f, h in rec['files'].items() if sha(f) != h]
        print(f"frozen {rec['frozen']} at {rec['commit']}: " + ('all files match' if not bad else f'CHANGED: {bad}'))
        sys.exit(1 if bad else 0)
    if os.path.exists(FREEZE) and not a.force:
        sys.exit(f'{FREEZE} exists; v3 is already frozen')
    missing = [f for f in FROZEN if not os.path.exists(os.path.join(REPO, f))]
    if missing:
        sys.exit(f'missing: {missing}')
    if subprocess.run(['git', '-C', REPO, 'diff', '--quiet', 'HEAD', '--'] + FROZEN).returncode:
        sys.exit('commit the frozen files first (they differ from HEAD)')
    head = subprocess.run(['git', '-C', REPO, 'rev-parse', '--short', 'HEAD'], capture_output=True,
                          text=True).stdout.strip()
    rec = {'frozen': datetime.date.today().isoformat(), 'commit': head, 'files': {f: sha(f) for f in FROZEN},
           'rule': 'framework v3 is frozen for the held-out live sweep. Score those campaigns once; no '
                   'setting changes after this date. Any later change gets a new version name and is '
                   'reported beside, not instead of, the frozen score.',
           'campaigns': CAMPAIGNS}
    json.dump(rec, open(FREEZE, 'w'), indent=1)
    print('wrote', FREEZE, '-> commit it')


if __name__ == '__main__':
    main()
