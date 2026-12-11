#!/usr/bin/env python3
"""Freeze the framework (the decision and its live wiring) at a named version.

  python3 experiments/scripts/freeze.py freeze --version v3.1 --note "conformal alarm thresholds"
  python3 experiments/scripts/freeze.py check        # before scoring: every hash must still match
  python3 experiments/scripts/freeze.py history      # every version frozen so far

Each freeze records the version, the commit and a sha256 of every file the decision depends on, in
experiments/configs/framework_freeze.json. A new version keeps the previous ones under `history`, so
the files keep their names and the version lives in this record and in docs/versions.md (what changed
and why). Workflow for a change: edit the files, test, commit, freeze --version <next>, add the
entry to docs/versions.md. Results scored on a frozen version are reported beside, not replaced by,
a later version's. (framework_eval_v2 has its own older record: configs/framework_eval_v2_freeze.json.)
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
FREEZE = os.path.join(REPO, 'experiments', 'configs', 'framework_freeze.json')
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
    'experiments/scripts/conformal_floors.py',                       # v3.1
    'experiments/configs/framework_eval_floors_conformal.json',      # v3.1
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
    ap.add_argument('action', choices=('freeze', 'check', 'history'))
    ap.add_argument('--version', help='version name for a new freeze, e.g. v3.1')
    ap.add_argument('--note', default='', help='one line: what changed (details in docs/versions.md)')
    a = ap.parse_args()
    rec = json.load(open(FREEZE)) if os.path.exists(FREEZE) else None
    if a.action in ('check', 'history'):
        if rec is None:
            sys.exit('nothing frozen yet: run freeze.py freeze --version ...')
        if a.action == 'history':
            for h in rec.get('history', []) + [rec]:
                print(f"{h['version']:8s} {h['frozen']} {h['commit']}  {h.get('note', '')}")
            return
        bad = [f for f, h in rec['files'].items() if not os.path.exists(os.path.join(REPO, f)) or sha(f) != h]
        new = [f for f in FROZEN if f not in rec['files']]
        print(f"{rec['version']} frozen {rec['frozen']} at {rec['commit']}: "
              + ('all files match' if not bad else f'CHANGED: {bad}') + (f'; not in the record: {new}' if new else ''))
        sys.exit(1 if bad or new else 0)
    if not a.version:
        sys.exit('--version is required')
    if rec and a.version == rec['version']:
        sys.exit(f"{a.version} is already frozen; a change needs a new version name")
    missing = [f for f in FROZEN if not os.path.exists(os.path.join(REPO, f))]
    if missing:
        sys.exit(f'missing: {missing}')
    if subprocess.run(['git', '-C', REPO, 'diff', '--quiet', 'HEAD', '--'] + FROZEN).returncode:
        sys.exit('commit the frozen files first (they differ from HEAD)')
    head = subprocess.run(['git', '-C', REPO, 'rev-parse', '--short', 'HEAD'], capture_output=True,
                          text=True).stdout.strip()
    history = (rec.get('history', []) + [{k: v for k, v in rec.items() if k != 'history'}]) if rec else []
    new = {'version': a.version, 'frozen': datetime.date.today().isoformat(), 'commit': head, 'note': a.note,
           'files': {f: sha(f) for f in FROZEN},
           'rule': 'Score held-out campaigns once against this version; no setting changes after this date. '
                   'A change is a new version (freeze.py freeze --version ...) logged in docs/versions.md and '
                   'reported beside, not instead of, this score.',
           'campaigns': CAMPAIGNS, 'history': history}
    json.dump(new, open(FREEZE, 'w'), indent=1)
    print('wrote', FREEZE, '-> commit it, and add the version to docs/versions.md')


if __name__ == '__main__':
    main()
