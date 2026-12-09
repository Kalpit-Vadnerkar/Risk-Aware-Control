#!/usr/bin/env python3
"""Preflight for risk-supervisor sessions (2026-12-07). Run it before ./collect.sh rs_*.

  python3 experiments/scripts/risk_preflight.py              offline checks (no ROS needed)
  python3 experiments/scripts/risk_preflight.py --ros        + the running AWSIM / Autoware
  python3 experiments/scripts/risk_preflight.py --ros --expect relay|stock

Offline
  launch switch    planning.launch.xml reads RAC_PLANNING_TRAJ_TOPIC (README Autoware Modifications 12)
  drivable area    experiments/analysis/risk_loop/sdf_full.npz exists (else: risk_loop_offline.py --build-sdf)
  loop             risk_loop imports; one cycle on a synthetic scene, wall time vs the cycle
  campaigns        every rs_* campaign loads; its scenario block equals its s2_* control arm's
With --ros (AWSIM + Autoware up; collect.sh not yet running)
  launch mode      planning_validator publishes /planning/trajectory_autoware (relay launch) or
                   /planning/trajectory (stock); must match --expect
  inputs           rates of the plan, the ego state and the objects the supervisor reads
  stop factors     the planning-factor topics exist (the keep-going pass is gated on them)
Exit status 1 if any check FAILs.
"""
import argparse
import os
import subprocess
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path[:0] = [HERE, os.path.join(REPO, 'experiments', 'lib')]
AW = os.path.join(os.path.dirname(REPO), 'autoware', 'src')
PLANNING_LAUNCH = os.path.join(AW, 'launcher/autoware_launch/tier4_universe_launch/tier4_planning_launch/launch/planning.launch.xml')
RESULTS = []


def check(name, ok, detail='', warn=False):
    tag = 'PASS' if ok else ('WARN' if warn else 'FAIL')
    RESULTS.append((tag, name, detail))
    print(f'[{tag}] {name}: {detail}')


def offline():
    txt = open(PLANNING_LAUNCH).read() if os.path.exists(PLANNING_LAUNCH) else ''
    check('launch switch', 'RAC_PLANNING_TRAJ_TOPIC' in txt, PLANNING_LAUNCH)
    import risk_loop as RL
    check('drivable area', os.path.exists(RL.SDF_FILE),
          RL.SDF_FILE + ('' if os.path.exists(RL.SDF_FILE) else ' missing: run risk_loop_offline.py --build-sdf'))
    try:
        loop = RL.Loop(RL.Params(), sdf=lambda x, y: (6.0 - np.abs(np.asarray(y))).astype(np.float32))
        s = np.arange(200, dtype=float)
        plan = {'xy': np.stack([s, 0 * s], 1), 'yaw': 0 * s, 'v': np.full(200, 10.0), 'n': 150}
        A = np.array([[40.0, 0.0, 0.0, 0.0, 1, 4.5, 1.8], [10.0, 3.3, 0.0, 10.0, 1, 4.5, 1.8]])
        t = (np.arange(200) + 1) * RL.DT
        F = [np.stack([40 + 0 * t, 0 * t, 0 * t], 1), np.stack([10 + 10 * t, 3.3 + 0 * t, 0 * t], 1)]
        t0 = time.perf_counter()
        for _ in range(3):
            loop.step((0.0, 0.0, 0.0, 10.0), plan, A, F)
        ms = (time.perf_counter() - t0) / 3 * 1e3
        budget = 1e3 * RL.Params().cycle_s
        check('loop cycle', ms < budget, f'{ms:.0f} ms per cycle with 2 agents, conflict + defer (cycle {budget:.0f} ms)',
              warn=ms >= 0.6 * budget)
    except Exception as exc:
        check('loop cycle', False, repr(exc))
    import config
    c = config.load_campaigns()
    rs = [n for n in c if n.startswith('rs_')]
    bad = []
    for n in rs:
        ctrl = 's2_' + n[3:].replace('_levers', '')
        if c[n].scenario and ctrl in c and c[ctrl].scenario != c[n].scenario:
            bad.append(f'{n} vs {ctrl}')
    check('campaigns', not bad, f'{len(rs)} rs_* campaigns load' + (f'; scenario differs: {bad}' if bad else ''))


def online(expect):
    def info(topic):
        out = subprocess.run(['ros2', 'topic', 'info', topic], capture_output=True, text=True, timeout=15).stdout
        pubs = [l for l in out.splitlines() if l.startswith('Publisher count:')]
        return int(pubs[0].split(':')[1]) if pubs else 0
    relay = info('/planning/trajectory_autoware') > 0
    mode = 'relay' if relay else 'stock'
    check('launch mode', expect is None or expect == mode, f'{mode} launch'
          + ('' if expect is None or expect == mode else f' (expected {expect}: restart Autoware '
             f'{"with" if expect == "relay" else "without"} --traj-relay)'))
    for topic in (('/planning/trajectory_autoware' if relay else '/planning/trajectory'),
                  '/localization/kinematic_state', '/perception/object_recognition/objects'):
        out = subprocess.run(['timeout', '6', 'ros2', 'topic', 'hz', topic], capture_output=True, text=True).stdout
        rates = [float(l.split(':')[1]) for l in out.splitlines() if 'average rate' in l]
        check(f'input {topic}', bool(rates) and rates[-1] > 2.0, f'{rates[-1]:.1f} Hz' if rates else 'no messages',
              warn=topic.endswith('trajectory_autoware') or topic.endswith('/trajectory'))
    out = subprocess.run(['ros2', 'topic', 'list'], capture_output=True, text=True, timeout=15).stdout
    n = sum(1 for l in out.splitlines() if l.startswith('/planning/planning_factors/'))
    check('stop factors', n > 5, f'{n} planning-factor topics')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--ros', action='store_true')
    ap.add_argument('--expect', choices=('relay', 'stock'), default=None)
    a = ap.parse_args()
    offline()
    if a.ros:
        online(a.expect)
    n_fail = sum(1 for r in RESULTS if r[0] == 'FAIL')
    print(f"\n{len(RESULTS)} checks: {sum(r[0] == 'PASS' for r in RESULTS)} pass, "
          f"{sum(r[0] == 'WARN' for r in RESULTS)} warn, {n_fail} fail")
    sys.exit(1 if n_fail else 0)


if __name__ == '__main__':
    main()
