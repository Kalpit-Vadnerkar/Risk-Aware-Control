#!/usr/bin/env python3
"""
Post-hoc, independent verification that every IMU periodic on-cycle
(imu_bias/imu_scale_factor/imu_stuck_at) actually started inside its intended
zone — turn_zones for scale/stuck, bias_leadin_zones for bias. This is a "trust but verify" regression check, not evidence the
mechanism is currently broken (fault_injector.py's _wait_for_zone already
guarantees this by construction, confirmed live 2026-07-26): the value is
catching a FUTURE bug in that gating logic (wrong zone file, radius drift,
generation-tracking bug across a trial reset, etc.) independently of
fault_injector.py's own code, using nothing but the position each
'imu_bias_on' event recorded at arming time (added 2026-07-26 specifically
for this) and the same turn_zones.json fault_injector.py itself loads.

Each trial's fault_log.jsonl holds only that trial's events (the runner
cuts the injector's campaign log to the trial's time window).

Usage:
  python3 experiments/scripts/verify_imu_zone_arming.py --campaign imu_scale
  python3 experiments/scripts/verify_imu_zone_arming.py --campaign imu_bias_003 \
      --campaign imu_bias_008 --campaign imu_scale --campaign imu_stuck
"""

import argparse
import glob
import json
import math
import os
import sys

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_DIR = os.path.dirname(os.path.dirname(SCRIPT_DIR))
DATA_DIR = os.path.join(REPO_DIR, 'experiments', 'data')
TURN_ZONES_FILE = os.path.join(REPO_DIR, 'experiments', 'configs', 'turn_zones.json')
sys.path.insert(0, os.path.join(REPO_DIR, 'experiments', 'lib'))

# Imported from fault_injector.py when possible, not hand-copied — a
# hardcoded duplicate of these previously lived here and could silently
# drift from the live values without anyone noticing (found 2026-07-27
# auditing for exactly this class of disconnect between verification
# tooling and the code it's supposed to be checking). Falls back to a
# hardcoded copy only if ROS isn't sourced (fault_injector.py needs
# rclpy to import) — this script is documented as needing no ROS, and
# that's worth preserving even at the cost of a fallback duplicate.
try:
    from fault_injector import (  # noqa: E402
        _DEFAULT_IMU_TURN_ZONE_RADIUS_M as TURN_ZONE_RADIUS_M,
        _DEFAULT_IMU_LEADIN_ZONE_RADIUS_M as LEADIN_ZONE_RADIUS_M,
    )
except ImportError:
    TURN_ZONE_RADIUS_M = 15.0
    LEADIN_ZONE_RADIUS_M = 8.0

TOLERANCE_M = 1.0             # slack for GT sample spacing between the position that
                               # triggered arming and the logged position (both come
                               # from the same self._last_gt_xy, so this should be ~0
                               # in practice — a nonzero mismatch here would itself be
                               # a finding, not just noise to paper over)


def min_dist_to_zone(x, y, zone_points):
    if not zone_points:
        return float('inf')
    return min(math.hypot(x - zx, y - zy) for zx, zy in zone_points)


_ARCS = None


def check_gated(e, goal_id):
    """'' if the gated imu_bias_on event is consistent, else the reason."""
    global _ARCS
    import numpy as np
    import onset_gates as G
    if _ARCS is None:
        _ARCS = G.load_route_arcs()
    g, cfg, pos = e.get('gate') or {}, G.gate_config(e['onset_gate']), e['position']
    geom = _ARCS.get(goal_id)
    if geom is None:
        return f'no route_arcs.json entry for {goal_id}'
    d = np.hypot(geom.xy[:, 0] - pos['x'], geom.xy[:, 1] - pos['y'])
    if d.min() > 12.0:
        return f'arming position {d.min():.1f} m off the route'
    if g.get('s_m') is not None and np.min(np.abs(np.where(d <= d.min() + 1.0)[0] * geom.step_m - g['s_m'])) > 10.0:
        return f"logged s={g['s_m']} m does not match the position on the route"
    mode = cfg['mode']
    if mode == 'time_to_turn':
        ttt = g.get('ttt_s')
        if ttt is None or not (cfg['ttt_s'] - cfg['tol_s'] - 0.05 <= ttt <= cfg['ttt_s'] + 0.05):
            return f'ttt at arming {ttt} outside [{cfg["ttt_s"] - cfg["tol_s"]}, {cfg["ttt_s"]}]'
    elif mode == 'none_within':
        dist = g.get('dist_to_turn_m')
        if g.get('in_turn') is not None or (dist is not None and dist / cfg['speed_floor_mps'] < cfg['none_s'] - 0.05):
            return f'a turn within {cfg["none_s"]} s at arming (dist {dist} m)'
    elif mode == 'braking':
        if (g.get('accel_mps2') or 0) > -cfg['decel_mps2'] + 0.05:
            return f"accel {g.get('accel_mps2')} at arming is not braking"
    elif mode == 'curve_entry':
        if abs(g.get('steer_rad') or 0) < cfg['steer_rad'] - 1e-3:
            return f"steering {g.get('steer_rad')} below {cfg['steer_rad']}"
    return ''


def verify_trial(trial_dir, zones_by_goal):
    goal_id = os.path.basename(os.path.dirname(trial_dir))
    trial_name = os.path.basename(trial_dir)
    fault_log = os.path.join(trial_dir, 'fault_log.jsonl')
    if not os.path.exists(fault_log):
        return None

    zones = zones_by_goal.get(goal_id)
    if zones is None:
        return {'goal': goal_id, 'trial': trial_name, 'checked': 0, 'mismatches': [],
                'error': f'no turn_zones.json entry for {goal_id}'}

    turn_pts = [(p['x'], p['y']) for p in zones.get('turn_zones', [])]
    leadin_pts = [(p['x'], p['y']) for p in zones.get('bias_leadin_zones', [])]

    checked = 0
    mismatches = []
    for line in open(fault_log):
        try:
            e = json.loads(line)
        except json.JSONDecodeError:
            continue
        if e.get('event') != 'imu_bias_on':
            continue
        pos, zone_kind = e['position'], e['zone_kind']
        checked += 1
        if zone_kind.startswith('gate_'):
            # Onset-gated cycle (added 2026-11-28): no zone to be in. Re-derive
            # the arc length from the logged position (independent projection
            # onto route_arcs.json) and check the gate's own criterion.
            bad = check_gated(e, goal_id)
            if bad:
                mismatches.append({'cycle': e.get('cycle'), 'zone_kind': zone_kind, 'position': pos,
                                   'distance_to_nearest_zone_m': None, 'expected_radius_m': None,
                                   'gate_problem': bad})
            continue
        pts, radius = (leadin_pts, LEADIN_ZONE_RADIUS_M) if zone_kind == 'bias_leadin' \
            else (turn_pts, TURN_ZONE_RADIUS_M)
        d = min_dist_to_zone(pos['x'], pos['y'], pts)
        if d > radius + TOLERANCE_M:
            mismatches.append({
                'cycle': e.get('cycle'), 'zone_kind': zone_kind,
                'position': pos, 'distance_to_nearest_zone_m': round(d, 1),
                'expected_radius_m': radius,
            })

    return {'goal': goal_id, 'trial': trial_name, 'checked': checked, 'mismatches': mismatches}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--campaign', action='append', required=True)
    ap.add_argument('--turn-zones-file', default=TURN_ZONES_FILE)
    args = ap.parse_args()

    zones_data = json.load(open(args.turn_zones_file))
    zones_by_goal = zones_data.get('goals', {})

    total_checked = 0
    total_mismatches = 0
    for campaign in args.campaign:
        trial_dirs = sorted(glob.glob(os.path.join(DATA_DIR, campaign, 'goal_*', 't*')))
        print(f'\n=== {campaign} ({len(trial_dirs)} trials) ===')
        for trial_dir in trial_dirs:
            result = verify_trial(trial_dir, zones_by_goal)
            if result is None:
                continue
            if 'error' in result:
                print(f'  {result["goal"]}/{result["trial"]}: ERROR — {result["error"]}')
                continue
            total_checked += result['checked']
            total_mismatches += len(result['mismatches'])
            status = 'OK' if not result['mismatches'] else 'MISMATCH'
            print(f'  {result["goal"]}/{result["trial"]}: {result["checked"]} '
                  f'on-cycles checked in-zone — {status}')
            for m in result['mismatches']:
                if m.get('gate_problem'):
                    print(f"    cycle {m['cycle']} ({m['zone_kind']}): {m['gate_problem']}")
                    continue
                print(f'    cycle {m["cycle"]} ({m["zone_kind"]}): position {m["position"]} is '
                      f'{m["distance_to_nearest_zone_m"]}m from nearest zone '
                      f'(expected <= {m["expected_radius_m"]}m)')

    print(f'\n{total_checked} on-cycles checked, {total_mismatches} mismatches.')
    if total_mismatches:
        print('MISMATCHES FOUND — the zone-gating guarantee does not hold for this data. '
              'Do not trust it for turn-vs-straight or lead-in analysis without investigating.')


if __name__ == '__main__':
    main()
