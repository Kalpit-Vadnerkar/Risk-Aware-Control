#!/usr/bin/env python3
"""Offline dry run of the H2 onset gates on recorded nominal bags (2026-11-28).

Feeds each nominal trial's ground truth, /vehicle/status/velocity_status and
/vehicle/status/steering_status, in recorded order, through the SAME
`onset_gates.OnsetGate` code fault_injector.py runs live, after the same
runway rule (first TL zone entered and exited, moving >= 0.5 m/s; pooled map
TL points from fault_injector._load_tl_zone_points). Reports where each gate
would have armed and what actually followed (things the live gate cannot
know, used here only to check it):
  time_to_turn  realized time from arming to the turn entry
  none_within   realized time to the next turn; on-time before the
                before_turn release
  braking       did the car actually stop (v < 0.3 m/s within 20 s)?
  curve_entry   what was there: turn zone / curved road / lane change / other,
                and the peak |yaw rate| in the next 3 s (GT)

Usage (ROS + Autoware sourced, then the venv):
  python3 experiments/scripts/dry_run_onset_gates.py --goals goal_007,goal_012,goal_010,goal_013
Writes experiments/analysis/onset_gate_dry_run/summary.json (+ prints tables).
"""
import argparse
import glob
import json
import math
import os
import sys

import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_DIR = os.path.dirname(os.path.dirname(SCRIPT_DIR))
sys.path[:0] = [os.path.join(REPO_DIR, 'experiments', 'lib')]
import onset_gates as G  # noqa: E402

GT = '/awsim/ground_truth/localization/kinematic_state'
VEL = '/vehicle/status/velocity_status'
STEER = '/vehicle/status/steering_status'
TRAJ = '/planning/trajectory'
OUT_DIR = os.path.join(REPO_DIR, 'experiments', 'analysis', 'onset_gate_dry_run')

GATES = {
    'ttt_3': {'mode': 'time_to_turn', 'ttt_s': 3.0},
    'ttt_6': {'mode': 'time_to_turn', 'ttt_s': 6.0},
    'ttt_12': {'mode': 'time_to_turn', 'ttt_s': 12.0},
    'none_20': {'mode': 'none_within', 'none_s': 20.0},
    # 2026-11-29: also clear of traffic-light approaches and gentle curves
    'clear_15': {'mode': 'none_within', 'none_s': 15.0, 'clear_of': ['turn', 'curve', 'tl']},
    'clear_20': {'mode': 'none_within', 'none_s': 20.0, 'clear_of': ['turn', 'curve', 'tl']},
    'braking': {'mode': 'braking'},
    'braking_status_only': {'mode': 'braking', 'require_planned_stop': False},
    'curve_any': {'mode': 'curve_entry'},
    'curve_outside_turns': {'mode': 'curve_entry', 'where': 'outside_turns'},
    'curve_gentle_outside': {'mode': 'curve_entry', 'where': 'outside_turns', 'steer_rad': 0.012,
                             'rate_rad_s': 0.004},
}


def read_trial(bag):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from nav_msgs.msg import Odometry
    from autoware_vehicle_msgs.msg import SteeringReport, VelocityReport
    from autoware_planning_msgs.msg import Trajectory
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id=''), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=[GT, VEL, STEER, TRAJ]))
    ev = []
    while r.has_next():
        k, data, ts = r.read_next()
        t = ts * 1e-9
        if k == GT:
            m = deserialize_message(data, Odometry)
            q = m.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            ev.append((t, 'gt', m.pose.pose.position.x, m.pose.pose.position.y, yaw))
        elif k == TRAJ:
            m = deserialize_message(data, Trajectory)
            ev.append((t, 'traj', [(p.pose.position.x, p.pose.position.y, p.longitudinal_velocity_mps)
                                   for p in m.points]))
        elif k == VEL:
            ev.append((t, 'vel', deserialize_message(data, VelocityReport).longitudinal_velocity))
        else:
            ev.append((t, 'steer', deserialize_message(data, SteeringReport).steering_tire_angle))
    return ev


def runway_time(ev, tl_pts, radius):
    """Same rule as fault_injector._on_gt_pose (map-zone branch)."""
    seen = ok = was_in = False
    last = None
    for e in ev:
        if e[1] != 'gt':
            continue
        t, _, x, y, _ = e
        inz = any(math.hypot(x - px, y - py) <= radius for px, py in tl_pts)
        if inz:
            seen = True
        if seen and was_in and not inz:
            ok = True
        was_in = inz
        sp = 0.0 if last is None else math.hypot(x - last[1], y - last[2]) / max(t - last[0], 1e-3)
        last = (t, x, y)
        if ok and sp >= 0.5:
            return t
    return None


def zone_kind_at(geom, arcs_goal, s):
    if s is None:
        return 'unknown'
    if geom.in_turn(s) or any(t['s_start'] - 15 <= s <= t['s_end'] for t in geom.turns):
        return 'turn_zone'
    if any(c - 10 <= s <= c + 40 for c in arcs_goal.get('curved_road_s', [])):
        return 'curved_road'
    if any(c - 10 <= s <= c + 40 for c in arcs_goal.get('lane_change_s', [])):
        return 'lane_change'
    return 'other'


def analyse(ev, t_run, geom, arcs_goal):
    gts = np.array([(e[0], e[2], e[3], e[4]) for e in ev if e[1] == 'gt'])
    vel = np.array([(e[0], e[2]) for e in ev if e[1] == 'vel'])
    # GT yaw rate for the curve check
    keep = np.concatenate([[True], np.diff(gts[:, 0]) > 5e-3])     # drop duplicate stamps
    gts = gts[keep]
    yaw = np.unwrap(gts[:, 3])
    wr = np.gradient(yaw, gts[:, 0])
    # GT arc length (offline, whole trajectory) for realized time-to-turn
    prog = G.RouteProgress(geom)
    s_gt = np.array([prog.update(x, y) if True else 0 for x, y in gts[:, 1:3]], dtype=float)

    def t_reach(s_target, t_from):
        idx = np.where((gts[:, 0] >= t_from) & (s_gt >= s_target))[0]
        return float(gts[idx[0], 0] - t_from) if len(idx) else None

    out = {}
    for name, cfg in GATES.items():
        g = G.OnsetGate(cfg, geom)
        latest = {'traj': None, 'xy': (0.0, 0.0)}
        g.planned_stop = lambda: G.planned_stop_distance(latest['traj'], latest['xy'])
        fires, prev = [], 0
        for e in ev:
            t = e[0]
            if e[1] == 'traj':
                latest['traj'] = e[2]
                continue
            if e[1] == 'gt':
                latest['xy'] = (e[2], e[3])
                g.update_pose(t, e[2], e[3])
            elif e[1] == 'vel':
                g.update_velocity_status(t, e[2])
            else:
                g.update_steering(t, e[2])
            if g.fired > prev:
                prev = g.fired
                if t_run is None or t < t_run:
                    continue            # before runway: the live gate is not evaluated yet
                snap = dict(g.snapshot)
                rec = {'t_rel': round(t - ev[0][0], 1), 's_m': snap['s_m'], 'speed': snap['speed_mps'],
                       'ttt_s': snap['ttt_s'], 'dist_to_turn_m': snap['dist_to_turn_m']}
                if snap.get('dist_to_turn_m') is not None and snap['s_m'] is not None:
                    rec['realized_tt_turn_s'] = t_reach(snap['s_m'] + snap['dist_to_turn_m'], t)
                if cfg['mode'] == 'braking':
                    w = vel[(vel[:, 0] >= t) & (vel[:, 0] <= t + 20)]
                    stop = np.where(w[:, 1] < 0.3)[0]
                    rec['stopped_within_20s'] = bool(len(stop))
                    rec['t_to_stop_s'] = round(float(w[stop[0], 0] - t), 1) if len(stop) else None
                    rec['accel'] = snap['accel_mps2']
                    rec['planned_stop_m'] = snap.get('planned_stop_m')
                if cfg['mode'] == 'curve_entry':
                    w = (gts[:, 0] >= t) & (gts[:, 0] <= t + 3)
                    rec['peak_yaw_rate_3s'] = round(float(np.abs(wr[w]).max()), 3) if w.any() else None
                    rec['kind'] = zone_kind_at(geom, arcs_goal, snap['s_m'])
                    rec['steer'] = snap['steer_rad']
                if cfg['mode'] == 'none_within':
                    # how long until the before_turn release would end it
                    gg = G.OnsetGate(cfg, geom)
                    rel = None
                    for e2 in ev:
                        if e2[1] == 'gt':
                            gg.update_pose(e2[0], e2[2], e2[3])
                        elif e2[1] == 'vel':
                            gg.update_velocity_status(e2[0], e2[2])
                        else:
                            continue
                        if e2[0] >= t and gg.end_reached('before_turn', None):
                            rel = round(e2[0] - t, 1)
                            break
                    rec['on_until_release_s'] = rel
                fires.append(rec)
        out[name] = fires
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--goals', default='goal_007,goal_012,goal_010,goal_013')
    ap.add_argument('--campaign', default='nominal')
    ap.add_argument('--max-trials', type=int, default=3)
    ap.add_argument('--gates', default=None, help='JSON {name: onset_gate cfg} replacing the default set')
    a = ap.parse_args()
    if a.gates:
        GATES.clear()
        GATES.update(json.loads(a.gates))
    from fault_injector import _DEFAULT_TL_ZONE_RADIUS_M, _load_tl_zone_points
    goals = a.goals.split(',')
    arcs = json.load(open(G.DEFAULT_ROUTE_ARCS_FILE))
    geoms = G.load_route_arcs(goals)
    # the live injector pools TL points over --zone-goals (the campaign's goals)
    tl_pts = _load_tl_zone_points(goals)
    print(f'{len(tl_pts)} pooled TL points for the runway rule')
    summary = {}
    for gid in goals:
        trials = sorted(glob.glob(os.path.join(REPO_DIR, 'experiments', 'data', a.campaign, gid, 't*', 'rosbag')))
        for bag in trials[:a.max_trials]:
            tname = os.path.basename(os.path.dirname(bag))
            ev = read_trial(bag)
            t_run = runway_time(ev, tl_pts, _DEFAULT_TL_ZONE_RADIUS_M)
            res = analyse(ev, t_run, geoms[gid], arcs['goals'][gid])
            res['runway_t_rel'] = None if t_run is None else round(t_run - ev[0][0], 1)
            summary[f'{gid}/{tname}'] = res
            print(f'\n== {gid}/{tname}  runway cleared at t={res["runway_t_rel"]} s')
            for name in GATES:
                fs = res[name]
                if not fs:
                    print(f'  {name:<20} never fires')
                    continue
                first = fs[0]
                extra = {k: v for k, v in first.items() if k not in ('t_rel', 's_m', 'speed')}
                print(f'  {name:<20} {len(fs)} firing(s); first t={first["t_rel"]} s, s={first["s_m"]} m, '
                      f'v={first["speed"]} -> {extra}')
    os.makedirs(OUT_DIR, exist_ok=True)
    with open(os.path.join(OUT_DIR, 'summary.json'), 'w') as f:
        json.dump(summary, f, indent=1)
    # aggregate
    print('\n== aggregate (first firing per trial = what max_cycles 1 arms)')
    for name in GATES:
        firsts = [v[name][0] for v in summary.values() if v[name]]
        n_tr = len(summary)
        line = f'  {name:<20} armed in {len(firsts)}/{n_tr} trials'
        if name.startswith('ttt'):
            ttt = [f['ttt_s'] for f in firsts]
            real = [f['realized_tt_turn_s'] for f in firsts if f.get('realized_tt_turn_s') is not None]
            line += f'; ttt at arm {np.min(ttt):.1f}-{np.max(ttt):.1f} s; realized time to turn entry ' \
                    f'{np.median(real):.1f} s median ({np.min(real):.1f}-{np.max(real):.1f})' if real else ''
        if name == 'none_20' or name.startswith('clear_'):
            rel = [f['on_until_release_s'] for f in firsts if f['on_until_release_s'] is not None]
            real = [f['realized_tt_turn_s'] for f in firsts if f.get('realized_tt_turn_s') is not None]
            line += (f'; on-time before release {np.min(rel):.0f}-{np.max(rel):.0f} s' if rel else '') + \
                    (f'; realized time to next turn >= {np.min(real):.0f} s' if real else '')
        if name.startswith('braking'):
            allf = [f for v in summary.values() for f in v[name]]
            st = [f['stopped_within_20s'] for f in allf]
            line += f'; all firings: {sum(st)}/{len(st)} followed by a stop within 20 s'
        if name.startswith('curve'):
            allf = [f for v in summary.values() for f in v[name]]
            kinds = {}
            for f in allf:
                kinds[f['kind']] = kinds.get(f['kind'], 0) + 1
            line += f'; all firings by place: {kinds}'
        print(line)
    print(f'\nWrote {os.path.join(OUT_DIR, "summary.json")}')


if __name__ == '__main__':
    main()
