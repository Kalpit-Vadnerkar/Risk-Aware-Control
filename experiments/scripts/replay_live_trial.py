#!/usr/bin/env python3
"""Replay a recorded LIVE trial through supervisor_core, offline, no ROS graph (2026-12-09).

Reads the streams the live node subscribes to from the trial's bag (topic-filtered), in stamp
order, with core.step() every 0.1 s of data time, as lib/live_supervisor.py does. NDT poses that
came from corrected clouds get the commanded error added back exactly as the live node does
(--ndt-fix cloud), using the trial's own logged supervisor commands, so the core sees the NDT it
would have seen uncorrected -- also after a release the new core would have made (the clouds were
clean by then, and the add-back of the recorded correction reconstructs them).

Use it to test a supervisor change on a trial that has already run:
  source /opt/ros/humble/setup.bash && source ../autoware/install/setup.bash
  python3 experiments/scripts/replay_live_trial.py experiments/data/live_lidar_extr_yaw_all_50/goal_007/t1_...
Prints the core's events and commands; --json writes them.
"""
import argparse
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path[:0] = [HERE, os.path.join(REPO, 'experiments', 'lib')]
import supervisor_core as SC  # noqa: E402
import lidar_faults as LFX    # noqa: E402

TOPICS = {'/localization/kinematic_state': 'est', '/localization/pose_estimator/pose_with_covariance': 'ndt',
          '/vehicle/status/steering_status': 'steer', '/sensing/imu/imu_data_faulted': 'imu_f'}


def _st(s):
    return s.sec + s.nanosec * 1e-9


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def load_streams(trial):
    import bag_access as BA
    rows = []
    for topic, m, _ in BA.iter_messages(os.path.join(trial, 'rosbag'), topics=list(TOPICS)):
        k = TOPICS[topic]
        if k == 'est':
            p, tw, c = m.pose.pose.position, m.twist.twist, m.pose.covariance
            rows.append((_st(m.header.stamp), k, (_st(m.header.stamp), p.x, p.y, _yaw(m.pose.pose.orientation),
                                                   tw.linear.x, tw.angular.z, c[0], c[1], c[7], c[35])))
        elif k == 'ndt':
            p = m.pose.pose.position
            rows.append((_st(m.header.stamp), k, (_st(m.header.stamp), p.x, p.y, _yaw(m.pose.pose.orientation))))
        elif k == 'steer':
            rows.append((_st(m.stamp), k, (_st(m.stamp), m.steering_tire_angle)))
        else:
            rows.append((_st(m.header.stamp), k, (_st(m.header.stamp), m.angular_velocity.z)))
    rows.sort(key=lambda r: r[0])
    return rows


def recorded_lidar_cmds(trial):
    """(t_from, t_cmd, command) for every NDT correction the live LiDAR relay received. A command
    takes effect when the relay logged it (lidar_correction, by seq), not when the supervisor
    created it: until 2026-12-09 the hold was published only after the early check (~2.3 s)."""
    ev = []
    for line in open(os.path.join(trial, 'fault_log.jsonl')):
        try:
            ev.append(json.loads(line))
        except json.JSONDecodeError:
            pass
    got = {e['seq']: e['sim_time_sec'] for e in ev if e.get('event') == 'lidar_correction' and 'seq' in e}
    out, t_lidar = [], None
    for e in ev:
        if e.get('event') != 'supervisor_command':
            continue
        t_rx = max(e['sim_time_sec'], got.get(e.get('seq'), e['sim_time_sec']))
        if e.get('ndt') == 'correct' and e.get('table'):
            if t_lidar is None:
                t_lidar = t_rx + 0.15
            out.append((t_lidar, t_rx, e))
        elif e.get('ndt') in ('pass', 'drop'):
            out.append((None, t_rx, None))
            t_lidar = None
    out.sort(key=lambda r: r[1])
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('trial')
    ap.add_argument('--goal', default=None)
    ap.add_argument('--json', default=None)
    a = ap.parse_args()
    meta = json.load(open(os.path.join(a.trial, 'metadata.json')))
    goal = a.goal or meta.get('goal_id') or meta.get('goal', {}).get('id') or a.trial.rstrip('/').split('/')[-2]
    lc = recorded_lidar_cmds(a.trial)
    # the live node's settings for this trial (its supervisor_startup event)
    for line in open(os.path.join(a.trial, 'fault_log.jsonl')):
        if '"supervisor_startup"' in line:
            st = json.loads(line)
            SC.F.HOLD_NDT = st.get('hold_ndt', 'drop')
            SC.F.GUARD_RELEASE_M = st.get('guard_release_m', SC.F.GUARD_RELEASE_M)
            print(f"live settings: hold_ndt {SC.F.HOLD_NDT}, guard_release_m {SC.F.GUARD_RELEASE_M}, "
                  f"ndt_fix {st.get('ndt_fix')}")
            break
    events = []
    core = SC.SupervisorCore(goal, log=lambda ev, d: events.append({'event': ev, **{k: v for k, v in d.items()
                                                                                     if k not in ('preds', 'stages')}}))
    cur, t_from, j = None, None, 0
    next_step = None
    for t, k, r in load_streams(a.trial):
        if k == 'ndt':
            while j < len(lc) and lc[j][1] <= t:      # commands issued before this NDT stamp
                t_from, _, cur = lc[j]
                j += 1
            if cur is not None and t_from is not None and t >= t_from:
                e_yaw, e_lat = LFX.table_error(cur, t)
                x, y, yaw = r[1], r[2], r[3]
                r = (t, x - math.sin(yaw) * e_lat, y + math.cos(yaw) * e_lat, yaw + e_yaw)
        core.add(k, r)
        if next_step is None:
            next_step = t + SC.STEP_S
        if t >= next_step:
            next_step = t + SC.STEP_S
            core.step()
    keep = ('supervisor_armed', 'supervisor_alarm', 'supervisor_side', 'supervisor_early', 'supervisor_decision',
            'supervisor_change', 'supervisor_change_ignored', 'supervisor_change_update', 'supervisor_release',
            'supervisor_rearm')
    for e in events:
        if e['event'] in keep or (e['event'] == 'supervisor_command' and e.get('kind') != 'track'):
            s = {k: (round(v, 4) if isinstance(v, float) else v) for k, v in e.items() if k not in ('table',)}
            print(json.dumps(s, default=str)[:300])
    print('final state:', core.state, 'episode', core.episode)
    if a.json:
        json.dump(events, open(a.json, 'w'), default=str, indent=1)


if __name__ == '__main__':
    main()
