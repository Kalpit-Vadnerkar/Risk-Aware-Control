#!/usr/bin/env python3
"""Step-2 pilot: does AWSIM's NPC spawner behave as hazard_director.py assumes? (2026-12-07)

Run it yourself with AWSIM + Autoware up and the ego PARKED at a goal's start (after
`./collect.sh --status` or a reset; no route needs to be engaged). It publishes only
DummyObject messages and reads perception; it never moves the ego.

  source /opt/ros/humble/setup.bash && source ../autoware/install/setup.bash
  python3 experiments/scripts/hazard_pilot.py --goal goal_012 --ahead-m 30
  python3 experiments/scripts/hazard_pilot.py --goal goal_012 --labels car,bus,pedestrian --despawn

For each label it:
  1. spawns the actor on the goal's route `--ahead-m` ahead of the ego (lane centre, speed 0);
  2. watches 6 s: first appearance in centerpoint, clustering, tracking and objects; position
     error of the tracked object vs the commanded pose; the size centerpoint measures (the
     prefab's real footprint, to replace hazard_scenarios.SHAPES);
  3. moves it (action 1) 5 m further along the route over 1.5 s at 30 Hz, and checks the track
     follows (error at the end);
  4. with --despawn, waits for AWSIM's own 30 s despawn and times it;
  5. deletes everything (label 0).
Report: experiments/analysis/step2/pilot_<time>.json, plus a summary on screen. Check by eye in
RViz that the car stands on the road (not floating, not under it).
"""
import argparse
import json
import math
import os
import sys
import time
import uuid

import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(SCRIPT_DIR))
sys.path.insert(0, os.path.join(REPO, 'experiments', 'lib'))
import hazard_scenarios as HS  # noqa: E402

TOPICS = {
    'centerpoint': '/perception/object_recognition/detection/centerpoint/objects',
    'clustering': '/perception/object_recognition/detection/clustering/objects',
    'tracking': '/perception/object_recognition/tracking/objects',
    'objects': '/perception/object_recognition/objects',
}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--goal', required=True)
    ap.add_argument('--ahead-m', type=float, default=30.0)
    ap.add_argument('--lateral-m', type=float, default=0.0)
    ap.add_argument('--labels', default='car')
    ap.add_argument('--despawn', action='store_true', help='also time AWSIM\'s 30 s despawn (slow)')
    a = ap.parse_args()

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
    from nav_msgs.msg import Odometry
    from autoware_perception_msgs.msg import DetectedObjects, TrackedObjects, PredictedObjects
    from hazard_director import dummy_msg, DUMMY_TOPIC

    arcs = json.load(open(os.path.join(REPO, 'experiments', 'configs', 'route_arcs.json')))['goals']
    frame = HS.RouteFrame(arcs[a.goal]['xy'])
    rclpy.init()
    node = Node('hazard_pilot')
    rel = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
                     history=HistoryPolicy.KEEP_LAST, depth=10)
    best = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                      history=HistoryPolicy.KEEP_LAST, depth=5)
    pub = node.create_publisher(DummyObject_type(), DUMMY_TOPIC, rel)
    state = {'ego': None, 'msgs': {k: None for k in TOPICS}}
    node.create_subscription(Odometry, '/awsim/ground_truth/localization/kinematic_state',
                             lambda m: state.__setitem__('ego', m), best)
    types = {'centerpoint': DetectedObjects, 'clustering': DetectedObjects, 'tracking': TrackedObjects,
             'objects': PredictedObjects}
    for k, tp in TOPICS.items():
        node.create_subscription(types[k], tp, (lambda m, k=k: state['msgs'].__setitem__(k, (time.time(), m))), best)

    def spin(sec):
        end = time.time() + sec
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.01)

    def pos(o, k):
        kin = o.kinematics
        p = (kin.initial_pose_with_covariance if k == 'objects' else kin.pose_with_covariance).pose.position
        return p.x, p.y

    def nearest(k, xy, r=4.0):
        m = state['msgs'][k]
        if m is None or time.time() - m[0] > 1.0:
            return None
        best_ = None
        for o in m[1].objects:
            x, y = pos(o, k)
            d = math.hypot(x - xy[0], y - xy[1])
            if d <= r and (best_ is None or d < best_[0]):
                best_ = (d, o)
        return best_

    spin(2.0)
    if state['ego'] is None:
        print('No ego ground truth: is AWSIM running?')
        return 1
    ep = state['ego'].pose.pose.position
    s_ego, d_ego = frame.project(ep.x, ep.y)
    print(f'ego at route s={s_ego:.1f} m, d={d_ego:.2f} m on {a.goal}')
    if abs(d_ego) > 3.0:
        print('WARNING: the ego is more than 3 m off this goal\'s route; pick the goal it is parked for.')
    report = {'goal': a.goal, 'ego_s': s_ego, 'ego_d': d_ego, 'ahead_m': a.ahead_m, 'runs': []}
    for label in a.labels.split(','):
        pub.publish(dummy_msg(node.get_clock().now().to_msg(), 0, 0))       # delete all first
        spin(0.5)
        s_act = s_ego + a.ahead_m
        x, y, yaw = frame.pose(s_act, a.lateral_m)
        lab = HS.SPAWN_LABEL[label]
        t_spawn = time.time()
        pub.publish(dummy_msg(node.get_clock().now().to_msg(), HS.AWSIM_ACTION_SPAWN, lab, x, y, yaw, 0.0,
                              HS.SHAPES[label]))
        first, err, size = {}, {}, None
        while time.time() - t_spawn < 6.0:
            spin(0.05)
            for k in TOPICS:
                n = nearest(k, (x, y))
                if n is not None and k not in first:
                    first[k] = round(time.time() - t_spawn, 2)
                if n is not None:
                    err[k] = round(n[0], 2)
                    if k == 'centerpoint':
                        size = [round(v, 2) for v in (n[1].shape.dimensions.x, n[1].shape.dimensions.y,
                                                      n[1].shape.dimensions.z)]
        run = {'label': label, 'spawn_xy': [x, y], 'first_seen_s': first, 'pos_err_m': err,
               'centerpoint_size_lwh': size}
        # move 5 m along the route over 1.5 s at 30 Hz
        t0 = time.time()
        while time.time() - t0 < 1.5:
            u = (time.time() - t0) / 1.5
            x2, y2, yaw2 = frame.pose(s_act + 5.0 * u, a.lateral_m)
            pub.publish(dummy_msg(node.get_clock().now().to_msg(), HS.AWSIM_ACTION_MOVE, lab, x2, y2, yaw2))
            spin(1 / 30)
        x2, y2, _ = frame.pose(s_act + 5.0, a.lateral_m)
        spin(1.5)
        n = nearest('tracking', (x2, y2))
        run['after_move_track_err_m'] = None if n is None else round(n[0], 2)
        if a.despawn:
            t_gone = None
            while time.time() - t_spawn < 40:
                spin(0.1)
                if nearest('tracking', (x2, y2), r=6.0) is None and time.time() - t_spawn > 5:
                    t_gone = round(time.time() - t_spawn, 1)
                    break
            run['despawn_after_s'] = t_gone
        pub.publish(dummy_msg(node.get_clock().now().to_msg(), 0, 0))
        spin(1.0)
        report['runs'].append(run)
        print(json.dumps(run))
    out = os.path.join(REPO, 'experiments', 'analysis', 'step2', f'pilot_{time.strftime("%Y%m%d_%H%M%S")}.json')
    os.makedirs(os.path.dirname(out), exist_ok=True)
    json.dump(report, open(out, 'w'), indent=1)
    print(f'\nwrote {out}')
    print('Expect: every stage sees it within ~1 s, tracking error < 1 m, after-move error < 1.5 m, '
          'despawn ~30 s. A label never seen = the spawn failed (ray cast) or the pose is off the road.')
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


def DummyObject_type():
    from tier4_simulation_msgs.msg import DummyObject
    return DummyObject


if __name__ == '__main__':
    sys.exit(main())
