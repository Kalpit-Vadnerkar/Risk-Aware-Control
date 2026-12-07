#!/usr/bin/env python3
"""ROS integration test of hazard_director.py + object_fault_injector.py, no AWSIM (2026-12-07).

Runs both nodes as subprocesses on an isolated ROS_DOMAIN_ID and plays the rest of the world:
  - /clock and the ego's ground truth, replayed from a recorded nominal drive
    (experiments/analysis/step2/gt_cache, made by dry_run_hazards.py), sped up --speed x;
  - a perfect tracker: /perception/object_recognition/tracking/objects carries the actor
    wherever the director commands it (from /rac/hazard/ground_truth), unless --blind-tracker;
  - /perception/object_recognition/objects with the actor plus a far-away decoy object;
  - a subscriber named like a planner on objects_filtered (for the wiring check).
Then checks: the DummyObject stream (one spawn, deletes, refreshes, action codes, poses on the
route), the director's log (spawned, seen, end), and what reached objects_filtered under the
fault (drop: the actor never, the decoy always).

  source /opt/ros/humble/setup.bash && source ../autoware/install/setup.bash
  python3 experiments/scripts/test_step2_nodes_ros.py                       # stalled + drop
  python3 experiments/scripts/test_step2_nodes_ros.py --blind-tracker       # expect hazard_not_seen
  python3 experiments/scripts/test_step2_nodes_ros.py --scenario '{"kind": "lead_brake"}' --fault none
Exit code 0 = all checks passed.
"""
import argparse
import copy
import json
import math
import os
import subprocess
import sys
import tempfile
import time

import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(SCRIPT_DIR))
LIB = os.path.join(REPO, 'experiments', 'lib')
sys.path.insert(0, LIB)
DOMAIN = '87'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--goal', default='goal_012')
    ap.add_argument('--trial', default='t2_20261122_011433')
    ap.add_argument('--scenario', default='{"kind": "stalled", "offset_m": 0.0, "hold_s": 20}')
    ap.add_argument('--fault', default='drop', help="object fault, or 'none'")
    ap.add_argument('--speed', type=float, default=4.0)
    ap.add_argument('--blind-tracker', action='store_true')
    args = ap.parse_args()
    os.environ['ROS_DOMAIN_ID'] = DOMAIN

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
    from rosgraph_msgs.msg import Clock
    from nav_msgs.msg import Odometry
    from autoware_perception_msgs.msg import (DetectedObjects, PredictedObjects, PredictedObject,
                                              TrackedObjects, TrackedObject, ObjectClassification)
    from tier4_simulation_msgs.msg import DummyObject
    import hazard_scenarios as HS

    scen = json.loads(args.scenario)
    ego = np.load(os.path.join(REPO, 'experiments', 'analysis', 'step2', 'gt_cache',
                               f'{args.goal}__{args.trial}.npy'))
    arcs = json.load(open(os.path.join(REPO, 'experiments', 'configs', 'route_arcs.json')))['goals']
    spots = json.load(open(os.path.join(REPO, 'experiments', 'configs', 'scenario_spots.json')))
    frame = HS.RouteFrame(arcs[args.goal]['xy'])
    cfg = HS.resolve_spot(scen, args.goal, spots)
    # replay window: from 120 m before the spot to 60 m past its end (or the route end)
    prog = HS.Progress(frame)
    s_all = np.array([prog.update(x, y)[0] for x, y in ego[:, 1:3]])
    s0 = cfg['spot_s'] - 120.0
    s1 = cfg.get('spot_end_s', cfg['spot_s']) + 60.0
    k0 = int(np.argmax(s_all >= s0))
    k1 = int(np.argmax(s_all >= s1)) if (s_all >= s1).any() else len(ego) - 1
    seg = ego[k0:k1]
    print(f'replaying {args.goal} {args.trial}: s {s_all[k0]:.0f} -> {s_all[k1]:.0f}, '
          f'{seg[-1, 0] - seg[0, 0]:.0f} s sim at {args.speed}x; scenario {cfg}')

    tmp = tempfile.mkdtemp(prefix='step2_nodes_')
    hlog, olog = os.path.join(tmp, 'hazard.jsonl'), os.path.join(tmp, 'object.jsonl')
    env = dict(os.environ)
    procs = [subprocess.Popen(['python3', os.path.join(LIB, 'hazard_director.py'), '--scenario', json.dumps(scen),
                               '--log-file', hlog, '--zone-goals', args.goal, '--goal', args.goal],
                              env=env, stdout=open(os.path.join(tmp, 'hazard.out'), 'w'), stderr=subprocess.STDOUT)]
    if args.fault != 'none':
        procs.append(subprocess.Popen(['python3', os.path.join(LIB, 'object_fault_injector.py'), '--object-fault',
                                       args.fault, '--object-params', json.dumps({'target': 'hazard'}),
                                       '--log-file', olog, '--zone-goals', args.goal],
                                      env=env, stdout=open(os.path.join(tmp, 'object.out'), 'w'),
                                      stderr=subprocess.STDOUT))

    rclpy.init()
    rel = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
                     history=HistoryPolicy.KEEP_LAST, depth=50)
    world = Node('step2_test_world')
    planner = Node('fake_behavior_path_planner')
    pub_clock = world.create_publisher(Clock, '/clock', 10)
    pub_ego = world.create_publisher(Odometry, '/awsim/ground_truth/localization/kinematic_state', 10)
    pub_trk = world.create_publisher(TrackedObjects, '/perception/object_recognition/tracking/objects', 10)
    pub_obj = world.create_publisher(PredictedObjects, '/perception/object_recognition/objects', rel)
    dummies, gts, filtered = [], [], []
    world.create_subscription(DummyObject, '/simulation/dummy_perception_publisher/object_info',
                              lambda m: dummies.append((time.time(), m)), rel)
    world.create_subscription(DetectedObjects, '/rac/hazard/ground_truth', lambda m: gts.append(m), rel)
    planner.create_subscription(PredictedObjects, '/perception/object_recognition/objects_filtered',
                                lambda m: filtered.append(m), rel)
    ex = rclpy.executors.SingleThreadedExecutor()
    ex.add_node(world)
    ex.add_node(planner)

    def spin(sec):
        t_end = time.time() + sec
        while time.time() < t_end:
            ex.spin_once(timeout_sec=0.005)

    def stamp(t):
        from builtin_interfaces.msg import Time
        return Time(sec=int(t), nanosec=int((t % 1) * 1e9))

    # let discovery settle, then set the clock before the nodes see ego poses
    for _ in range(40):
        pub_clock.publish(Clock(clock=stamp(seg[0, 0])))
        spin(0.05)
    spin(3.0)
    decoy_xy = (seg[0, 1] + 200.0, seg[0, 2] + 200.0)
    t_wall0, t_sim0, k = time.time(), seg[0, 0], 0
    n_obj = 0
    last_obj_t = -1.0
    while k < len(seg):
        t_sim = t_sim0 + (time.time() - t_wall0) * args.speed
        while k < len(seg) and seg[k, 0] <= t_sim:
            t, x, y, yaw, v = seg[k]
            pub_clock.publish(Clock(clock=stamp(t)))
            o = Odometry()
            o.header.stamp, o.header.frame_id = stamp(t), 'map'
            o.pose.pose.position.x, o.pose.pose.position.y = float(x), float(y)
            o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            o.twist.twist.linear.x = float(v)
            pub_ego.publish(o)
            k += 1
            if t - last_obj_t >= 0.1:          # 10 Hz tracker / objects
                last_obj_t = t
                gt = gts[-1].objects[0] if gts and gts[-1].objects else None
                trk = TrackedObjects()
                trk.header.stamp, trk.header.frame_id = stamp(t), 'map'
                po = PredictedObjects()
                po.header.stamp, po.header.frame_id = stamp(t), 'map'
                for (px, py, is_actor) in ([(gt.kinematics.pose_with_covariance.pose.position.x,
                                             gt.kinematics.pose_with_covariance.pose.position.y, True)] if gt else []) \
                        + [(decoy_xy[0], decoy_xy[1], False)]:
                    if is_actor and not args.blind_tracker:
                        to = TrackedObject()
                        to.kinematics.pose_with_covariance.pose.position.x = px + 0.3
                        to.kinematics.pose_with_covariance.pose.position.y = py - 0.2
                        to.classification = [ObjectClassification(label=1, probability=0.9)]
                        trk.objects.append(to)
                    p = PredictedObject()
                    p.kinematics.initial_pose_with_covariance.pose.position.x = px + 0.3
                    p.kinematics.initial_pose_with_covariance.pose.position.y = py - 0.2
                    p.kinematics.initial_pose_with_covariance.pose.orientation.w = 1.0
                    p.classification = [ObjectClassification(label=1, probability=0.9)]
                    po.objects.append(p)
                pub_trk.publish(trk)
                pub_obj.publish(po)
                n_obj += 1
        spin(0.002)
    spin(2.0)
    for p in procs:
        p.terminate()
    for p in procs:
        try:
            p.wait(10)
        except subprocess.TimeoutExpired:
            p.kill()
    world.destroy_node()
    planner.destroy_node()
    rclpy.try_shutdown()

    # ── checks ───────────────────────────────────────────────────────────
    hev = [json.loads(l) for l in open(hlog)]
    names = [e['event'] for e in hev]
    ok = True

    def check(cond, msg):
        nonlocal ok
        print(('PASS ' if cond else 'FAIL ') + msg)
        ok &= bool(cond)

    spawns = [m for _, m in dummies if m.action == 0 and m.classification.label != 0]
    deletes = [m for _, m in dummies if m.action == 0 and m.classification.label == 0]
    moves = [m for _, m in dummies if m.action == 1]
    print(f'director events: {names}')
    print(f'DummyObject: {len(spawns)} spawn, {len(moves)} move, {len(deletes)} delete-all; '
          f'{len(filtered)} objects_filtered msgs; {n_obj} object msgs in')
    check('hazard_armed' in names, 'director armed for the goal')
    check(len(spawns) >= 1 and 'hazard_spawned' in names, 'actor spawned')
    if spawns:
        sp = spawns[0].initial_state.pose_covariance.pose.position
        s_sp, d_sp = frame.project(sp.x, sp.y, (cfg['spot_s'] - 60, cfg['spot_s'] + 200))
        want = cfg['spot_s'] if cfg['kind'] == 'stalled' else None
        if want is not None:
            check(abs(s_sp - want) < 0.5 and abs(d_sp - cfg.get('offset_m', 0.0)) < 0.05,
                  f'spawn pose on the route at s={s_sp:.1f} (spot {want}), d={d_sp:.2f}')
        check(spawns[0].initial_state.twist_covariance.twist.linear.x == 0.0, 'spawned at speed 0 (puppet)')
    if cfg['kind'] != 'stalled':
        check(len(moves) > 10, 'actor moved frame by frame (action 1)')
    # spacing of spawn / delete commands
    cmd_t = [t for t, m in dummies if m.action == 0]
    check(all(b - a >= HS.SPAWNER_GAP_S - 0.02 for a, b in zip(cmd_t, cmd_t[1:])),
          f'spawn/delete commands >= {HS.SPAWNER_GAP_S} s apart')
    check('hazard_end' in names, f"episode ended ({[e.get('reason') for e in hev if e['event'] == 'hazard_end']})")
    check(len(deletes) >= 1, 'actor deleted at the end')
    if args.blind_tracker:
        check('hazard_not_seen' in names, 'blind tracker -> hazard_not_seen (invalid-trial guard works)')
    else:
        check('hazard_seen' in names and 'hazard_not_seen' not in names, 'tracker saw the actor')
    if args.fault == 'drop':
        oev = [json.loads(l)['event'] for l in open(olog)]
        print(f'object relay events: {sorted(set(oev))}')
        check('object_fault_on' in oev, 'object fault switched on at the actor\'s appearance')
        check('object_wiring_error' not in oev, 'wiring check passed (planner-named subscriber, sole publisher)')
        actor_through = decoy_through = 0
        for m in filtered:
            for o in m.objects:
                p = o.kinematics.initial_pose_with_covariance.pose.position
                if math.hypot(p.x - decoy_xy[0] - 0.3, p.y - decoy_xy[1] + 0.2) < 1:
                    decoy_through += 1
                else:
                    actor_through += 1
        on_wall = [json.loads(l) for l in open(olog) if '"object_fault_on"' in l]
        check(decoy_through >= 0.9 * len(filtered), f'decoy passed through ({decoy_through}/{len(filtered)})')
        check(actor_through == 0, f'actor never reached planning ({actor_through} leaked)')
        check('object_fault_noop' not in oev, 'no no-op flag')
    print(f'logs: {tmp}')
    print('ALL PASS' if ok else 'SOME CHECKS FAILED')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
