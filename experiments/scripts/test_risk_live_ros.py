#!/usr/bin/env python3
"""Closed-loop ROS test of the live risk chain, no AWSIM / Autoware (2026-12-07).

Runs the real nodes as subprocesses on an isolated ROS_DOMAIN_ID:
  hazard_director.py   (scripted actor + its ground-truth future)
  risk_supervisor.py   (--mode active --responses edits)
  trajectory_relay.py
and plays the rest of the world:
  - "planning_validator": the risk_bench Autoware stand-in's plan on /planning/trajectory_autoware
    at 10 Hz (it sees the actor through the director's ground truth, 0.3 s late)
  - perception: the actor as a PredictedObject on /perception/object_recognition/objects
  - "controller_node_exe" + vehicle: tracks whatever arrives on /planning/trajectory perfectly
    (speed toward the trajectory's, +1 / -2.5 m/s^2) and publishes /localization/kinematic_state
    and the AWSIM ground truth, plus /clock
Checks: byte-identical passthrough before any override; the supervisor's edit reaches the
"controller" through the relay (mode OVERRIDE); the outcome (stalled car passed, no collision; stock
waits); handback to PASS; an MRM injected mid-pass keeps the edit's path and brakes on it (no collision).

  source /opt/ros/humble/setup.bash && source ../autoware/install/setup.bash
  python3 experiments/scripts/test_risk_live_ros.py [--scenario '{"kind": "stalled", "offset_m": 0.0}']
Exit 0 = all checks passed.
"""
import argparse
import hashlib
import json
import math
import os
import subprocess
import sys
import tempfile
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
LIB = os.path.join(REPO, 'experiments', 'lib')
sys.path[:0] = [HERE, LIB]
DOMAIN = '89'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--goal', default='goal_012')
    ap.add_argument('--scenario', default='{"kind": "stalled", "offset_m": 0.0}')
    ap.add_argument('--t-max', type=float, default=45.0)
    ap.add_argument('--params', default='{}', help='risk_loop.Params overrides for the supervisor (JSON)')
    ap.add_argument('--mrm-at', type=float, default=None, help='inject MRM_OPERATING at this sim time')
    a = ap.parse_args()
    os.environ['ROS_DOMAIN_ID'] = DOMAIN

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
    from rclpy.serialization import serialize_message
    from rosgraph_msgs.msg import Clock
    from nav_msgs.msg import Odometry
    from autoware_planning_msgs.msg import Trajectory
    from autoware_perception_msgs.msg import DetectedObjects, PredictedObjects, PredictedObject, ObjectClassification
    from autoware_adapi_v1_msgs.msg import MrmState
    import hazard_scenarios as HS
    import hazard_metrics as HM
    import risk_bench as B
    import risk_traj as RT

    scen = json.loads(a.scenario)
    arcs = json.load(open(os.path.join(REPO, 'experiments', 'configs', 'route_arcs.json')))['goals']
    spots = json.load(open(os.path.join(REPO, 'experiments', 'configs', 'scenario_spots.json')))
    frame = HS.RouteFrame(arcs[a.goal]['xy'])
    cfg = HS.resolve_spot(dict(scen), a.goal, spots)
    start_s = cfg['spot_s'] - 130.0
    scen_live = {**scen, 'refresh': True, 'refresh_near': True, 'hold_s': 1e9, 'max_active_s': 1e9}

    tmp = tempfile.mkdtemp(prefix='risk_live_')
    logs = {n: os.path.join(tmp, f'{n}.jsonl') for n in ('hazard', 'risk', 'relay')}
    env = dict(os.environ)
    procs = [
        subprocess.Popen(['python3', os.path.join(LIB, 'hazard_director.py'), '--scenario', json.dumps(scen_live),
                          '--log-file', logs['hazard'], '--zone-goals', a.goal, '--goal', a.goal],
                         env=env, stdout=open(os.path.join(tmp, 'hazard.out'), 'w'), stderr=subprocess.STDOUT),
        subprocess.Popen(['python3', os.path.join(LIB, 'trajectory_relay.py'), '--log-file', logs['relay']],
                         env=env, stdout=open(os.path.join(tmp, 'relay.out'), 'w'), stderr=subprocess.STDOUT),
        subprocess.Popen(['python3', os.path.join(LIB, 'risk_supervisor.py'), '--mode', 'active', '--responses', 'edits',
                          '--log-file', logs['risk'], '--params', a.params],
                         env=env, stdout=open(os.path.join(tmp, 'risk.out'), 'w'), stderr=subprocess.STDOUT),
    ]
    rclpy.init()
    rel = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
                     history=HistoryPolicy.KEEP_LAST, depth=1)
    world = Node('rac_test_world')
    validator = Node('planning_validator')
    controller = Node('controller_node_exe')
    pub_clock = world.create_publisher(Clock, '/clock', 10)
    pub_loc = world.create_publisher(Odometry, '/localization/kinematic_state', 10)
    pub_gt = world.create_publisher(Odometry, '/awsim/ground_truth/localization/kinematic_state', 10)
    pub_obj = world.create_publisher(PredictedObjects, '/perception/object_recognition/objects', 10)
    pub_mrm = world.create_publisher(MrmState, '/system/fail_safe/mrm_state', rel)
    pub_aw = validator.create_publisher(Trajectory, '/planning/trajectory_autoware', rel)
    state = {'traj': None, 'gt': None, 'out_hashes': [], 'aw_hashes': set()}
    controller.create_subscription(Trajectory, '/planning/trajectory',
                                   lambda m: (state.__setitem__('traj', RT.from_msg(m)),
                                              state['out_hashes'].append(hashlib.md5(serialize_message(m)).hexdigest())),
                                   rel)

    def on_gt(m):
        if m.objects:
            o = m.objects[0]
            p = o.kinematics.pose_with_covariance.pose
            yaw = 2 * math.atan2(p.orientation.z, p.orientation.w)
            vl, vt = o.kinematics.twist_with_covariance.twist.linear.x, o.kinematics.twist_with_covariance.twist.linear.y
            s_a, d_a = frame.project(p.position.x, p.position.y)
            state['gt'] = {'x': p.position.x, 'y': p.position.y, 'yaw': yaw,
                           'vx': vl * math.cos(yaw) - vt * math.sin(yaw), 'vy': vl * math.sin(yaw) + vt * math.cos(yaw),
                           's': s_a, 'd': d_a, 'label': o.classification[0].label,
                           'shape': [o.shape.dimensions.x, o.shape.dimensions.y, o.shape.dimensions.z]}
        else:
            state['gt'] = None
    world.create_subscription(DetectedObjects, '/rac/hazard/ground_truth', on_gt, rel)
    ex = rclpy.executors.SingleThreadedExecutor()
    for n in (world, validator, controller):
        ex.add_node(n)

    def spin(sec):
        t_end = time.time() + sec
        while time.time() < t_end:
            ex.spin_once(timeout_sec=0.002)

    from builtin_interfaces.msg import Time as RTime

    def stamp(t):
        return RTime(sec=int(t), nanosec=int((t % 1) * 1e9))

    def publish_ego(t, x, y, yaw, v):
        for pub in (pub_loc, pub_gt):
            o = Odometry()
            o.header.stamp, o.header.frame_id = stamp(t), 'map'
            o.pose.pose.position.x, o.pose.pose.position.y = float(x), float(y)
            o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            o.twist.twist.linear.x = float(v)
            pub.publish(o)

    stand = B.StandIn(frame)
    x, y, yaw = frame.pose(start_s)
    v, t = 10.0, 1000.0
    for _ in range(30):
        pub_clock.publish(Clock(clock=stamp(t)))
        publish_ego(t, x, y, yaw, v)
        spin(0.05)
    spin(4.0)                                         # discovery, relay self-check
    ego_tr, act_tr = [], []
    mrm_sent = False
    t_end = t + a.t_max
    k = 0
    while t < t_end:
        s_e, d_e = frame.project(x, y, (start_s - 10, start_s + 1000))
        pub_clock.publish(Clock(clock=stamp(t)))
        publish_ego(t, x, y, yaw, v)
        gt = state['gt']
        # perception (perfect) and the stand-in Autoware plan, 10 Hz
        po = PredictedObjects()
        po.header.stamp, po.header.frame_id = stamp(t), 'map'
        if gt is not None:
            o = PredictedObject()
            pose = o.kinematics.initial_pose_with_covariance.pose
            pose.position.x, pose.position.y = gt['x'], gt['y']
            pose.orientation.z, pose.orientation.w = math.sin(gt['yaw'] / 2), math.cos(gt['yaw'] / 2)
            o.kinematics.initial_twist_with_covariance.twist.linear.x = math.hypot(gt['vx'], gt['vy'])
            o.classification = [ObjectClassification(label=int(gt['label']), probability=1.0)]
            o.shape.dimensions.x, o.shape.dimensions.y, o.shape.dimensions.z = gt['shape']
            po.objects.append(o)
            act_tr.append([t, gt['x'], gt['y'], gt['yaw'], gt['vx'], gt['vy']])
        pub_obj.publish(po)
        plan, reason = stand.plan(t, s_e, v, gt)
        P = np.c_[plan['xy'], plan['yaw'], plan['v']]
        msg = RT.to_msg(RT.with_behind(P), stamp(t))
        state['aw_hashes'].add(hashlib.md5(serialize_message(msg)).hexdigest())
        pub_aw.publish(msg)
        if a.mrm_at is not None and t >= a.mrm_at and not mrm_sent:
            pub_mrm.publish(MrmState(state=MrmState.MRM_OPERATING))
            mrm_sent = True
        spin(0.1)
        # the vehicle tracks whatever trajectory the controller received
        tr = state['traj']
        if tr is not None and len(tr) > 2:
            d = np.hypot(tr[:, 0] - x, tr[:, 1] - y)
            i = int(np.argmin(d))
            v_t = tr[min(i + 1, len(tr) - 1), 3]
            v = max(0.0, min(v + 1.0 * 0.1, max(v - 2.5 * 0.1, v_t)))
            # steer onto the trajectory with pure pursuit (lookahead max(4 m, 1.2 s), wheel angle
            # <= 0.6 rad, wheelbase 2.79 m) instead of placing the car on it: a switch of trajectory
            # (handback to Autoware's path mid-pass) is then driven, not teleported (2026-12-08)
            s_tr = np.r_[0, np.cumsum(np.hypot(*np.diff(tr[:, :2], axis=0).T))]
            look = max(4.0, 1.2 * v)
            tx = float(np.interp(s_tr[i] + look, s_tr, tr[:, 0]))
            ty = float(np.interp(s_tr[i] + look, s_tr, tr[:, 1]))
            alpha = math.atan2(ty - y, tx - x) - yaw
            alpha = (alpha + math.pi) % (2 * math.pi) - math.pi
            kappa = float(np.clip(2 * math.sin(alpha) / max(math.hypot(tx - x, ty - y), 1e-3),
                                  -math.tan(0.6) / 2.79, math.tan(0.6) / 2.79))
            yaw = yaw + v * kappa * 0.1
            x, y = x + v * math.cos(yaw) * 0.1, y + v * math.sin(yaw) * 0.1
        ego_tr.append([t, x, y, yaw, v])
        t += 0.1
        k += 1
        if s_e > cfg['spot_s'] + 60:
            break
    spin(1.0)
    for p in procs:
        p.terminate()
    for p in procs:
        try:
            p.wait(10)
        except subprocess.TimeoutExpired:
            p.kill()
    rclpy.try_shutdown()

    ev = {n: [json.loads(l) for l in open(f)] for n, f in logs.items() if os.path.exists(f)}
    names = {n: [e['event'] for e in v] for n, v in ev.items()}
    modes = [(e['from'], e['to'], e['why']) for e in ev.get('relay', []) if e['event'] == 'traj_relay_mode']
    ok = True

    def check(c, m):
        nonlocal ok
        print(('PASS ' if c else 'FAIL ') + m)
        ok &= bool(c)

    lab = HM.label_trial(np.array(ego_tr), np.array(act_tr), (4.5, 1.8)) if act_tr else {}
    passthrough = [h for h in state['out_hashes'][:30]]
    print('relay modes:', modes)
    print('risk events:', sorted(set(names.get('risk', []))))
    print('outcome:', {k: lab.get(k) for k in ('tier', 'collision', 'min_gap_m', 'blocked_s', 'passed')})
    check('risk_ready' in names.get('risk', []) and 'risk_error' not in names.get('risk', []), 'supervisor ran without errors')
    sc = [e for e in ev.get('relay', []) if e['event'] == 'traj_relay_selfcheck']
    check(sc and sc[-1]['ok'], f"relay wiring self-check ({sc[-1]['out_publishers'] if sc else None})")
    check(passthrough and all(h in state['aw_hashes'] for h in passthrough), 'passthrough is byte-identical before any override')
    check(any(m[1] == 'OVERRIDE' for m in modes), 'the supervisor\'s edit went through the relay (OVERRIDE)')
    if a.mrm_at is None:
        check(any(m[0] in ('OVERRIDE', 'HANDBACK') and m[1] == 'PASS' for m in modes), 'handed back to Autoware (PASS)')
        check(lab and not lab['collision'] and lab['passed'], 'stalled car passed without a collision')
    else:
        mr = [e for e in ev.get('relay', []) if e['event'] == 'traj_relay_mrm']
        check(mr and mr[0]['mode'] == 'OVERRIDE', f"MRM arrived mid-pass ({mr[0]['mode'] if mr else 'not seen'})")
        check(not any('MRM' in m[2] for m in modes), 'MRM did not make the relay step aside')
        check(lab and not lab['collision'], f"no collision under MRM (min gap {lab.get('min_gap_m')})")
    check('traj_relay_reject' not in names.get('relay', []), 'no supervisor plan was rejected')
    print('logs:', tmp)
    print('ALL PASS' if ok else 'SOME CHECKS FAILED')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
