#!/usr/bin/env python3
"""ROS test of the LiDAR relay's supervisor-commanded cloud correction, no AWSIM / Autoware (2026-12-08).

Runs the real lidar_fault_injector.py (passthrough, no fault) on an isolated ROS_DOMAIN_ID and
plays AWSIM's LiDARs (synthetic PointCloud2 in the AWSIM layout) and the supervisor's commands.
Checks:
  1. passthrough: output bytes identical to input before any command;
  2. {"lidar": "correct", table}: every output point equals lidar_faults.correction_affine of the
     input (each sensor, its own kit->sensor transform), and the correction follows the table in time;
  3. {"lidar": "pass"}: byte-identical passthrough again;
  4. the relay logged the commands.
Also checks offline that a recorded mount fault followed by the correction of its measured NDT error
returns the points (residual < 0.1 m out to 40 m), and that the supervisor's add-back of the
commanded error inverts the response relay's pose correction.

  source /opt/ros/humble/setup.bash && source ../autoware/install/setup.bash
  python3 experiments/scripts/test_lidar_cloud_correction_ros.py
Exit 0 = all checks passed.
"""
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
DOMAIN = '88'

import lidar_faults as LF  # noqa: E402

FIELDS = [('x', 0, 7), ('y', 4, 7), ('z', 8, 7), ('intensity', 12, 2), ('return_type', 13, 2),
          ('channel', 14, 4), ('azimuth', 16, 7), ('elevation', 20, 7), ('distance', 24, 7),
          ('time_stamp', 28, 6)]


def offline_checks():
    ok = True
    Rbk, tbk = LF.base_to_kit_fallback()
    rng = np.random.default_rng(1)
    for p in ({'dyaw_deg': 5.0}, {'dy_m': 1.0}):
        T = np.eye(4); T[:3, :3] = Rbk; T[:3, 3] = tbk
        F = np.eye(4); F[:3, :3] = LF.rpy_matrix(0, 0, math.radians(p.get('dyaw_deg', 0))); F[:3, 3] = [0, p.get('dy_m', 0), 0]
        E = T @ np.linalg.inv(F) @ np.linalg.inv(T)
        ey, el = math.atan2(E[1, 0], E[0, 0]), E[1, 3]
        worst = 0.0
        for s in LF.SENSORS:
            R, t = LF.kit_to_sensor_fallback(s)
            pts = rng.uniform(-40, 40, (3, 2000))
            A, b = LF.compose(LF.correction_affine(ey, el, R, t, Rbk, tbk), LF.extrinsic_affine(1.0, p, R, t))
            worst = max(worst, float(np.abs(A @ pts + b[:, None] - pts).max()))
        print(f'  offline round trip {p}: E = ({math.degrees(ey):.2f} deg, {el:.3f} m), residual {worst:.3f} m')
        ok &= worst < 0.1
    # add-back (live_supervisor --ndt-fix cloud) inverts response_relay.correct_pose
    x, y, yaw, ey, el = 10.0, 5.0, 0.7, math.radians(-5), 0.3
    yc = yaw - ey
    xc, yc_ = x + math.sin(yc) * el, y - math.cos(yc) * el            # response_relay.correct_pose
    xb, yb = xc - math.sin(yc) * el, yc_ + math.cos(yc) * el          # live_supervisor._on_ndt add-back
    back = (xb, yb, yc + ey)
    print(f'  add-back inverts the pose correction: {np.allclose(back, (x, y, yaw))}')
    ok &= bool(np.allclose(back, (x, y, yaw)))
    return ok


def main():
    print('offline:')
    ok = offline_checks()
    os.environ['ROS_DOMAIN_ID'] = DOMAIN
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import PointCloud2, PointField
    from std_msgs.msg import String

    tmp = tempfile.mkdtemp(prefix='cloudcorr_')
    log = os.path.join(tmp, 'lidar.jsonl')
    proc = subprocess.Popen(['python3', os.path.join(LIB, 'lidar_fault_injector.py'), '--log-file', log],
                            stdout=open(os.path.join(tmp, 'stdout.txt'), 'w'), stderr=subprocess.STDOUT)
    rclpy.init()
    node = Node('cloudcorr_test')
    q = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                   history=HistoryPolicy.KEEP_LAST, depth=5)
    rel = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
                     history=HistoryPolicy.KEEP_LAST, depth=10)
    pubs = {s: node.create_publisher(PointCloud2, f'/sensing/lidar/{s}/pointcloud_raw_ex', q) for s in LF.SENSORS}
    got = {s: [] for s in LF.SENSORS}
    for s in LF.SENSORS:
        node.create_subscription(PointCloud2, f'/sensing/lidar/{s}/pointcloud_raw_ex_faulted',
                                 lambda raw, s=s: got[s].append(bytes(raw)), q, raw=True)
    cmd = node.create_publisher(String, '/rac/supervisor/command', rel)
    rng = np.random.default_rng(2)

    def cloud(stamp, n=500):
        a = np.zeros(n, LF.PT)
        a['x'], a['y'], a['z'] = rng.uniform(-40, 40, n), rng.uniform(-40, 40, n), rng.uniform(-2, 1, n)
        a['distance'] = np.sqrt(a['x'] ** 2 + a['y'] ** 2 + a['z'] ** 2)
        m = PointCloud2()
        m.header.stamp.sec, m.header.stamp.nanosec = int(stamp), int(round((stamp % 1) * 1e9))
        m.header.frame_id = 'velodyne_top'
        m.height, m.width = 1, n
        m.fields = [PointField(name=f, offset=o, datatype=d, count=1) for f, o, d in FIELDS]
        m.point_step, m.row_step, m.is_dense = LF.PT.itemsize, LF.PT.itemsize * n, True
        m.data = a.tobytes()
        return m, a

    def spin(sec):
        t0 = time.time()
        while time.time() - t0 < sec:
            rclpy.spin_once(node, timeout_sec=0.02)

    def wait_sub():
        t0 = time.time()
        while time.time() - t0 < 20:
            if all(p.get_subscription_count() > 0 for p in pubs.values()) and cmd.get_subscription_count() > 0:
                return True
            spin(0.2)
        return False

    def send_and_get(stamp):
        sent = {}
        for s in LF.SENSORS:
            got[s].clear()
            m, a = cloud(stamp)
            sent[s] = (serialize_message(m), a)
            pubs[s].publish(m)
        t0 = time.time()
        while time.time() - t0 < 3 and not all(got[s] for s in LF.SENSORS):
            spin(0.05)
        return sent

    def pts_of(buf):
        return LF.points_view(buf, LF.parse_layout(buf))

    def same(s, sent_s):
        # the rmw may pad a serialized message differently from serialize_message(): compare the
        # stamp and the point bytes the relay forwards, and report a byte-level diff for the record
        a, b = got[s][-1], sent_s[0]
        return (LF.cloud_stamp(a) == LF.cloud_stamp(b) and pts_of(a).tobytes() == pts_of(b).tobytes(),
                a == b, len(a), len(b))

    try:
        if not wait_sub():
            print('FAIL: relay did not subscribe'); return 1
        spin(1.0)
        # 1. passthrough
        sent = send_and_get(100.0)
        r = [same(s, sent[s]) if got[s] else (False, False, 0, 0) for s in LF.SENSORS]
        c1 = all(x[0] for x in r)
        print(f'1 passthrough: stamp and points identical: {c1} (whole message byte-identical: {[x[1] for x in r]}, lengths {[x[2:] for x in r]})')
        # 2. correction (yaw ramps in time: check the table is evaluated at the cloud stamp)
        table = {'t': [200.0, 210.0], 'yaw': [math.radians(-5), math.radians(-6)], 'lat': [0.08, 0.5]}
        cmd.publish(String(data=json.dumps({'kind': 'correct', 'lidar': 'correct', 'ndt': 'pass',
                                            'table': table, 'rate': [0.0, 0.0], 'seq': 1})))
        spin(0.5)
        Rbk, tbk = LF.base_to_kit_fallback()
        c2 = True
        for stamp in (205.0, 215.0):
            sent = send_and_get(stamp)
            ey, el = LF.table_error({'table': table, 'rate': [0, 0]}, stamp)
            for s in LF.SENSORS:
                if not got[s]:
                    c2 = False; continue
                R, t = LF.kit_to_sensor_fallback(s)
                A, b = LF.correction_affine(ey, el, R, t, Rbk, tbk)
                a = sent[s][1]
                xyz = np.stack([a['x'], a['y'], a['z']]).astype(np.float64)
                exp = A @ xyz + b[:, None]
                o = pts_of(got[s][-1])
                err = float(np.abs(np.stack([o['x'], o['y'], o['z']]) - exp).max())
                c2 &= err < 1e-3
            print(f'2 correction at t={stamp}: e_yaw {math.degrees(ey):.2f} deg, e_lat {el:.2f} m -> points match: {c2}')
        # 3. pass again
        cmd.publish(String(data=json.dumps({'kind': 'release', 'lidar': 'pass', 'ndt': 'pass', 'seq': 2})))
        spin(0.5)
        sent = send_and_get(220.0)
        c3 = all(same(s, sent[s])[0] if got[s] else False for s in LF.SENSORS)
        print(f'3 passthrough after release (stamp and points identical): {c3}')
    finally:
        proc.terminate()
        try:
            proc.wait(5)
        except Exception:
            proc.kill()
        node.destroy_node()
        rclpy.try_shutdown()
    ev = [json.loads(l) for l in open(log) if l.strip()]
    modes = [e.get('mode') for e in ev if e.get('event') == 'lidar_correction']
    c4 = modes[:2] == ['correct', 'pass']
    print(f'4 relay logged the commands {modes}: {c4}')
    ok = ok and c1 and c2 and c3 and c4
    print('ALL PASSED' if ok else 'FAILED', f'(logs in {tmp})')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
