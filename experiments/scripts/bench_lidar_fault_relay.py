#!/usr/bin/env python3
"""Per-message cost of the live LiDAR relay on recorded clouds (2026-11-28).

Reads real pointcloud_raw_ex messages (top/left/right) from nominal bags and
times, per message, exactly what lidar_fault_injector._on_cloud does:
passthrough (bytes handed back untouched) and every fault at full magnitude
(parse CDR -> numpy fault -> rebuild CDR). For comparison it also times the
naive rclpy route (deserialize_message -> numpy -> msg.data = array ->
serialize_message). Budget: 3 sensors x 10 Hz = 30 msg/s, i.e. the relay
must stay well under 33 ms per message on one core, and the concatenate
node waits at most 0.2 s for a late cloud.

The DDS hop itself (receive + publish of ~0.9 MB) is measured separately
by --loopback (an isolated ROS domain, this machine only, no AWSIM /
Autoware): a replay publisher, the real relay node, and a subscriber named
crop_box_filter_self, so the relay's startup self-check is exercised too.

Usage (ROS sourced):
  python3 experiments/scripts/bench_lidar_fault_relay.py                 # per-message timing
  python3 experiments/scripts/bench_lidar_fault_relay.py --loopback      # + end-to-end hop
"""
import argparse
import array
import glob
import json
import os
import subprocess
import sys
import time

import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_DIR = os.path.dirname(os.path.dirname(SCRIPT_DIR))
LIB = os.path.join(REPO_DIR, 'experiments', 'lib')
sys.path[:0] = [LIB]
import lidar_faults as LF  # noqa: E402

OUT = os.path.join(REPO_DIR, 'experiments', 'analysis', 'lidar_relay_benchmark')
FAULT_PARAMS = {
    'decimate': {'frac': 0.05}, 'range': {'max_range_m': 15.0}, 'sector': {'az0_deg': -60, 'az1_deg': 60},
    'noise': {'sigma_m': 0.2}, 'extrinsic': {'dyaw_deg': 2.0, 'dy_m': 0.3}, 'delay': {'delay_s': -0.2},
    'dropout': {},
}


def load_clouds(bag, n_per_sensor, skip_s=60.0):
    import rosbag2_py
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id=''), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    topics = {LF.SENSORS[i]: f'/sensing/lidar/{s}/pointcloud_raw_ex' for i, s in enumerate(LF.SENSORS)}
    r.set_filter(rosbag2_py.StorageFilter(topics=list(topics.values())))
    inv = {v: k for k, v in topics.items()}
    out = {s: [] for s in LF.SENSORS}
    t0 = None
    while r.has_next() and min(len(v) for v in out.values()) < n_per_sensor:
        k, data, ts = r.read_next()
        t0 = ts if t0 is None else t0
        if (ts - t0) * 1e-9 < skip_s or len(out[inv[k]]) >= n_per_sensor:
            continue
        out[inv[k]].append(bytes(data))
    return out


def time_it(fn, msgs, reps=1):
    w, c = [], []
    for _ in range(reps):
        for m in msgs:
            t0, c0 = time.perf_counter(), time.process_time()
            fn(m)
            w.append((time.perf_counter() - t0) * 1e3)
            c.append((time.process_time() - c0) * 1e3)
    w = np.array(w)
    return {'p50_ms': round(float(np.percentile(w, 50)), 3), 'p99_ms': round(float(np.percentile(w, 99)), 3),
            'max_ms': round(float(w.max()), 3), 'mean_ms': round(float(w.mean()), 3),
            'cpu_mean_ms': round(float(np.mean(c)), 3),
            'core_share_at_30Hz': round(float(w.mean()) * 30 / 1000, 4)}


def bench(clouds):
    from rclpy.serialization import deserialize_message, serialize_message
    from sensor_msgs.msg import PointCloud2
    msgs = [m for s in LF.SENSORS for m in clouds[s]]
    pts = [LF.parse_layout(m).width for m in msgs]
    rng = np.random.default_rng(0)
    affine = {s: LF.extrinsic_affine(1.0, FAULT_PARAMS['extrinsic'], *LF.kit_to_sensor_fallback(s)) for s in LF.SENSORS}
    res = {'n_messages': len(msgs), 'points_per_msg_mean': int(np.mean(pts)),
           'bytes_per_msg_mean': int(np.mean([len(m) for m in msgs]))}
    res['passthrough'] = time_it(lambda m: m, msgs, reps=3)
    for f, p in FAULT_PARAMS.items():
        res[f] = time_it(lambda m, f=f, p=p: LF.apply_raw(m, f, 1.0, p, rng, affine['top']), msgs, reps=3)
    res['ramp_k0.5_extrinsic'] = time_it(
        lambda m: LF.apply_raw(m, 'extrinsic', 0.5, FAULT_PARAMS['extrinsic'], rng,
                               LF.extrinsic_affine(0.5, FAULT_PARAMS['extrinsic'], *LF.kit_to_sensor_fallback('top'))),
        msgs)

    def naive(m):   # what a deserializing relay would cost
        msg = deserialize_message(m, PointCloud2)
        p = np.frombuffer(bytes(msg.data), dtype=LF.PT).copy()
        p = p[rng.random(len(p)) < 0.5]
        msg.data = array.array('B', p.tobytes())
        msg.width = len(p)
        msg.row_step = msg.width * 32
        return serialize_message(msg)
    res['naive_rclpy_decimate'] = time_it(naive, msgs[:60])
    return res


def loopback(clouds, seconds=20.0, fault='extrinsic', miswired=False):
    """Real relay node between a replay publisher and a fake consumer, on an
    isolated domain (ROS_DOMAIN_ID 87; the user's cyclonedds.xml binds lo)."""
    env = dict(os.environ, ROS_DOMAIN_ID='87')       # cyclonedds.xml already binds lo only
    log = os.path.join(OUT, 'loopback_relay_log.jsonl')
    params = {'onset_delay_s': 0.0, 'schedule': {'top': {'duration_s': 8.0}, 'left': {'duration_s': 8.0}},
              **FAULT_PARAMS[fault]}
    relay = subprocess.Popen(['python3', os.path.join(LIB, 'lidar_fault_injector.py'), '--lidar-fault', fault,
                              '--lidar-params', json.dumps(params), '--log-file', log, '--min-runway-m', '5'],
                             env=env, stdout=open(os.path.join(OUT, 'loopback_relay.out'), 'w'),
                             stderr=subprocess.STDOUT)
    harness = subprocess.run(['python3', os.path.join(SCRIPT_DIR, 'bench_lidar_fault_relay.py'),
                              '--loopback-harness', '--seconds', str(seconds)]
                             + (['--miswired'] if miswired else []), env=env,
                             capture_output=True, text=True, timeout=seconds + 120)
    relay.send_signal(2)
    try:
        relay.wait(timeout=10)
    except subprocess.TimeoutExpired:
        relay.kill()
    print(harness.stdout[-4000:], harness.stderr[-2000:])
    events = [json.loads(line) for line in open(log)]
    return harness.stdout, events


def loopback_harness(seconds, miswired=False):
    """Child process of --loopback: publish recorded clouds at 10 Hz per
    sensor + a fake GT pose that drives away, subscribe as crop_box_filter_self."""
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import PointCloud2
    from rclpy.serialization import deserialize_message
    import resource
    bag = sorted(glob.glob(os.path.join(REPO_DIR, 'experiments/data/nominal/goal_012/t2_*/rosbag')))[0]
    clouds = load_clouds(bag, 40)
    qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                     history=HistoryPolicy.KEEP_LAST, depth=5)
    rclpy.init()
    pub_node = rclpy.create_node('awsim_replay')
    sub_node = rclpy.create_node('crop_box_filter_self', namespace='/sensing/lidar')
    pubs = {s: pub_node.create_publisher(PointCloud2, f'/sensing/lidar/{s}/pointcloud_raw_ex', qos) for s in LF.SENSORS}
    gt = pub_node.create_publisher(Odometry, '/awsim/ground_truth/localization/kinematic_state', qos)
    sent, lat, widths = {}, {s: [] for s in LF.SENSORS}, {s: [] for s in LF.SENSORS}

    def cb(raw, s):
        L = LF.parse_layout(raw)
        import struct
        sec, nsec = struct.unpack_from('<iI', raw, 4)
        key = (s, sec, nsec)
        t_sent = sent.get(key)
        if t_sent is None:                       # stamp-shifted (delay fault): match by order
            return
        lat[s].append((time.perf_counter() - t_sent) * 1e3)
        widths[s].append(L.width)
    for s in LF.SENSORS:
        # miswired = Autoware launched WITHOUT --lidar-relay: the consumer
        # reads AWSIM's topic directly and the fault would be a silent no-op
        topic = f'/sensing/lidar/{s}/pointcloud_raw_ex' + ('' if miswired else '_faulted')
        sub_node.create_subscription(PointCloud2, topic, lambda raw, s=s: cb(raw, s), qos, raw=True)
    ex = rclpy.executors.MultiThreadedExecutor(num_threads=2)
    ex.add_node(pub_node)
    ex.add_node(sub_node)
    import threading
    threading.Thread(target=ex.spin, daemon=True).start()
    time.sleep(3.0)
    t_start = time.time()
    i = 0
    import struct
    ru0 = resource.getrusage(resource.RUSAGE_CHILDREN)
    while time.time() - t_start < seconds:
        tick = time.time()
        od = Odometry()
        od.header.stamp.sec = int(tick)
        od.pose.pose.position.x = 2.0 * (tick - t_start)       # 2 m/s, runway 5 m clears at ~2.5 s
        gt.publish(od)
        for s in LF.SENSORS:
            m = bytearray(clouds[s][i % len(clouds[s])])
            struct.pack_into('<iI', m, 4, int(tick), i)          # unique stamp per message
            sent[(s, int(tick), i)] = time.perf_counter()
            pubs[s].publish(bytes(m))
        i += 1
        time.sleep(max(0.0, 0.1 - (time.time() - tick)))
    time.sleep(1.0)
    n_sent = i
    print(json.dumps({'sent_per_sensor': n_sent,
                      'received': {s: len(v) for s, v in lat.items()},
                      'latency_ms': {s: {'p50': round(float(np.percentile(v, 50)), 2),
                                         'p99': round(float(np.percentile(v, 99)), 2),
                                         'max': round(float(np.max(v)), 2)} for s, v in lat.items() if v},
                      'width_min_max': {s: [int(min(v)), int(max(v))] for s, v in widths.items() if v}}))
    rclpy.shutdown()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--n', type=int, default=100, help='messages per sensor per bag')
    ap.add_argument('--loopback', action='store_true')
    ap.add_argument('--loopback-harness', action='store_true', help=argparse.SUPPRESS)
    ap.add_argument('--seconds', type=float, default=20.0)
    ap.add_argument('--loopback-fault', default='extrinsic', choices=list(FAULT_PARAMS))
    ap.add_argument('--miswired', action='store_true', help='loopback: consumer on the raw topic (negative test)')
    a = ap.parse_args()
    if a.loopback_harness:
        return loopback_harness(a.seconds, a.miswired)
    os.makedirs(OUT, exist_ok=True)
    bags = [sorted(glob.glob(os.path.join(REPO_DIR, f'experiments/data/nominal/{g}/{t}_*/rosbag')))[0]
            for g, t in (('goal_007', 't1'), ('goal_012', 't2'))]     # 2026-11-21 and 2026-11-22
    report = {}
    for bag in bags:
        clouds = load_clouds(bag, a.n)
        name = os.path.relpath(os.path.dirname(bag), os.path.join(REPO_DIR, 'experiments/data'))
        report[name] = bench(clouds)
        del clouds
        print(f'\n== {name}: {report[name]["n_messages"]} msgs, {report[name]["points_per_msg_mean"]} pts, '
              f'{report[name]["bytes_per_msg_mean"] / 1e6:.2f} MB each')
        for k, v in report[name].items():
            if isinstance(v, dict):
                print(f'  {k:<24} p50 {v["p50_ms"]:7.3f}  p99 {v["p99_ms"]:7.3f}  max {v["max_ms"]:7.3f} ms   '
                      f'core share at 30 Hz {100 * v["core_share_at_30Hz"]:5.1f} %')
    if a.loopback:
        stdout, events = loopback(None, a.seconds, a.loopback_fault, a.miswired)
        report[f'loopback_{a.loopback_fault}' + ('_miswired' if a.miswired else '')] = {'harness': stdout.strip().splitlines()[-1] if stdout.strip() else None,
                              'selfchecks': [{k: e[k] for k in ('reason', 'ok')} for e in events
                                             if e['event'] == 'lidar_selfcheck'],
                              'events': [e['event'] for e in events],
                              'shutdown': next((e for e in events if e['event'] == 'lidar_shutdown'), None)}
    with open(os.path.join(OUT, 'benchmark.json'), 'w') as f:
        json.dump(report, f, indent=1)
    print(f'\nWrote {os.path.join(OUT, "benchmark.json")}')


if __name__ == '__main__':
    main()
