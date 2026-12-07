#!/usr/bin/env python3
"""Offline LiDAR fault injection into recorded nominal bags (2026-11-26).

A PEEK, not a result: the vehicle in the source bag drove nominally, so a
replay shows what Autoware's localization would have believed under the
fault (estimation / detection), never the real consequence of acting on it.
Use it to choose fault models, magnitudes and onsets for the live AWSIM
campaigns, where the consequence is real.

Faults act on the three raw per-sensor clouds (`/sensing/lidar/{top,left,
right}/pointcloud_raw_ex`, recorded by the `lidar_raw` profile on the
2026-11-21/22 nominal set), inside [onset, onset + duration] s from the bag
start, so they reach NDT through Autoware's own preprocessing chain:
  dropout     sensor publishes nothing (cable / driver loss)
  decimate    keep a fraction of points (`--frac`; degradation, rain)
  range       drop points beyond `--max-range` m (fog, dirty window)
  sector      drop points with azimuth in [`--az0`, `--az1`] deg (occlusion)
  noise       Gaussian range noise `--sigma` m along each ray
  extrinsic   rigid miscalibration of one sensor: `--dx --dy` m, `--dyaw`
              deg, applied in the sensor frame (a confidently wrong reference
              if the sensor dominates the match)
  delay       header stamp shifted by `--delay` s (time-sync fault)
Ramps: `--ramp S` grows the magnitude linearly over the first S seconds
(slow-drift variant).

Output bag = the source bag minus everything Autoware regenerates on replay
(scope 'localization': /localization/*, /sensing/lidar/concatenated/*,
/diagnostics, the map->base_link /tf; perception, planning and truth are
kept as recorded, so perception is NOT faulted, by design). The fault spec
goes in <out>/fault_spec.json. Replay with
experiments/scripts/lidar_fault_replay.sh (you run it; it launches Autoware's
logging simulator, localization only).

Usage (ROS + Autoware sourced, then the venv):
  python3 experiments/scripts/lidar_fault_offline.py --src <nominal trial dir> \
      --fault extrinsic --sensors top --dyaw 2 --onset 40 --duration 60 \
      --out experiments/data_offline/lidar_extrinsic_top_dyaw2/<goal>/<trial>
  python3 experiments/scripts/lidar_fault_offline.py --list   # nominal trials with raw clouds
"""
import argparse
import json
import math
import os
import shutil
import sys

import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_DIR = os.path.dirname(os.path.dirname(SCRIPT_DIR))
sys.path[:0] = [REPO_DIR, SCRIPT_DIR, os.path.join(REPO_DIR, 'experiments', 'lib')]

RAW = {s: f'/sensing/lidar/{s}/pointcloud_raw_ex' for s in ('top', 'left', 'right')}
DROP_PREFIX = ('/localization/', '/sensing/lidar/concatenated/', '/diagnostics')
FAULTS = ('dropout', 'decimate', 'range', 'sector', 'noise', 'extrinsic', 'delay')
# pointcloud_raw_ex layout (AWSIM, 32 bytes): x y z f4, intensity u1, return_type u1,
# channel u2, azimuth elevation distance f4, time_stamp u4
PT = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('intensity', 'u1'), ('return_type', 'u1'),
               ('channel', '<u2'), ('azimuth', '<f4'), ('elevation', '<f4'), ('distance', '<f4'),
               ('time_stamp', '<u4')])


def list_sources():
    from trials import trial_dirs
    import yaml
    out = []
    for run in trial_dirs('nominal'):
        meta = os.path.join(run, 'rosbag', 'metadata.yaml')
        if not os.path.exists(meta):
            continue
        m = yaml.safe_load(open(meta))['rosbag2_bagfile_information']
        topics = {t['topic_metadata']['name'] for t in m['topics_with_message_count']}
        if all(t in topics for t in RAW.values()):
            out.append((run, m['duration']['nanoseconds'] * 1e-9))
    return out


def magnitude(t_rel, a):
    """0 outside the fault, ramp from 0 to 1 over a.ramp s, else 1."""
    if t_rel < a.onset or t_rel > a.onset + a.duration:
        return 0.0
    if a.ramp > 0:
        return min(1.0, (t_rel - a.onset) / a.ramp)
    return 1.0


def corrupt(msg, k, a, rng):
    """Apply the fault at magnitude k in (0, 1] to one PointCloud2 (in place).
    Returns None to drop the message."""
    if a.fault == 'dropout':
        return None
    if a.fault == 'delay':
        ns = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec + int(k * a.delay * 1e9)
        msg.header.stamp.sec, msg.header.stamp.nanosec = ns // 10**9, ns % 10**9
        return msg
    assert msg.point_step == PT.itemsize, msg.point_step
    p = np.frombuffer(bytes(msg.data), dtype=PT).copy()
    keep = np.ones(len(p), bool)
    if a.fault == 'decimate':
        keep = rng.random(len(p)) < 1.0 - k * (1.0 - a.frac)
    elif a.fault == 'range':
        rmax = np.inf if k <= 0 else a.max_range / k
        keep = np.sqrt(p['x'] ** 2 + p['y'] ** 2 + p['z'] ** 2) <= rmax
    elif a.fault == 'sector':
        az = np.degrees(np.arctan2(p['y'], p['x'])) % 360
        lo, hi = a.az0 % 360, a.az1 % 360
        inside = (az >= lo) & (az <= hi) if lo <= hi else (az >= lo) | (az <= hi)
        keep = ~inside
    elif a.fault == 'noise':
        r = np.sqrt(p['x'] ** 2 + p['y'] ** 2 + p['z'] ** 2) + 1e-9
        dr = rng.normal(0, k * a.sigma, len(p))
        for c in ('x', 'y', 'z'):
            p[c] = p[c] * (1 + dr / r)
        p['distance'] = p['distance'] + dr
    elif a.fault == 'extrinsic':
        th = math.radians(k * a.dyaw)
        c, s = math.cos(th), math.sin(th)
        x, y = p['x'].astype(np.float64), p['y'].astype(np.float64)
        p['x'] = c * x - s * y + k * a.dx
        p['y'] = s * x + c * y + k * a.dy
    p = p[keep]
    msg.data = p.tobytes()
    msg.width, msg.height = len(p), 1
    msg.row_step = msg.width * msg.point_step
    return msg


def is_localization_tf(msg):
    return any(tr.header.frame_id == 'map' and tr.child_frame_id == 'base_link' for tr in msg.transforms)


def inject(a):
    import rosbag2_py
    from rclpy.serialization import deserialize_message, serialize_message
    from rosidl_runtime_py.utilities import get_message
    src = os.path.join(a.src, 'rosbag')
    if os.path.exists(a.out):
        if not a.overwrite:
            sys.exit(f'{a.out} exists (use --overwrite)')
        shutil.rmtree(a.out)
    os.makedirs(a.out)
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=src, storage_id=''), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    missing = [RAW[s] for s in a.sensors if RAW[s] not in types]
    if missing:
        sys.exit(f'{src}: raw clouds not recorded: {missing}')
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=os.path.join(a.out, 'rosbag'), storage_id='mcap'),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    kept = [t for t in types if not t.startswith(DROP_PREFIX)]
    for i, t in enumerate(r.get_all_topics_and_types()):
        if t.name in kept:
            w.create_topic(rosbag2_py.TopicMetadata(name=t.name, type=t.type, serialization_format='cdr',
                                                    offered_qos_profiles=t.offered_qos_profiles))
    targets = {RAW[s] for s in a.sensors}
    PC = get_message('sensor_msgs/msg/PointCloud2')
    TF = get_message('tf2_msgs/msg/TFMessage')
    rng = np.random.default_rng(a.seed)
    t_start = None
    stats = {'faulted_msgs': 0, 'dropped_msgs': 0, 'points_in': 0, 'points_out': 0, 'tf_dropped': 0}
    while r.has_next():
        k, data, ts = r.read_next()
        t_start = ts if t_start is None else t_start
        if k not in kept:
            continue
        if k == '/tf':
            m = deserialize_message(data, TF)
            if is_localization_tf(m):
                m.transforms = [tr for tr in m.transforms
                                if not (tr.header.frame_id == 'map' and tr.child_frame_id == 'base_link')]
                stats['tf_dropped'] += 1
                if not m.transforms:
                    continue
                data = serialize_message(m)
        elif k in targets:
            mag = magnitude((ts - t_start) * 1e-9, a)
            if mag > 0:
                m = deserialize_message(data, PC)
                n0 = m.width * m.height
                m = corrupt(m, mag, a, rng)
                stats['faulted_msgs'] += 1
                stats['points_in'] += n0
                if m is None:
                    stats['dropped_msgs'] += 1
                    continue
                stats['points_out'] += m.width
                data = serialize_message(m)
        w.write(k, data, ts)
    del w
    spec = {k: v for k, v in vars(a).items() if k not in ('list', 'overwrite')}
    spec.update({'source_trial': os.path.relpath(a.src, REPO_DIR), 'stats': stats,
                 'note': 'offline replay: estimation/detection only, no real consequence'})
    with open(os.path.join(a.out, 'fault_spec.json'), 'w') as f:
        json.dump(spec, f, indent=2)
    print(json.dumps(stats))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--list', action='store_true')
    ap.add_argument('--src')
    ap.add_argument('--out')
    ap.add_argument('--overwrite', action='store_true')
    ap.add_argument('--fault', choices=FAULTS)
    ap.add_argument('--sensors', nargs='+', choices=list(RAW), default=['top'])
    ap.add_argument('--onset', type=float, default=40.0, help='s from bag start')
    ap.add_argument('--duration', type=float, default=60.0)
    ap.add_argument('--ramp', type=float, default=0.0)
    ap.add_argument('--frac', type=float, default=0.2, help='decimate: fraction of points kept at full magnitude')
    ap.add_argument('--max-range', type=float, default=15.0)
    ap.add_argument('--az0', type=float, default=-60.0)
    ap.add_argument('--az1', type=float, default=60.0)
    ap.add_argument('--sigma', type=float, default=0.1)
    ap.add_argument('--dx', type=float, default=0.0)
    ap.add_argument('--dy', type=float, default=0.0)
    ap.add_argument('--dyaw', type=float, default=0.0, help='deg')
    ap.add_argument('--delay', type=float, default=0.2)
    ap.add_argument('--seed', type=int, default=20261126)
    a = ap.parse_args()
    if a.list:
        for run, dur in list_sources():
            print(f'{dur:7.1f} s  {os.path.relpath(run, REPO_DIR)}')
        return
    if not (a.src and a.out and a.fault):
        ap.error('--src, --out and --fault are required (or --list)')
    inject(a)


if __name__ == '__main__':
    main()
