#!/usr/bin/env python3
"""Did the faulted LiDAR clouds actually reach Autoware? (2026-11-28)

The live counterpart of verify_imu_zone_arming.py, for lidar_fault_injector.py.
`fault_log.jsonl` only proves the relay ran (CLAUDE.md: "Fault-injection
topic wiring can silently no-op"); this checks the effect in what Autoware
itself produced from the clouds, recorded in the base profile:

  /sensing/lidar/concatenated/pointcloud_info   per sensor, per frame: status,
                                                segment length, source stamp
  /sensing/lidar/concatenated/pointcloud        the merged cloud (base_link),
                                                segments by idx_begin/length
  /awsim/ground_truth/...kinematic_state        true pose, to place the cloud
  /tf_static + the map point cloud              sensor origins / reference

For every faulted sensor it compares the full-magnitude part of the fault
window with the 30 s before onset, and checks the fault's own signature:

  dropout    sensor missing (status != OK or 0 points) in >= 80 % of frames
  decimate   segment size drops to <= 1 - 0.5 (1 - frac) of baseline
  range      99.5th-percentile range from that sensor <= max_range + 1 m
  sector     share of points inside the sector (sensor frame) <= 20 % of baseline
  noise      local surface thickness (PCA of 40-NN within the scan, points
             within 25 m) grows by >= 0.15 sigma (below sigma 0.1
             this can sit under the map's own residual floor: WEAK, not FAIL)
  extrinsic  trimmed 2-D ICP of the segment against the map (at the true
             pose) recovers the injected yaw within max(0.3 deg, 30 %), and
             the translation within max(0.15 m, 30 %); right direction and >=
             half the size but outside that = WEAK (side sensors see few
             vertical structures)
  delay      source stamp minus bag receive time shifts by delay_s +- 0.03 s

Unfaulted sensors are checked as controls (segment size within 15 % of
baseline), which catches a fault applied to the wrong sensor. The relay's own
log must show a passing self-check at onset and no lidar_wiring_error.

Usage (ROS sourced):
  python3 experiments/scripts/verify_lidar_fault_delivery.py --campaign lidar_extr_yaw_all_2
  python3 experiments/scripts/verify_lidar_fault_delivery.py --trial <trial dir>
  python3 experiments/scripts/verify_lidar_fault_delivery.py --self-test <nominal trial dir>
      (no live data needed: injects each fault in memory into a nominal
       trial's recorded concatenated clouds and checks every signature is
       detected, and that a claimed-but-absent fault is reported NOT visible)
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
import lidar_faults as LF  # noqa: E402

DATA_DIR = os.path.join(REPO_DIR, 'experiments', 'data')
MAP_PCD = os.path.join(os.path.dirname(REPO_DIR), 'Map', 'nishishinjuku_autoware_map', 'pointcloud_map.pcd')
INFO = '/sensing/lidar/concatenated/pointcloud_info'
CLOUD = '/sensing/lidar/concatenated/pointcloud'
GT = '/awsim/ground_truth/localization/kinematic_state'
BASE_TO_KIT_FALLBACK = ((0.9, 0.0, 2.0), (-0.06, 0.86, -2.09))
BASELINE_S = 30.0
GEOM_FRAMES = 8          # concatenated clouds deserialized per window for geometry checks


# ── loading ──────────────────────────────────────────────────────────────────

def sensor_of(topic):
    for s in LF.SENSORS:
        if f'/{s}/' in topic:
            return s
    return None


def base_to_sensor(tf_static):
    """{sensor: (R, t)}: base_link <- velodyne_<s>_base_link."""
    R_bk = LF.rpy_matrix(*[math.radians(a) for a in BASE_TO_KIT_FALLBACK[1]])
    t_bk = np.array(BASE_TO_KIT_FALLBACK[0])
    kit = {s: LF.kit_to_sensor_fallback(s) for s in LF.SENSORS}
    for tr in tf_static:
        q, p = tr.transform.rotation, tr.transform.translation
        R, t = LF.quat_matrix(q.x, q.y, q.z, q.w), np.array([p.x, p.y, p.z])
        if tr.header.frame_id == 'base_link' and tr.child_frame_id == 'sensor_kit_base_link':
            R_bk, t_bk = R, t
        for s in LF.SENSORS:
            if tr.header.frame_id == 'sensor_kit_base_link' and tr.child_frame_id == f'velodyne_{s}_base_link':
                kit[s] = (R, t)
    return {s: (R_bk @ kit[s][0], R_bk @ kit[s][1] + t_bk) for s in LF.SENSORS}, (R_bk, t_bk)


def load_bag(bag, windows):
    """frames: [{t (recv, s), stamp, src: {s: (status, idx, len, stamp)}}], geometry
    clouds for GEOM_FRAMES evenly spaced frames inside each window, GT, tf."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from autoware_sensing_msgs.msg import ConcatenatedPointCloudInfo
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import PointCloud2
    from tf2_msgs.msg import TFMessage
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id=''), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=[INFO, CLOUD, GT, '/tf_static']))
    frames, clouds, gts, tfs = [], {}, [], []
    want = {}
    for name, (a, b) in windows.items():
        for t in np.linspace(a, b, GEOM_FRAMES + 2)[1:-1]:
            want[round(float(t), 3)] = name
    want_t = np.array(sorted(want))
    taken = set()
    while r.has_next():
        k, data, ts = r.read_next()
        t = ts * 1e-9
        if k == INFO:
            m = deserialize_message(data, ConcatenatedPointCloudInfo)
            src = {}
            for si in m.source_info:
                s = sensor_of(si.topic)
                if s:
                    src[s] = (si.status, si.idx_begin, si.length, si.header.stamp.sec + si.header.stamp.nanosec * 1e-9)
            frames.append({'t': t, 'stamp': m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, 'src': src})
        elif k == CLOUD:
            if not len(want_t):
                continue
            j = int(np.argmin(np.abs(want_t - t)))
            if abs(want_t[j] - t) < 0.06 and j not in taken:
                taken.add(j)
                m = deserialize_message(data, PointCloud2)
                dt = np.dtype({'names': ['x', 'y', 'z'], 'formats': ['<f4'] * 3, 'offsets': [0, 4, 8],
                               'itemsize': m.point_step})
                P = np.frombuffer(bytes(m.data), dtype=dt)
                clouds[m.header.stamp.sec + m.header.stamp.nanosec * 1e-9] = (
                    want[want_t[j]], t, np.stack([P['x'], P['y'], P['z']], 1).astype(np.float64))
        elif k == GT:
            m = deserialize_message(data, Odometry)
            q = m.pose.pose.orientation
            gts.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x,
                        m.pose.pose.position.y, m.pose.pose.position.z,
                        math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))))
        else:
            tfs += list(deserialize_message(data, TFMessage).transforms)
    # attach the info of each geometry cloud
    by_stamp = {round(f['stamp'], 4): f for f in frames}
    geo = []
    for st, (name, t, xyz) in sorted(clouds.items()):
        f = by_stamp.get(round(st, 4))
        if f is not None:
            geo.append({'window': name, 't': t, 'stamp': st, 'xyz': xyz, 'src': f['src']})
    g = np.array(gts)
    g[:, 4] = np.unwrap(g[:, 4])
    return frames, geo, g, tfs


_MAP = None


def map_tree(gt):
    from scipy.spatial import cKDTree
    global _MAP
    if _MAP is None:
        raw = open(MAP_PCD, 'rb').read()
        i = raw.index(b'DATA binary\n') + 12
        n = int(raw[:i].split(b'POINTS ')[1].split(b'\n')[0])
        dt = np.dtype([('i', '<f4'), ('_a', 'u1', 12), ('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('_b', 'u1', 4)])
        M = np.frombuffer(raw, dtype=dt, offset=i, count=n)
        _MAP = np.stack([M['x'], M['y'], M['z']], 1).astype(np.float64)
        del raw
    lo, hi = gt[:, 1:3].min(0) - 150, gt[:, 1:3].max(0) + 150
    sel = (_MAP[:, 0] > lo[0]) & (_MAP[:, 0] < hi[0]) & (_MAP[:, 1] > lo[1]) & (_MAP[:, 1] < hi[1])
    return cKDTree(_MAP[sel])


# ── metrics ──────────────────────────────────────────────────────────────────

def gt_pose(gt, stamp):
    return [np.interp(stamp, gt[:, 0], gt[:, k]) for k in (1, 2, 3, 4)]


def icp2d(xyz_base, pose, tree, iters=40):
    """Trimmed point-to-point ICP in the vehicle frame: the (dyaw deg, dx, dy)
    that best aligns the (above-ground) segment with the map at the true
    pose, and the trimmed residual RMS (m)."""
    x0, y0, z0, yaw = pose
    P = xyz_base[(xyz_base[:, 2] > 0.4) & (xyz_base[:, 2] < 12.0)]
    if len(P) > 6000:
        P = P[np.random.default_rng(0).choice(len(P), 6000, replace=False)]
    if len(P) < 200:
        return None
    th, tx, ty = 0.0, 0.0, 0.0
    c, s = math.cos(yaw), math.sin(yaw)
    for _ in range(iters):
        ct, st = math.cos(th), math.sin(th)
        Q = np.stack([ct * P[:, 0] - st * P[:, 1] + tx, st * P[:, 0] + ct * P[:, 1] + ty, P[:, 2]], 1)
        W = np.stack([c * Q[:, 0] - s * Q[:, 1] + x0, s * Q[:, 0] + c * Q[:, 1] + y0, Q[:, 2] + z0], 1)
        d, j = tree.query(W, distance_upper_bound=3.0)
        ok = np.isfinite(d)
        if ok.sum() < 100:
            return None
        keep = ok & (d <= np.percentile(d[ok], 70))
        if abs(th) < 1e-9 and tx == 0.0:
            d_first = d[ok]
        tgt = tree.data[j[keep]]
        # target back into the vehicle frame
        tv = np.stack([c * (tgt[:, 0] - x0) + s * (tgt[:, 1] - y0), -s * (tgt[:, 0] - x0) + c * (tgt[:, 1] - y0)], 1)
        src = Q[keep, :2]
        ms, mt = src.mean(0), tv.mean(0)
        H = (src - ms).T @ (tv - mt)
        dth = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
        cd, sd = math.cos(dth), math.sin(dth)
        R = np.array([[cd, -sd], [sd, cd]])
        dt = mt - R @ ms
        # compose: new = R (old) + dt
        th += dth
        tx, ty = R @ np.array([tx, ty]) + dt
    rms = float(np.sqrt(np.mean(d[keep] ** 2)))
    # the transform that maps the faulted segment onto the map is the inverse
    # of the injected error: report the error itself. p90: untrimmed 90th
    # percentile of the residual at the true pose (before alignment), the
    # noise statistic (trimming would hide noise).
    return {'dyaw_deg': -math.degrees(th), 'dx': -tx, 'dy': -ty, 'rms': rms,
            'p90': float(np.percentile(d_first, 90))}


def roughness_near(xyz_base, max_r=25.0, k=40):
    """Median local surface thickness (m): sqrt of the smallest eigenvalue of
    the covariance of each point's k (40, enough to span several rings;
    10 neighbours lie on one scan line and read 0) nearest neighbours,
    for points within max_r of base_link. Roads and walls are locally
    planar, so this sits at a few cm nominally and grows directly with range
    noise; it needs no map and barely depends on the scene."""
    from scipy.spatial import cKDTree
    P = xyz_base[np.linalg.norm(xyz_base[:, :2], axis=1) <= max_r]
    if len(P) < 500:
        return None
    tree = cKDTree(P)
    Q = P[np.random.default_rng(2).choice(len(P), min(3000, len(P)), replace=False)]
    _, j = tree.query(Q, k=k)
    N = P[j]                                     # (n, k, 3)
    N = N - N.mean(1, keepdims=True)
    C = np.einsum('nki,nkj->nij', N, N) / k
    ev = np.linalg.eigvalsh(C)[:, 0]
    return float(np.median(np.sqrt(np.maximum(ev, 0))))


def window_metrics(frames, geo, gt, tree, sensor, win, origins):
    """Metrics of one sensor's segment (or, with sensor a list, the union of
    those sensors' segments: geometry only) over a time window."""
    sensors = sensor if isinstance(sensor, list) else [sensor]
    sensor = sensors[0]
    a, b = win
    F = [f for f in frames if a <= f['t'] <= b]
    st = [f['src'].get(sensor) for f in F]
    n = len(F)
    missing = sum(1 for x in st if x is None or x[0] != 0 or x[2] == 0)
    lens = [x[2] for x in st if x is not None and x[0] == 0 and x[2] > 0]
    offs = [x[3] - f['t'] for x, f in zip(st, F) if x is not None and x[0] == 0]
    out = {'frames': n, 'missing_frac': missing / n if n else float('nan'),
           'median_len': float(np.median(lens)) if lens else 0.0,
           'stamp_minus_recv_s': float(np.median(offs)) if offs else float('nan')}
    R, t = origins[sensor]
    rng99, sect, icps, rough = [], [], [], []
    for g in geo:
        if not (a <= g['t'] <= b) or any(x not in g['src'] for x in sensors):
            continue
        segs = [g['xyz'][g['src'][x][1]:g['src'][x][1] + g['src'][x][2]] for x in sensors
                if g['src'][x][0] == 0 and g['src'][x][2] > 0]
        if not segs:
            continue
        sstamp = g['src'][sensor][3]
        seg = np.concatenate(segs)
        local = (seg - t) @ R            # base_link -> sensor frame
        r = np.linalg.norm(local, axis=1)
        rng99.append(float(np.percentile(r, 99.5)))
        az = np.degrees(np.arctan2(local[:, 1], local[:, 0])) % 360
        sect.append(az)
        if tree is not None:
            res = icp2d(seg, gt_pose(gt, sstamp), tree)
            if res:
                icps.append(res)
        rg = roughness_near(seg)
        if rg is not None:
            rough.append(rg)
    out['range_p995_m'] = float(np.median(rng99)) if rng99 else float('nan')
    out['_az'] = np.concatenate(sect) if sect else np.zeros(0)
    if icps:
        out['icp'] = {k: float(np.median([x[k] for x in icps])) for k in icps[0]}
    out['roughness'] = float(np.median(rough)) if rough else float('nan')
    return out


def judge(fault, p, base, win, k_full=1.0):
    """(verdict, detail) for one faulted sensor. verdict in PASS / FAIL / WEAK."""
    if fault == 'dropout':
        mf = win['missing_frac']
        if win['frames'] == 0 and base['frames'] > 0:
            # every sensor silent: the concatenator publishes no merged cloud at all (2026-11-29)
            return 'PASS', f"no merged cloud published in the window (baseline {base['frames']} frames)"
        ok = mf >= 0.8
        return ('PASS' if ok else 'FAIL'), f"missing in {100 * mf:.0f}% of frames (baseline {100 * base['missing_frac']:.0f}%)"
    if fault == 'decimate':
        expect = 1 - k_full * (1 - p.get('frac', 0.2))
        ratio = win['median_len'] / max(base['median_len'], 1)
        ok = ratio <= 1 - 0.5 * (1 - expect)
        return ('PASS' if ok else ('WEAK' if expect > 0.8 else 'FAIL')), f'segment size x{ratio:.3f} (kept fraction {expect:.2f})'
    if fault == 'range':
        lim = p.get('max_range_m', 15.0) / k_full
        ok = win['range_p995_m'] <= lim + 1.0 and base['range_p995_m'] > lim + 1.0
        if base['range_p995_m'] <= lim + 1.0:
            return 'WEAK', f"baseline p99.5 range {base['range_p995_m']:.1f} m already <= {lim:.0f} m"
        return ('PASS' if ok else 'FAIL'), f"p99.5 range {win['range_p995_m']:.1f} m (baseline {base['range_p995_m']:.1f}, cut {lim:.0f})"
    if fault == 'sector':
        lo, hi = p.get('az0_deg', -60.0) % 360, p.get('az1_deg', 60.0) % 360

        def share(az):
            if not len(az):
                return float('nan')
            inside = (az >= lo) & (az <= hi) if lo <= hi else (az >= lo) | (az <= hi)
            return float(inside.mean())
        sb, sw = share(base['_az']), share(win['_az'])
        ok = sw <= 0.2 * sb if sb > 0.02 else False
        return ('PASS' if ok else 'FAIL'), f'share in sector {100 * sw:.1f}% (baseline {100 * sb:.1f}%)'
    if fault == 'noise':
        sig = p.get('sigma_m', 0.1) * k_full
        if not (math.isfinite(base['roughness']) and math.isfinite(win['roughness'])):
            return 'FAIL', 'no surface-thickness estimate (too few near points)'
        d = win['roughness'] - base['roughness']
        ok = d >= 0.15 * sig
        return ('PASS' if ok else ('WEAK' if sig < 0.1 else 'FAIL')), \
            f"surface thickness {win['roughness']:.3f} m (baseline {base['roughness']:.3f}, sigma {sig:.2f})"
    if fault == 'extrinsic':
        if 'icp' not in base or 'icp' not in win:
            return 'FAIL', 'no ICP estimate (too few points / map missing)'
        dy_est = win['icp']['dyaw_deg'] - base['icp']['dyaw_deg']
        dx_est = win['icp']['dx'] - base['icp']['dx']
        dyy_est = win['icp']['dy'] - base['icp']['dy']
        yaw = p.get('dyaw_deg', 0.0) * k_full
        tx, ty = p.get('dx_m', 0.0) * k_full, p.get('dy_m', 0.0) * k_full
        ok_yaw = abs(dy_est - yaw) <= max(0.3, 0.3 * abs(yaw))
        # a large yaw biases the trimmed 2-D ICP's translation too (5 deg screen trial:
        # 0.24 m with none injected), so the translation tolerance grows 0.05 m per
        # degree of injected yaw (post hoc, 2026-11-29; NDT's own error confirmed 5.0 deg)
        ok_t = math.hypot(dx_est - tx, dyy_est - ty) <= max(0.15, 0.3 * math.hypot(tx, ty), 0.05 * abs(yaw))
        # visible but imprecise (side sensors see few vertical structures):
        # right direction and >= half the injected size
        seen_yaw = abs(yaw) > 0.2 and dy_est * yaw > 0 and abs(dy_est) >= 0.5 * abs(yaw)
        seen_t = math.hypot(tx, ty) > 0.1 and (dx_est * tx + dyy_est * ty) >= 0.5 * (tx * tx + ty * ty)
        verdict = 'PASS' if ok_yaw and ok_t else ('WEAK' if seen_yaw or seen_t else 'FAIL')
        return verdict, \
            f'ICP vs map: dyaw {dy_est:+.2f} deg (injected {yaw:+.2f}), dxy ({dx_est:+.2f}, {dyy_est:+.2f}) m (injected ({tx:+.2f}, {ty:+.2f}))'
    if fault == 'delay':
        if win['frames'] and win['missing_frac'] >= 0.8 and base['missing_frac'] < 0.2:
            # one sensor late beyond the concatenator's sync window: it is excluded
            # from the merged cloud, so the delay acts as a dropout (2026-11-29 screen)
            return 'PASS', (f"excluded from the merged cloud in {100 * win['missing_frac']:.0f}% of frames "
                            f"(late beyond the sync window: acts as dropout)")
        sh = win['stamp_minus_recv_s'] - base['stamp_minus_recv_s']
        d = p.get('delay_s', 0.2) * k_full
        ok = abs(sh - d) <= 0.03
        return ('PASS' if ok else 'FAIL'), f'source stamp shift {sh:+.3f} s (injected {d:+.3f})'
    return 'FAIL', f'unknown fault {fault}'


def evaluate(fault, p, sched, on_t, off_t, frames, geo, gt, tree, origins):
    """Results per sensor. sched: {sensor: {start_s, duration_s, ramp_s}};
    off_t: {sensor: wall time the relay logged lidar_fault_off} (optional)."""
    base = (on_t - BASELINE_S, on_t - 2.0)
    res = {}
    for s in LF.SENSORS:
        bm = window_metrics(frames, geo, gt, tree if s in sched and fault in ('noise', 'extrinsic') else None, s, base, origins)
        if s in sched:
            sc = sched[s]
            a = on_t + sc['start_s'] + sc['ramp_s'] + 1.0
            b = off_t.get(s, on_t + sc['start_s'] + (sc['duration_s'] if sc['duration_s'] > 0 else 1e9)) - 0.5
            wm = window_metrics(frames, geo, gt, tree if fault in ('noise', 'extrinsic') else None, s, (a, b), origins)
            v, detail = judge(fault, p, bm, wm)
            res[s] = {'faulted': True, 'verdict': v, 'detail': detail, 'window_s': [round(a - on_t, 1), round(b - on_t, 1)]}
        else:
            a = on_t + 1.0
            b = on_t + max([sc['start_s'] + sc['duration_s'] for sc in sched.values()] + [10.0])
            wm = window_metrics(frames, geo, gt, None, s, (a, b), origins)
            ratio = wm['median_len'] / max(bm['median_len'], 1)
            ok = 0.85 <= ratio <= 1.15 and wm['missing_frac'] < 0.2
            res[s] = {'faulted': False, 'verdict': 'PASS' if ok else 'FAIL',
                      'detail': f"control: segment size x{ratio:.2f}, missing {100 * wm['missing_frac']:.0f}%"}
    # Several sensors with a geometric fault: also judge the union of their
    # segments (better conditioned than one side sensor alone). A side sensor
    # that fails alone while the union passes is reported WEAK, not FAIL.
    multi = [x for x in LF.SENSORS if x in sched]
    if fault in ('noise', 'extrinsic') and len(multi) > 1:
        sc = sched[multi[0]]
        a = on_t + sc['start_s'] + sc['ramp_s'] + 1.0
        b = min(off_t.get(x, on_t + sched[x]['start_s'] + (sched[x]['duration_s'] or 1e9)) for x in multi) - 0.5
        bm = window_metrics(frames, geo, gt, tree, multi, base, origins)
        wm = window_metrics(frames, geo, gt, tree, multi, (a, b), origins)
        v, detail = judge(fault, p, bm, wm)
        res['union'] = {'faulted': True, 'verdict': v, 'detail': detail}
        if v == 'PASS':
            for x in multi:
                if res[x]['verdict'] == 'FAIL':
                    res[x]['verdict'] = 'WEAK'
                    res[x]['detail'] += ' (alone; union PASS)'
    return res


# ── trials ───────────────────────────────────────────────────────────────────

def read_log(path):
    ev = []
    for line in open(path):
        try:
            ev.append(json.loads(line))
        except json.JSONDecodeError:
            pass
    return ev


def schedule_from(params):
    sched = params.get('schedule') or {s: {} for s in params.get('sensors', ['top'])}
    return {s: {'start_s': float(v.get('start_s', 0.0)),
                'duration_s': float(v.get('duration_s', params.get('duration_s', 60.0))),
                'ramp_s': float(v.get('ramp_s', params.get('ramp_s', 0.0)))} for s, v in sched.items()}


def verify_trial(trial):
    ev = read_log(os.path.join(trial, 'fault_log.jsonl'))
    start = next((e for e in ev if e['event'] == 'lidar_startup'), None)
    on = next((e for e in ev if e['event'] == 'lidar_fault_on'), None)
    if start is None or not start.get('lidar_fault'):
        return {'trial': trial, 'error': 'no lidar fault configured in fault_log.jsonl'}
    if on is None:
        return {'trial': trial, 'error': 'lidar fault never armed (no lidar_fault_on)'}
    fault, p = start['lidar_fault'], start['lidar_params']
    sched = schedule_from(p)
    off = {e['sensor']: e['wall_time'] for e in ev if e['event'] == 'lidar_fault_off'}
    wiring = [e for e in ev if e['event'] == 'lidar_wiring_error']
    onset_check = next((e for e in ev if e['event'] == 'lidar_selfcheck' and e.get('reason') == 'fault_onset'), None)
    on_t = on['wall_time']
    end = max(list(off.values()) + [on_t + 70])
    windows = {'base': (on_t - BASELINE_S, on_t - 2.0), 'fault': (on_t + 1.0, end)}
    frames, geo, gt, tfs = load_bag(os.path.join(trial, 'rosbag'), windows)
    origins, _ = base_to_sensor(tfs)
    tree = map_tree(gt) if fault in ('noise', 'extrinsic') else None
    res = evaluate(fault, p, sched, on_t, off, frames, geo, gt, tree, origins)
    relay_ok = not wiring and bool(onset_check and onset_check.get('ok'))
    return {'trial': trial, 'fault': fault, 'params': {k: v for k, v in p.items() if k != 'schedule'},
            'relay_selfcheck_at_onset': onset_check.get('ok') if onset_check else None,
            'wiring_errors': len(wiring), 'sensors': res,
            'delivered': relay_ok and all(r['verdict'] != 'FAIL' for r in res.values())}


def print_result(r):
    name = os.path.relpath(r['trial'], DATA_DIR) if r['trial'].startswith(DATA_DIR) else r['trial']
    if 'error' in r:
        print(f'  {name}: ERROR {r["error"]}')
        return
    tag = 'DELIVERED' if r['delivered'] else 'NOT DELIVERED'
    print(f"  {name}: {r['fault']} {tag} (relay self-check at onset: {r['relay_selfcheck_at_onset']}, "
          f"wiring errors: {r['wiring_errors']})")
    for s, x in r['sensors'].items():
        print(f"     {s:<5} {'faulted' if x['faulted'] else 'control'} {x['verdict']:<4} {x['detail']}")


# ── self-test on a nominal trial ─────────────────────────────────────────────

def self_test(trial):
    """Inject each fault in memory into a nominal trial's concatenated clouds
    (post-chain, base_link: an approximation of what the relay does upstream,
    good enough to test the detectors) and check the verdicts."""
    import copy
    bag = os.path.join(trial, 'rosbag')
    # a moving stretch: onset at 90 s into the bag
    import yaml
    meta = yaml.safe_load(open(os.path.join(bag, 'metadata.yaml')))['rosbag2_bagfile_information']
    t0 = meta['starting_time']['nanoseconds_since_epoch'] * 1e-9
    on_t = t0 + 90.0
    windows = {'base': (on_t - BASELINE_S, on_t - 2.0), 'fault': (on_t + 1.0, on_t + 30.0)}
    frames0, geo0, gt, tfs = load_bag(bag, windows)
    origins, (R_bk, t_bk) = base_to_sensor(tfs)
    tree = map_tree(gt)
    rng = np.random.default_rng(3)
    cases = [
        ('dropout', {}, ['top']), ('decimate', {'frac': 0.3}, ['left']),
        ('range', {'max_range_m': 15.0}, ['top']), ('sector', {'az0_deg': -60, 'az1_deg': 60}, ['top']),
        ('noise', {'sigma_m': 0.2}, list(LF.SENSORS)), ('extrinsic', {'dyaw_deg': 2.0}, list(LF.SENSORS)),
        ('extrinsic', {'dyaw_deg': 1.0, 'dy_m': 0.3}, ['top']), ('delay', {'delay_s': -0.2}, list(LF.SENSORS)),
    ]
    ok_all = True
    print(f'self-test on {trial} (onset {on_t - t0:.0f} s into the bag)')
    for fault, p, sensors in cases + [('extrinsic', {'dyaw_deg': 2.0}, ['top', 'NOOP'])]:
        noop = 'NOOP' in sensors
        sensors = [s for s in sensors if s != 'NOOP']
        frames, geo = copy.deepcopy(frames0), copy.deepcopy(geo0)
        in_win = lambda t: on_t <= t <= on_t + 30.0  # noqa: E731
        if not noop:
            for f in frames:
                if in_win(f['t']):
                    for s in sensors:
                        st, i0, ln, ss = f['src'][s]
                        if fault == 'dropout':
                            f['src'][s] = (1, i0, 0, ss)
                        elif fault == 'decimate':
                            f['src'][s] = (st, i0, int(round(ln * p['frac'])), ss)
                        elif fault == 'delay':
                            f['src'][s] = (st, i0, ln, ss + p['delay_s'])
            for g in geo:
                if not in_win(g['t']):
                    continue
                pieces, new_src, idx = [], {}, 0
                for s in LF.SENSORS:          # rebuild the cloud segment by segment
                    st, i0, ln, ss = g['src'][s]
                    seg = g['xyz'][i0:i0 + ln]
                    R, t = origins[s]
                    if s in sensors:
                        local = (seg - t) @ R
                        if fault == 'range':
                            seg = seg[np.linalg.norm(local, axis=1) <= p['max_range_m']]
                        elif fault == 'sector':
                            az = np.degrees(np.arctan2(local[:, 1], local[:, 0])) % 360
                            seg = seg[~((az >= 300) | (az <= 60))]
                        elif fault == 'noise':
                            r = np.linalg.norm(local, axis=1, keepdims=True) + 1e-9
                            seg = seg + (seg - t) / r * rng.normal(0, p['sigma_m'], (len(seg), 1))
                        elif fault == 'extrinsic':
                            F = LF.rpy_matrix(0, 0, math.radians(p.get('dyaw_deg', 0.0)))
                            kit = (seg - t_bk) @ R_bk               # base -> kit
                            kit = kit @ F.T + np.array([p.get('dx_m', 0.0), p.get('dy_m', 0.0), 0.0])
                            seg = kit @ R_bk.T + t_bk
                        elif fault == 'dropout':
                            seg = seg[:0]
                        elif fault == 'decimate':
                            seg = seg[rng.random(len(seg)) < p['frac']]
                    if fault == 'delay' and s in sensors:
                        ss = ss + p['delay_s']
                    new_src[s] = (1 if (fault == 'dropout' and s in sensors) else st, idx, len(seg), ss)
                    idx += len(seg)
                    pieces.append(seg)
                g['xyz'], g['src'] = np.concatenate(pieces), new_src
        sched = {s: {'start_s': 0.0, 'duration_s': 30.0, 'ramp_s': 0.0} for s in sensors}
        res = evaluate(fault, p, sched, on_t, {}, frames, geo, gt, tree, origins)
        verdicts = {s: r['verdict'] for s, r in res.items()}
        if noop:
            passed = verdicts['top'] == 'FAIL'     # claimed but absent must NOT pass (nor be WEAK)
            label = 'claimed-but-absent extrinsic on top (negative control)'
        else:
            # same rule as a real trial's "delivered" (no FAIL), plus: the
            # union must PASS where judged, single-sensor faults must PASS
            passed = all(v != 'FAIL' for v in verdicts.values()) and \
                (verdicts['union'] == 'PASS' if 'union' in verdicts else all(verdicts[x] == 'PASS' for x in sensors))
            label = f'{fault} {p} on {sensors}'
        ok_all &= passed
        print(f"  {'ok  ' if passed else 'BAD '} {label}")
        for s, r in res.items():
            print(f"        {s:<5} {r['verdict']:<4} {r['detail']}")
    print('SELF-TEST ' + ('PASSED' if ok_all else 'FAILED'))
    return ok_all


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--campaign', action='append', default=[])
    ap.add_argument('--trial', action='append', default=[])
    ap.add_argument('--self-test', metavar='NOMINAL_TRIAL')
    a = ap.parse_args()
    if a.self_test:
        sys.exit(0 if self_test(a.self_test) else 1)
    trials = list(a.trial)
    for c in a.campaign:
        trials += sorted(glob.glob(os.path.join(DATA_DIR, c, 'goal_*', 't*')))
    if not trials:
        ap.error('give --campaign, --trial or --self-test')
    results, bad = [], 0
    for t in trials:
        r = verify_trial(t)
        print_result(r)
        results.append(r)
        bad += 0 if r.get('delivered') else 1
    out = os.path.join(REPO_DIR, 'experiments', 'analysis', 'lidar_fault_delivery.json')
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, 'w') as f:
        json.dump(results, f, indent=1, default=str)
    print(f'\n{len(results) - bad}/{len(results)} trials: faulted clouds verified in Autoware\'s input. '
          f'Results: {out}')
    if bad:
        print('NOT DELIVERED trials: the fault did not measurably reach Autoware (or the relay wiring check failed). '
              'Do not analyse them as faulted.')
        sys.exit(1)


if __name__ == '__main__':
    main()
