#!/usr/bin/env python3
"""Scene cache from recorded bags: ego truth + perceived objects + Autoware's predictions (2026-11-29).

One .npz per trial in experiments/analysis/scene_cache/<campaign>__<goal>__<trial>.npz:

  ego        (N, 5)  t, x, y, yaw, v           AWSIM ground truth, 60 Hz decimated to 10 Hz
  obj        (M, 10) t, track, x, y, yaw, v, label, length, width, existence_prob
                     every object in /perception/object_recognition/objects (map frame;
                     PredictedObjects, ~10 Hz). track = index into `uuids`.
  uuids      (K,)    hex object ids
  pred       (M, H, 2) Autoware's highest-confidence predicted path for each obj row,
                     resampled at PRED_DT for PRED_H steps (NaN past the path's end)
  pred_conf  (M,)    that path's confidence
  pred_n     (M,)    number of predicted paths (modes) Autoware gave

There is no NPC ground truth in the bags: perceived tracks are the reference (they carry
perception noise and track breaks). Autoware's map_based_prediction is the lane-following,
constant-speed baseline already in the stack.

Read-only; follows the nominal-bags skill (rosbag2 storage auto-detected, topic filter).
Never run while AWSIM / Autoware / collection is up.
  python3 experiments/scripts/extract_scene_tracks.py [--campaign nominal] [--jobs 6]
"""
import argparse
import glob
import math
import os
import sys
from multiprocessing import Pool

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(REPO, 'experiments', 'lib'))
DATA = os.path.join(REPO, 'experiments', 'data')
OUT = os.path.join(REPO, 'experiments', 'analysis', 'scene_cache')
GT = '/awsim/ground_truth/localization/kinematic_state'
OBJ = '/perception/object_recognition/objects'
PRED_DT, PRED_H = 0.5, 16          # 8 s


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


def _resample(path, dt_path):
    n = len(path.path)
    out = np.full((PRED_H, 2), np.nan)
    if n < 2 or dt_path <= 0:
        return out
    tp = np.arange(n) * dt_path
    xs = np.array([p.position.x for p in path.path])
    ys = np.array([p.position.y for p in path.path])
    tq = (np.arange(PRED_H) + 1) * PRED_DT
    ok = tq <= tp[-1]
    out[ok, 0] = np.interp(tq[ok], tp, xs)
    out[ok, 1] = np.interp(tq[ok], tp, ys)
    return out


def extract(run_dir):
    import bag_access as BA
    parts = run_dir.rstrip('/').split(os.sep)
    key = f'{parts[-3]}__{parts[-2]}__{parts[-1]}'
    path = os.path.join(OUT, key + '.npz')
    if os.path.exists(path):
        return path
    ego, obj, pred, pconf, pn = [], [], [], [], []
    uu = {}
    k = 0
    for topic, m, _t in BA.iter_messages(os.path.join(run_dir, 'rosbag'), [GT, OBJ]):
        if topic == GT:
            k += 1
            if k % 6:
                continue
            p = m.pose.pose
            ego.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.position.x, p.position.y,
                        _yaw(p.orientation), m.twist.twist.linear.x))
            continue
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        for o in m.objects:
            u = bytes(o.object_id.uuid).hex()
            if u not in uu:
                uu[u] = len(uu)
            kin = o.kinematics
            ps = kin.initial_pose_with_covariance.pose
            tw = kin.initial_twist_with_covariance.twist.linear
            lab = int(max(o.classification, key=lambda c: c.probability).label) if o.classification else -1
            obj.append((t, uu[u], ps.position.x, ps.position.y, _yaw(ps.orientation),
                        math.hypot(tw.x, tw.y), lab, o.shape.dimensions.x, o.shape.dimensions.y,
                        o.existence_probability))
            paths = list(kin.predicted_paths)
            pn.append(len(paths))
            if paths:
                best = max(paths, key=lambda pp: pp.confidence)
                dtp = best.time_step.sec + best.time_step.nanosec * 1e-9
                pred.append(_resample(best, dtp))
                pconf.append(best.confidence)
            else:
                pred.append(np.full((PRED_H, 2), np.nan))
                pconf.append(np.nan)
    os.makedirs(OUT, exist_ok=True)
    np.savez_compressed(path, ego=np.array(ego, float).reshape(-1, 5), obj=np.array(obj, float).reshape(-1, 10),
                        uuids=np.array(list(uu.keys())), pred=np.array(pred, float).reshape(-1, PRED_H, 2),
                        pred_conf=np.array(pconf, float), pred_n=np.array(pn, int),
                        pred_dt=PRED_DT)
    return path


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--campaign', default='nominal')
    ap.add_argument('--jobs', type=int, default=6)
    ap.add_argument('--limit', type=int, default=None)
    a = ap.parse_args()
    runs = sorted(r for r in glob.glob(os.path.join(DATA, a.campaign, 'goal_0*', 't*'))
                  if os.path.isdir(os.path.join(r, 'rosbag')))
    if a.limit:
        runs = runs[:a.limit]
    print(f'{len(runs)} trials', flush=True)
    with Pool(a.jobs) as pool:
        for p in pool.imap_unordered(extract, runs):
            print(os.path.basename(p), flush=True)


if __name__ == '__main__':
    main()
