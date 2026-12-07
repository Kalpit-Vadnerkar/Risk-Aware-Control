#!/usr/bin/env python3
"""Autoware's planned trajectory from recorded bags, for the risk loop (2026-12-07).

One .npz per trial in experiments/analysis/plan_cache/<campaign>__<goal>__<trial>.npz:

  t      (K,)        header stamp of each kept /planning/trajectory message (decimated to
                     --hz, default 5 Hz; the topic runs at ~10 Hz)
  xy     (K, S, 2)   path resampled every DS m of arc length from its first point, S = 200 (199 m)
  yaw    (K, S)      path heading
  v      (K, S)      planned longitudinal velocity at each resampled point
  n      (K,)        number of valid resampled points (the rest NaN)

The plan is what Autoware intends to do (it already contains obstacle stops, cruise, traffic
lights), so "follow Autoware" in experiments/lib/risk_loop.py is a ride along it.

Read-only, topic-filtered (nominal-bags skill). Never run while AWSIM / Autoware is up.
  python3 experiments/scripts/extract_plans.py --campaign nominal --jobs 6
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
OUT = os.path.join(REPO, 'experiments', 'analysis', 'plan_cache')
TOPIC = '/planning/trajectory'
DS, S = 1.0, 200


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


def resample(msg):
    p = np.array([(q.pose.position.x, q.pose.position.y) for q in msg.points])
    v = np.array([q.longitudinal_velocity_mps for q in msg.points])
    xy = np.full((S, 2), np.nan)
    vv = np.full(S, np.nan)
    yy = np.full(S, np.nan)
    if len(p) < 2:
        return xy, yy, vv, 0
    keep = np.r_[True, np.hypot(*np.diff(p, axis=0).T) > 1e-3]
    p, v = p[keep], v[keep]
    if len(p) < 2:
        return xy, yy, vv, 0
    s = np.r_[0, np.cumsum(np.hypot(*np.diff(p, axis=0).T))]
    sq = np.arange(S) * DS
    ok = sq <= s[-1]
    xy[ok, 0] = np.interp(sq[ok], s, p[:, 0])
    xy[ok, 1] = np.interp(sq[ok], s, p[:, 1])
    vv[ok] = np.interp(sq[ok], s, v)
    hx = np.interp(sq[ok], s[:-1] + 0.5 * np.diff(s), np.diff(p[:, 0]) / np.diff(s))
    hy = np.interp(sq[ok], s[:-1] + 0.5 * np.diff(s), np.diff(p[:, 1]) / np.diff(s))
    yy[ok] = np.arctan2(hy, hx)
    return xy, yy, vv, int(ok.sum())


def one(args):
    trial_dir, out, hz = args
    import bag_access as BA
    rows = []
    last = -1e9
    for _, m, _t in BA.iter_messages(os.path.join(trial_dir, 'rosbag'), topics=[TOPIC]):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if t - last < 1.0 / hz - 1e-3:
            continue
        last = t
        rows.append((t,) + resample(m))
    if not rows:
        return out, 0
    np.savez_compressed(out, t=np.array([r[0] for r in rows]), xy=np.stack([r[1] for r in rows]),
                        yaw=np.stack([r[2] for r in rows]), v=np.stack([r[3] for r in rows]),
                        n=np.array([r[4] for r in rows]))
    return out, len(rows)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--campaign', default='nominal')
    ap.add_argument('--jobs', type=int, default=6)
    ap.add_argument('--hz', type=float, default=5.0)
    ap.add_argument('--limit', type=int, default=0)
    a = ap.parse_args()
    os.makedirs(OUT, exist_ok=True)
    jobs = []
    for td in sorted(glob.glob(os.path.join(DATA, a.campaign, 'goal_*', 't*'))):
        if not os.path.exists(os.path.join(td, 'rosbag', 'metadata.yaml')):
            continue
        g, t = td.split('/')[-2:]
        out = os.path.join(OUT, f'{a.campaign}__{g}__{t}.npz')
        if not os.path.exists(out):
            jobs.append((td, out, a.hz))
    if a.limit:
        jobs = jobs[:a.limit]
    print(f'{len(jobs)} trials to extract')
    with Pool(min(a.jobs, 6)) as pool:
        for out, n in pool.imap_unordered(one, jobs):
            print(f'{os.path.basename(out)}: {n} plans', flush=True)


if __name__ == '__main__':
    main()
