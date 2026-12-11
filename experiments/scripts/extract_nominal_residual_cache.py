#!/usr/bin/env python3
"""Extract residual caches (predict_imu_sweep.extract_one: topic-filtered bag reads, never
decompressing or copying a bag) for every nominal drive, into a SEPARATE cache dir so scripts that
glob the shared cache (review_unmodelled, lidar_screen_report, ...) do not change.
Feeds conformal_floors.py (more fault-free calibration). Never run during a live sim.

  python3 extract_nominal_residual_cache.py [--jobs 5]
"""
import argparse, glob, os, sys, traceback
from multiprocessing import Pool
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import predict_imu_sweep as P  # noqa: E402
REPO = os.path.dirname(os.path.dirname(HERE))
NOM_CACHE = os.path.join(REPO, 'experiments', 'analysis', 'conformal_floors', 'nominal_cache')


def one(d):
    P.CACHE_DIR = NOM_CACHE
    try:
        p = P.extract_one(d)
        print('ok', p, flush=True)
        return d, True
    except Exception:
        print('FAIL', d, traceback.format_exc(), flush=True)
        return d, False


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--jobs', type=int, default=5)
    a = ap.parse_args()
    os.makedirs(NOM_CACHE, exist_ok=True)
    ds = sorted(d for d in glob.glob(os.path.join(REPO, 'experiments', 'data', 'nominal', 'goal_*', 't*'))
                if os.path.isdir(os.path.join(d, 'rosbag')))
    with Pool(a.jobs, maxtasksperchild=2) as p:
        res = p.map(one, ds, chunksize=1)
    print('done', sum(ok for _, ok in res), '/', len(res))
