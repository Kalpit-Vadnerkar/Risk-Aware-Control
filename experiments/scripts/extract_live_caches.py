#!/usr/bin/env python3
"""Extract the offline caches (predict_imu_sweep.extract_one: topic-filtered bag reads) of every
valid live trial in parallel (<= 6 workers), so live_eval.py can run with --no-extract.
  python3 experiments/scripts/extract_live_caches.py [--jobs 5]"""
import argparse
import glob
import os
import sys
from multiprocessing import Pool

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import predict_imu_sweep as P  # noqa: E402


def one(d):
    try:
        return d, P.extract_one(d), None
    except Exception as e:          # report, never hide
        return d, None, repr(e)


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--jobs', type=int, default=5)
    a = ap.parse_args()
    data = os.path.join(P.REPO_DIR, 'experiments', 'data')
    ds = sorted(d for d in glob.glob(os.path.join(data, 'live_*', 'goal_*', 't*'))
                if not os.path.basename(os.path.dirname(os.path.dirname(d))).startswith('live_shadow')
                and os.path.exists(os.path.join(d, 'result.json')) and os.path.isdir(os.path.join(d, 'rosbag')))
    print(f'{len(ds)} live trials', flush=True)
    with Pool(min(a.jobs, 6)) as pool:
        for d, p, err in pool.imap_unordered(one, ds):
            print(('FAIL ' + err if err else 'ok') + ' ' + os.path.relpath(d, data), flush=True)
