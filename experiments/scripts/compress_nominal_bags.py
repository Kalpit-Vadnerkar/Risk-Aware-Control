#!/usr/bin/env python3
"""Rewrite recorded bags with MCAP zstd chunk compression, verified, in place (2026-11-29).

Default target: experiments/data/nominal (78 uncompressed MCAP bags, 426 GB). zstd
compresses slices of these bags 1.67-1.71x, so the expected saving is ~170 GB.
The result is still an ordinary rosbag2 bag: every reader in the repo opens it
unchanged (see experiments/lib/bag_access.py and .claude/skills/nominal-bags).

Per trial (one worker each, --jobs in parallel), all inside the trial directory:
  1. recover  a crashed earlier run: rosbag.orig_tmp without rosbag -> renamed back;
              a leftover rosbag.zstd_tmp (unverified) -> deleted
  2. skip     if the bag's .mcap files already use zstd chunks
  3. convert  `ros2 bag convert` -> rosbag.zstd_tmp (storage_preset_profile, default
              zstd_small), at nice 19 / idle IO priority
  4. verify   (a) the new file's chunks are zstd, (b) metadata message counts per topic
              equal, (c) a full read of BOTH bags gives, per topic, the same count and
              the same blake2b digest of (timestamp, serialized bytes) in order
  5. swap     rosbag -> rosbag.orig_tmp, rosbag.zstd_tmp -> rosbag, re-open the new
              bag, then delete rosbag.orig_tmp (--keep-original keeps it as
              rosbag.uncompressed instead: nothing is saved then)
Nothing is deleted unless step 4 passed. One JSON line per trial goes to
experiments/analysis/_logs/compress_bags.jsonl.

Safety rails:
  - refuses to start while AWSIM / Autoware / a collection run is up (it would load
    the CPU and disk under a live trial); --allow-while-running overrides
  - before each trial, needs free disk >= that bag's size + --min-free-gb
  - `--dry-run` lists what would be done; `--limit N` stops after N trials

Usage (from the repo root, ROS sourced):
  source /opt/ros/humble/setup.bash && source ../autoware/install/setup.bash
  python3 experiments/scripts/compress_nominal_bags.py --dry-run
  python3 experiments/scripts/compress_nominal_bags.py --limit 1 --jobs 1     # first, one bag
  systemd-run --user --unit=compress-nominal --working-directory=$PWD \\
      bash -lc "source /opt/ros/humble/setup.bash && source ../autoware/install/setup.bash && \\
      python3 experiments/scripts/compress_nominal_bags.py --jobs 6"
  python3 experiments/lib/bag_access.py status                                # progress
"""
import argparse
import glob
import hashlib
import json
import os
import shutil
import subprocess
import sys
import tempfile
import time
from multiprocessing import Pool

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_DIR = os.path.dirname(os.path.dirname(SCRIPT_DIR))
sys.path.insert(0, os.path.join(REPO_DIR, 'experiments', 'lib'))
import bag_access as BA  # noqa: E402

DEFAULT_ROOT = os.path.join(REPO_DIR, 'experiments', 'data', 'nominal')
LOG = os.path.join(REPO_DIR, 'experiments', 'analysis', '_logs', 'compress_bags.jsonl')
TMP, ORIG, KEEP = 'rosbag.zstd_tmp', 'rosbag.orig_tmp', 'rosbag.uncompressed'
BUSY_PATTERNS = ['AWSIM', 'autoware_launch', 'run_experiments.py', 'collect.sh', 'lidar_fault_injector',
                 'fault_injector.py']


def log(rec):
    os.makedirs(os.path.dirname(LOG), exist_ok=True)
    rec['time'] = time.strftime('%Y-%m-%dT%H:%M:%S')
    with open(LOG, 'a') as f:
        f.write(json.dumps(rec) + '\n')
    print(json.dumps(rec), flush=True)


def busy_processes():
    out = []
    for pat in BUSY_PATTERNS:
        r = subprocess.run(['pgrep', '-af', pat], capture_output=True, text=True)
        for line in r.stdout.splitlines():
            if 'compress_nominal_bags' not in line and 'pgrep' not in line:
                out.append(line.strip()[:160])
    return sorted(set(out))


def dir_bytes(d):
    return sum(os.path.getsize(p) for p in glob.glob(os.path.join(d, '*')) if os.path.isfile(p))


def recover(trial):
    """Undo a run that died mid-swap or mid-convert. Returns a note or None."""
    bag, tmp, orig = (os.path.join(trial, x) for x in ('rosbag', TMP, ORIG))
    notes = []
    if not os.path.isdir(bag) and os.path.isdir(orig):
        os.rename(orig, bag)
        notes.append('restored original from rosbag.orig_tmp')
    elif os.path.isdir(bag) and os.path.isdir(orig):
        # swap finished (new bag in place) but the original was not deleted yet: only
        # delete it once the bag in place is the verified compressed one
        if BA.bag_compression(bag) == 'zstd':
            shutil.rmtree(orig)
            notes.append('removed leftover rosbag.orig_tmp (compressed bag already in place)')
        else:
            notes.append('WARNING both rosbag and rosbag.orig_tmp exist, rosbag not compressed: left as is')
    if os.path.isdir(tmp):
        shutil.rmtree(tmp)
        notes.append('deleted unverified rosbag.zstd_tmp')
    return '; '.join(notes) or None


def digest(bag_dir):
    """{topic: [count, blake2b hex of (t, bytes) in read order]} over a full read."""
    rb = BA._rosbag2()
    r = rb.SequentialReader()
    r.open(rb.StorageOptions(uri=bag_dir, storage_id=''), rb.ConverterOptions('', ''))
    acc = {}
    while r.has_next():
        topic, data, t = r.read_next()
        a = acc.get(topic)
        if a is None:
            a = acc[topic] = [0, hashlib.blake2b(digest_size=16)]
        a[0] += 1
        a[1].update(t.to_bytes(8, 'little', signed=True))
        a[1].update(data)
    return {k: [v[0], v[1].hexdigest()] for k, v in acc.items()}


def meta_counts(bag_dir):
    s = BA.bag_summary(bag_dir)
    return s['topic_counts'], s['message_count']


def process(job):
    trial, profile, keep, min_free_gb = job
    rel = os.path.relpath(trial, REPO_DIR)
    rec = {'trial': rel}
    try:
        note = recover(trial)
        if note:
            rec['recovered'] = note
        bag = os.path.join(trial, 'rosbag')
        if not os.path.isdir(bag):
            return dict(rec, status='skip', reason='no rosbag dir')
        comp = BA.bag_compression(bag)
        if comp == 'zstd':
            return dict(rec, status='skip', reason='already zstd')
        if comp is None:
            return dict(rec, status='skip', reason='no .mcap files (not MCAP storage)')
        size = dir_bytes(bag)
        free = shutil.disk_usage(trial).free
        if free < size + min_free_gb * 1e9:
            return dict(rec, status='skip', reason=f'low disk: {free / 1e9:.0f} GB free, need '
                                                   f'{(size + min_free_gb * 1e9) / 1e9:.0f} GB')
        tmp = os.path.join(trial, TMP)
        t0 = time.time()
        with tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False) as y:
            y.write(f'output_bags:\n- uri: {tmp}\n  storage_id: mcap\n  storage_preset_profile: {profile}\n'
                    f'  all: true\n')
            ypath = y.name
        try:
            p = subprocess.run(['nice', '-n', '19', 'ionice', '-c3', 'ros2', 'bag', 'convert', '-i', bag,
                                '-o', ypath], capture_output=True, text=True)
        finally:
            os.unlink(ypath)
        rec['convert_s'] = round(time.time() - t0, 1)
        if p.returncode != 0 or not os.path.isfile(os.path.join(tmp, 'metadata.yaml')):
            if os.path.isdir(tmp):
                shutil.rmtree(tmp)
            return dict(rec, status='fail', reason='convert failed', stderr=(p.stderr or '')[-600:])
        # verify
        t1 = time.time()
        problems = []
        if BA.bag_compression(tmp) != 'zstd':
            problems.append(f'new bag compression is {BA.bag_compression(tmp)!r}, not zstd')
        (c_old, n_old), (c_new, n_new) = meta_counts(bag), meta_counts(tmp)
        if c_old != c_new or n_old != n_new:
            diff = {k: (c_old.get(k), c_new.get(k)) for k in set(c_old) | set(c_new) if c_old.get(k) != c_new.get(k)}
            problems.append(f'metadata counts differ: {dict(list(diff.items())[:5])}')
        if not problems:
            d_old, d_new = digest(bag), digest(tmp)
            if d_old != d_new:
                bad = [k for k in set(d_old) | set(d_new) if d_old.get(k) != d_new.get(k)]
                problems.append(f'content differs on {len(bad)} topics: {bad[:5]}')
        rec['verify_s'] = round(time.time() - t1, 1)
        new_size = dir_bytes(tmp)
        rec.update(size_gb=round(size / 1e9, 2), new_gb=round(new_size / 1e9, 2),
                   ratio=round(size / max(new_size, 1), 3), messages=n_old)
        if problems:
            shutil.rmtree(tmp)
            return dict(rec, status='fail', reason='verification failed', problems=problems)
        # swap
        orig = os.path.join(trial, ORIG)
        os.rename(bag, orig)
        os.rename(tmp, bag)
        r = BA.open_reader(bag)
        ok = r.has_next()
        del r
        if not ok:                       # should not happen after a full verified read
            os.rename(bag, tmp)
            os.rename(orig, bag)
            shutil.rmtree(tmp)
            return dict(rec, status='fail', reason='new bag not readable after swap; original restored')
        if keep:
            os.rename(orig, os.path.join(trial, KEEP))
        else:
            shutil.rmtree(orig)
        return dict(rec, status='ok', saved_gb=round((size - new_size) / 1e9, 2) if not keep else 0.0)
    except Exception as e:                  # leave the trial recoverable, report
        return dict(rec, status='fail', reason=f'exception: {e!r}')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--root', default=DEFAULT_ROOT, help='campaign directory (goal_*/t*/rosbag)')
    ap.add_argument('--jobs', type=int, default=4)
    ap.add_argument('--profile', default='zstd_small', choices=['zstd_small', 'zstd_fast'])
    ap.add_argument('--limit', type=int, default=0, help='stop after N trials (0 = all)')
    ap.add_argument('--keep-original', action='store_true', help='keep the original as rosbag.uncompressed')
    ap.add_argument('--min-free-gb', type=float, default=20.0)
    ap.add_argument('--dry-run', action='store_true')
    ap.add_argument('--allow-while-running', action='store_true',
                    help='run even if AWSIM / Autoware / a collection run is up (not recommended)')
    a = ap.parse_args()

    trials = sorted(os.path.dirname(b) for b in glob.glob(os.path.join(a.root, 'goal_*', 't*', 'rosbag*'))
                    if os.path.basename(b) in ('rosbag', ORIG, TMP))
    trials = sorted(set(trials))
    todo = [t for t in trials if not (os.path.isdir(os.path.join(t, 'rosbag')) and
                                      BA.bag_compression(os.path.join(t, 'rosbag')) == 'zstd'
                                      and not os.path.isdir(os.path.join(t, ORIG))
                                      and not os.path.isdir(os.path.join(t, TMP)))]
    if a.limit:
        todo = todo[:a.limit]
    total = sum(dir_bytes(os.path.join(t, 'rosbag')) for t in todo if os.path.isdir(os.path.join(t, 'rosbag')))
    print(f'{len(trials)} trials under {a.root}; {len(todo)} to compress ({total / 1e9:.0f} GB, '
          f'~{total / 1.68 / 1e9:.0f} GB after, est. saving ~{total * (1 - 1 / 1.68) / 1e9:.0f} GB); '
          f'profile {a.profile}, {a.jobs} jobs; free now {shutil.disk_usage(a.root).free / 1e9:.0f} GB', flush=True)
    if a.dry_run:
        for t in todo:
            print('  would compress', os.path.relpath(t, REPO_DIR))
        return 0
    busy = busy_processes()
    if busy and not a.allow_while_running:
        print('Refusing: simulation / collection processes are running (would load CPU and disk under a live '
              'trial). Stop them first, or pass --allow-while-running.\n  ' + '\n  '.join(busy[:8]))
        return 1
    if shutil.which('ros2') is None:
        print('ros2 not on PATH: source /opt/ros/humble/setup.bash && source ../autoware/install/setup.bash')
        return 1
    saved, fails = 0.0, 0
    jobs = [(t, a.profile, a.keep_original, a.min_free_gb) for t in todo]
    with Pool(max(1, a.jobs)) as pool:
        for rec in pool.imap_unordered(process, jobs):
            log(rec)
            saved += rec.get('saved_gb', 0.0) or 0.0
            fails += rec['status'] == 'fail'
    print(f'Done: saved {saved:.1f} GB, {fails} failures; free now {shutil.disk_usage(a.root).free / 1e9:.0f} GB. '
          f'Log: {LOG}')
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
