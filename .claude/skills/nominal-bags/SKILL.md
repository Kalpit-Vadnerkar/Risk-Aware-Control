---
name: nominal-bags
description: Safely read, check or compress the recorded ROS 2 bags in experiments/data (above all the 426 GB nominal set, being rewritten with MCAP zstd_small chunk compression). Use before any script or command that opens, copies, extracts from, re-processes, compresses or deletes bag data, or when disk space for bags comes up.
---

# Nominal bags: safe access, compressed or not

The bags in `experiments/data/<campaign>/goal_*/t*/rosbag/` are rosbag2 MCAP bags.

- The **nominal** set (78 bags) is the training and calibration data for ST-GAT,
  the conformal scores and the Layer 2 envelope. It cannot be re-recorded
  cheaply (about 6 h of AWSIM), so treat it as **read-only and irreplaceable**.
- From 2026-11-29 it is being rewritten with MCAP chunk compression
  (`zstd_small`) by `experiments/scripts/compress_nominal_bags.py`. That saves
  ~170 GB of 426 GB (measured 1.67–1.74×).
- A compressed bag is still an ordinary rosbag2 bag. Nothing about reading it
  changes.

## Reading

1. **Check for a cache first.** Most questions don't need the bags:
   - `st_gat/data/<model>/`: extracted ST-GAT datasets (`h30_30_ego6`, horizon variants).
   - `experiments/analysis/imu_sweep_predictions/cache/*.npz`: ground truth, estimate, NDT, diagnostics per trial (`predict_imu_sweep.load_cache`).
   - `experiments/analysis/ndt_delta/cache/`.
2. **Otherwise read with rosbag2, storage auto-detected.** This is how every
   existing reader does it, so they all work on compressed bags unchanged:
   ```python
   rosbag2_py.StorageOptions(uri=bag_dir, storage_id='')
   ```
   Or use the helper, which filters to the topics you ask for:
   ```python
   import sys; sys.path.insert(0, 'experiments/lib')
   import bag_access as BA
   for topic, msg, t_ns in BA.iter_messages(bag_dir, topics=['/awsim/ground_truth/localization/kinematic_state']):
       ...
   BA.bag_summary(bag_dir)       # duration, counts, size, compression
   ```
   Source ROS first:
   ```bash
   source /opt/ros/humble/setup.bash && source ../autoware/install/setup.bash
   ```
3. **Always pass a topic filter** when you need only some topics. Every chunk is
   still decompressed, but nothing else is deserialised. A full read of one
   compressed nominal bag takes about 25–40 s; reading all 78 takes ~45 min of
   CPU. Use a `multiprocessing.Pool` of 4–6 for whole-set passes, and mind the
   OOM caution.
4. `ros2 bag info <bag>` and `ros2 bag play <bag>` work on compressed bags as
   they are.

## Never

- Never decompress a bag to disk to read it. There is no space for that, and
  nothing needs it.
- Never run `zstd -d`, `unzstd`, `mcap decompress` or similar on a `.mcap`. The
  compression is inside the file's chunks; it is not a `.zst` file.
- Never write into, rename or delete anything under `experiments/data/nominal`
  except through `compress_nominal_bags.py`.
- Never `ros2 bag reindex` or `ros2 bag convert` a nominal bag by hand onto
  itself or its own directory.
- Don't copy whole bags elsewhere "to be safe". It is 5.5 GB each, and disk is
  the constraint.
- Don't run compression or whole-set reads while AWSIM / Autoware / a collection
  run is up. The load can disturb a live trial. The script refuses unless
  `--allow-while-running` is passed.

## Status and compression

```bash
python3 experiments/lib/bag_access.py status                 # per bag: zstd / none, GB; totals
python3 experiments/lib/bag_access.py info <bag_dir>         # one bag
python3 experiments/scripts/compress_nominal_bags.py --dry-run
```

The compression run is started by Kalpit, after collection, never
automatically. It takes about 3 MB/s per process, so use 6–8 jobs overnight:

```bash
cd ~/Desktop/Dissertation/Risk-Aware-Control
source /opt/ros/humble/setup.bash && source ../autoware/install/setup.bash
python3 experiments/scripts/compress_nominal_bags.py --limit 1 --jobs 1     # one bag first, check the log line
systemd-run --user --unit=compress-nominal --working-directory=$PWD \
  bash -lc "source /opt/ros/humble/setup.bash && source ../autoware/install/setup.bash && \
  python3 experiments/scripts/compress_nominal_bags.py --jobs 6"
```

**What a trial goes through:**
1. Convert to `rosbag.zstd_tmp`.
2. Verify:
   - the new bag uses zstd chunks;
   - the metadata counts per topic match;
   - a full read of both bags gives identical per-topic counts and identical
     blake2b digests of every (timestamp, bytes) pair.
3. Swap: `rosbag` becomes `rosbag.orig_tmp` and the new bag becomes `rosbag`.
4. Re-open the new bag, then delete the original.

A verification failure deletes only the new copy. A crash at any point is
recovered on the next run:
- `rosbag.orig_tmp` with no `rosbag` is renamed back;
- an unverified `rosbag.zstd_tmp` is deleted.

**Log:** `experiments/analysis/_logs/compress_bags.jsonl`, one line per trial
with sizes, ratio, timings and `status` ok / skip / fail. Report every `fail`
line to Kalpit, and don't retry blindly.

**Progress / stop:**
```bash
systemctl --user status compress-nominal
journalctl --user -u compress-nominal -f
systemctl --user stop compress-nominal
```
Stopping is safe: the next run recovers.

## When a reader misbehaves on a compressed bag

1. `python3 experiments/lib/bag_access.py info <bag>`: compression and counts.
2. Compare with the trial's line in `compress_bags.jsonl`: message count and ratio.
3. A Python reader that opens `rosbag_0.mcap` itself, with an MCAP library
   instead of rosbag2, needs that library's zstd support (the `zstandard`
   package). None in the repo do this today; use rosbag2 instead.
