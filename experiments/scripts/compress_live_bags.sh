#!/usr/bin/env bash
# Compress the live campaign bags in place (zstd_small, verified swap; see
# compress_nominal_bags.py). Smallest bags first so each trial frees room for
# the next; big LiDAR bags with fewer jobs and a margin >= what 3 parallel
# copies need (~0.6x a 10 GB bag each). Two passes pick up low-disk skips.

cd "$(dirname "$0")/../.."
source /opt/ros/humble/setup.bash && source ../autoware/install/setup.bash
set -u
C=experiments/scripts/compress_nominal_bags.py
D=experiments/data
for pass in 1 2; do
  echo "=== pass $pass"
  python3 $C --root $D/live_nominal --jobs 2 --min-free-gb 2
  for c in live_imu_bias_003 live_imu_bias_008 live_imu_scale live_imu_stuck; do
    python3 $C --root $D/$c --jobs 3 --min-free-gb 3
  done
  for c in live_lidar_extr_dy_all_10 live_lidar_extr_yaw_all_50 live_lidar_extr_yaw_all_20 \
           live_lidar_range_all_08 live_lidar_extr_yaw_top_50 live_lidar_extr_dy_all_10/_superseded; do
    python3 $C --root $D/$c --jobs 3 --min-free-gb 12
  done
done
df -h /
