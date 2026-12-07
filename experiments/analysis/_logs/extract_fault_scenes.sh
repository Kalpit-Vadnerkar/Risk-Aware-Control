#!/bin/bash
# scene tracks for the fault trials (2026-11-30, step 2: interaction-aware consequences)
source /opt/ros/humble/setup.bash
source /home/kvadner/Desktop/Dissertation/autoware/install/setup.bash
source .venv/bin/activate
for c in h2_bias005_none20 imu_bias_003 imu_bias_008 imu_scale imu_stuck imu_sweep_stuck_straight imu_sweep_stuck_ttt06 \
         lidar_extr_dy_all_03 lidar_extr_dy_all_10 lidar_extr_yaw_all_05 lidar_extr_yaw_all_20 lidar_extr_yaw_all_50 \
         lidar_extr_yaw_all_ramp lidar_extr_yaw_top_20 lidar_extr_yaw_top_50; do
  echo "== $c"; python3 experiments/scripts/extract_scene_tracks.py --campaign $c --jobs 4
done
echo DONE
