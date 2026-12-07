#!/bin/bash
# Replay an offline-injected LiDAR-fault bag through Autoware's sensing +
# localization (logging simulator, no planning/control/perception) and record
# what localization believed. Kalpit runs this (never launched from an agent).
#
#   ./experiments/scripts/lidar_fault_replay.sh <injected trial dir> [rate]
#
# <injected trial dir> = the --out of lidar_fault_offline.py; writes
# <dir>/replay/ (bag of the regenerated localization + diagnostics). Rate
# defaults to 0.5 (NDT keeps up comfortably). AWSIM must NOT be running.
set -euo pipefail
DIR=$(realpath "$1"); RATE=${2:-0.5}
REPO=/home/kvadner/Desktop/Dissertation/Risk-Aware-Control
MAP_PATH=/home/kvadner/Desktop/Dissertation/Map/nishishinjuku_autoware_map
[ -d "$DIR/rosbag" ] || { echo "no $DIR/rosbag"; exit 1; }
[ -e "$DIR/replay" ] && { echo "$DIR/replay exists; delete it first"; exit 1; }
source /opt/ros/humble/setup.bash
source /home/kvadner/Desktop/Dissertation/autoware/install/setup.bash

ros2 launch autoware_launch logging_simulator.launch.xml \
    map_path:=$MAP_PATH vehicle_model:=awsim_labs_vehicle sensor_model:=awsim_labs_sensor_kit \
    sensing:=true localization:=true perception:=false planning:=false control:=false \
    system:=true vehicle:=false map:=true rviz:=false use_sim_time:=true > "$DIR/replay_launch.log" 2>&1 &
LAUNCH_PID=$!
trap 'pkill -INT -f "ros2 bag record.*$DIR/replay" || true; kill -INT $LAUNCH_PID 2>/dev/null || true' EXIT
echo "waiting 40 s for the stack..."; sleep 40

ros2 bag record -s mcap -o "$DIR/replay" \
    /localization/pose_with_covariance /localization/kinematic_state \
    /localization/pose_estimator/pose_with_covariance \
    /localization/pose_estimator/nearest_voxel_transformation_likelihood \
    /localization/pose_estimator/transform_probability /localization/pose_estimator/iteration_num \
    /localization/pose_estimator/initial_to_result_distance \
    /localization/twist_estimator/twist_with_covariance \
    /localization/pose_twist_fusion_filter/estimated_yaw_bias /diagnostics > "$DIR/replay_record.log" 2>&1 &
sleep 3
# initialise localization from AWSIM truth at the bag start (NDT is seeded from it)
source "$REPO/.venv/bin/activate"
python3 "$REPO/experiments/scripts/lidar_fault_replay_init.py" "$DIR" &
INIT_PID=$!
ros2 bag play "$DIR/rosbag" --clock 100 --rate "$RATE" \
    --topics $(python3 -c "
import yaml,sys
m=yaml.safe_load(open('$DIR/rosbag/metadata.yaml'))['rosbag2_bagfile_information']
print(' '.join(t['topic_metadata']['name'] for t in m['topics_with_message_count']))")
wait $INIT_PID || true
echo "done: $DIR/replay  (analyse with lidar_fault_offline_eval.py)"
