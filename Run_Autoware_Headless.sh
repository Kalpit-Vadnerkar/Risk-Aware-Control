#!/bin/bash

# Autoware Launch Script for AWSIM Labs (HEADLESS MODE)
# This script launches Autoware WITHOUT RViz for automated experiments.
#
# Usage: ./Run_Autoware_Headless.sh [--lidar-relay] [--supervisor] [--traj-relay]
# Must be run after AWSIM is started.
#
#   --lidar-relay  LiDAR chain reads /sensing/lidar/*/pointcloud_raw_ex_faulted
#                  (experiments/lib/lidar_fault_injector.py, which collect.sh
#                  then starts for EVERY campaign). Needed for LiDAR-fault
#                  campaigns. Without the relay running, Autoware has no LiDAR.
#   --supervisor   gyro_odometer reads /sensing/imu/imu_data_supervised and the EKF reads
#                  /localization/pose_estimator/pose_with_covariance_supervised, both published by
#                  experiments/lib/response_relay.py (collect.sh starts it for campaigns with a
#                  `supervisor:` block). Needed for ACTIVE live-supervisor campaigns only; shadow
#                  mode and every other campaign use the normal launch. Without the relay running,
#                  Autoware has no IMU and no NDT input. Launch-file switches (env defaults keep the
#                  normal topics): autoware_gyro_odometer/launch/gyro_odometer.launch.xml and
#                  tier4_localization_launch/.../pose_twist_fusion_filter.launch.xml.
#   --traj-relay   planning_validator writes /planning/trajectory_autoware and
#                  experiments/lib/trajectory_relay.py owns /planning/trajectory (passthrough, or the
#                  risk supervisor's edit of it). collect.sh starts the relay for EVERY campaign then;
#                  without it the controller has no trajectory. Needed for risk-supervisor campaigns
#                  (`risk_supervisor:` block). Switch: tier4_planning_launch/launch/planning.launch.xml.
#
# Environment variables:
#   SET_INITIAL_POSE=true  - Force initial pose setting (default: false, not needed if AWSIM spawns correctly)

LIDAR_RELAY=false
SUPERVISOR=false
TRAJ_RELAY=false
for arg in "$@"; do
    [[ "$arg" == "--traj-relay" ]] && TRAJ_RELAY=true
    [[ "$arg" == "--lidar-relay" ]] && LIDAR_RELAY=true
    [[ "$arg" == "--supervisor" ]] && SUPERVISOR=true
done
if [ "$SUPERVISOR" = "true" ]; then
    export RAC_IMU_INPUT_TOPIC=/sensing/imu/imu_data_supervised
    export RAC_NDT_POSE_TOPIC=/localization/pose_estimator/pose_with_covariance_supervised
else
    unset RAC_IMU_INPUT_TOPIC RAC_NDT_POSE_TOPIC
fi
if [ "$TRAJ_RELAY" = "true" ]; then
    export RAC_PLANNING_TRAJ_TOPIC=/planning/trajectory_autoware
else
    unset RAC_PLANNING_TRAJ_TOPIC
fi
if [ "$LIDAR_RELAY" = "true" ]; then
    export RAC_LIDAR_INPUT_TOPIC=pointcloud_raw_ex_faulted
else
    unset RAC_LIDAR_INPUT_TOPIC
fi

# Colors for output
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
RED='\033[0;31m'
NC='\033[0m' # No Color

echo -e "${GREEN}========================================${NC}"
echo -e "${GREEN}   Autoware + AWSIM Labs (HEADLESS)${NC}"
echo -e "${GREEN}========================================${NC}"

# Kill any existing Autoware processes to ensure fresh start
echo -e "${BLUE}Cleaning up existing Autoware processes...${NC}"
pkill -9 -f "ros2.*launch.*autoware" 2>/dev/null || true
pkill -9 -f "component_container" 2>/dev/null || true
pkill -9 -f "robot_state_publisher" 2>/dev/null || true
pkill -9 -f "rviz2" 2>/dev/null || true
pkill -9 -f "autoware" 2>/dev/null || true
sleep 2

# Directory setup
# Autoware and AWSIM live in the parent directory (../), not inside this repo.
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_DIR="$(dirname "$SCRIPT_DIR")"
AUTOWARE_DIR="$WORKSPACE_DIR/autoware"
MAP_PATH="$WORKSPACE_DIR/Map/nishishinjuku_autoware_map"
VEHICLE_MODEL="awsim_labs_vehicle"
SENSOR_MODEL="awsim_labs_sensor_kit"

# Verify directories exist
if [ ! -d "$AUTOWARE_DIR" ]; then
    echo -e "${RED}Error: Autoware directory not found at ${AUTOWARE_DIR}${NC}"
    exit 1
fi

if [ ! -d "$MAP_PATH" ]; then
    echo -e "${RED}Error: Map directory not found at ${MAP_PATH}${NC}"
    exit 1
fi

# Navigate to Autoware directory
cd "$AUTOWARE_DIR" || exit 1

# Source ROS2 and Autoware setup
echo -e "${BLUE}Sourcing ROS2 Humble...${NC}"
source /opt/ros/humble/setup.bash

echo -e "${BLUE}Sourcing Autoware workspace...${NC}"
source "$AUTOWARE_DIR/install/setup.bash"

# Configure network settings for ROS2 (only needs to run once per boot)
if [ ! -e /tmp/cycloneDDS_configured ]; then
    echo -e "${BLUE}Configuring network settings...${NC}"
    sudo sysctl -w net.core.rmem_max=2147483647
    sudo sysctl -w net.ipv4.ipfrag_time=3
    sudo sysctl -w net.ipv4.ipfrag_high_thresh=134217728
    sudo ip link set lo multicast on
    touch /tmp/cycloneDDS_configured
    echo -e "${GREEN}Network configured successfully${NC}"
fi

# Wait for AWSIM to be ready (check if topics are publishing)
echo -e "${BLUE}Waiting for AWSIM to start publishing topics...${NC}"
TIMEOUT=60
ELAPSED=0
while ! ros2 topic list 2>/dev/null | grep -q "/sensing/lidar/top/pointcloud_raw"; do
    if [ $ELAPSED -ge $TIMEOUT ]; then
        echo -e "${RED}Error: AWSIM topics not detected after ${TIMEOUT}s${NC}"
        echo -e "${RED}Make sure AWSIM is running before launching Autoware${NC}"
        exit 1
    fi
    sleep 2
    ELAPSED=$((ELAPSED + 2))
    if [ $((ELAPSED % 10)) -eq 0 ]; then
        echo -e "${BLUE}  Waiting... ($ELAPSED/${TIMEOUT}s)${NC}"
    fi
done

echo -e "${GREEN}AWSIM topics detected!${NC}"
echo ""
echo -e "${GREEN}Launching Autoware (HEADLESS - no RViz)...${NC}"
echo -e "${BLUE}  Vehicle Model: ${VEHICLE_MODEL}${NC}"
echo -e "${BLUE}  Sensor Model:  ${SENSOR_MODEL}${NC}"
echo -e "${BLUE}  Map Path:      ${MAP_PATH}${NC}"
echo -e "${BLUE}  RViz:          DISABLED${NC}"
if [ "$LIDAR_RELAY" = "true" ]; then
    echo -e "${YELLOW}  LiDAR input:   pointcloud_raw_ex_faulted (RELAY MODE: run collect.sh, which starts the relay)${NC}"
else
    echo -e "${BLUE}  LiDAR input:   pointcloud_raw_ex (AWSIM direct)${NC}"
fi
if [ "$SUPERVISOR" = "true" ]; then
    echo -e "${YELLOW}  IMU / NDT:     *_supervised (SUPERVISOR MODE: response_relay.py must run, collect.sh starts it)${NC}"
fi
echo ""

# Launch Autoware without RViz
# NOTE: Planning reads from /perception/object_recognition/objects_filtered
# (configured in tier4_planning_component.launch.xml). The PerceptionInterceptor
# node must be running to bridge objects → objects_filtered. In passthrough mode,
# it simply republishes without modification.
ros2 launch autoware_launch e2e_simulator.launch.xml \
    vehicle_model:=${VEHICLE_MODEL} \
    sensor_model:=${SENSOR_MODEL} \
    map_path:=${MAP_PATH} \
    launch_vehicle_interface:=true \
    rviz:=false &

AUTOWARE_PID=$!

# Wait for Autoware to reach WAITING_FOR_ROUTE state
# This is the only check that matters - it means localization is working
echo -e "${BLUE}Waiting for Autoware to initialize (WAITING_FOR_ROUTE state)...${NC}"
TIMEOUT=120
ELAPSED=0
STATE_NAMES=("UNKNOWN" "INITIALIZING" "WAITING_FOR_ROUTE" "PLANNING" "WAITING_FOR_ENGAGE" "DRIVING" "ARRIVED_GOAL")

while true; do
    AUTOWARE_STATE=$(ros2 topic echo /autoware/state --once 2>/dev/null | grep "state:" | head -1 | awk '{print $2}')

    if [ -n "$AUTOWARE_STATE" ] && [ "$AUTOWARE_STATE" -ge 2 ] 2>/dev/null; then
        STATE_NAME="${STATE_NAMES[$AUTOWARE_STATE]:-UNKNOWN}"
        echo -e "${GREEN}Autoware ready: $STATE_NAME${NC}"
        break
    fi

    if [ $ELAPSED -ge $TIMEOUT ]; then
        echo -e "${YELLOW}Warning: Autoware did not reach WAITING_FOR_ROUTE in ${TIMEOUT}s${NC}"
        echo -e "${YELLOW}Localization may need manual initialization${NC}"
        break
    fi

    sleep 2
    ELAPSED=$((ELAPSED + 2))
    if [ $((ELAPSED % 10)) -eq 0 ]; then
        STATE_NAME="${STATE_NAMES[$AUTOWARE_STATE]:-INITIALIZING}"
        echo -e "${BLUE}  [$ELAPSED/${TIMEOUT}s] State: $STATE_NAME${NC}"
    fi
done

# Optional: Set initial pose if requested (usually not needed if AWSIM spawns correctly)
SET_INITIAL_POSE=${SET_INITIAL_POSE:-false}
INITIAL_POSE_CONFIG="$SCRIPT_DIR/experiments/configs/captured_initial_pose.json"

if [ "$SET_INITIAL_POSE" = "true" ] && [ -f "$INITIAL_POSE_CONFIG" ]; then
    echo -e "${BLUE}Setting initial pose from config (SET_INITIAL_POSE=true)...${NC}"
    python3 "$SCRIPT_DIR/experiments/scripts/set_initial_pose.py" --wait --timeout 30
    if [ $? -eq 0 ]; then
        echo -e "${GREEN}Initial pose set successfully${NC}"
    else
        echo -e "${YELLOW}Warning: Initial pose setting may have failed${NC}"
    fi
fi

echo ""
echo -e "${GREEN}Autoware is running in headless mode.${NC}"
echo -e "${BLUE}Monitor with: python3 experiments/scripts/diagnose_system.py --continuous${NC}"
echo ""

# Wait for Autoware process
wait $AUTOWARE_PID

echo -e "${GREEN}Autoware shutdown complete${NC}"
