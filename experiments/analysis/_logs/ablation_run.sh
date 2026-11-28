#!/bin/bash
cd /home/kvadner/Desktop/Dissertation/Risk-Aware-Control
source /opt/ros/humble/setup.bash; source ../autoware/install/setup.bash; source .venv/bin/activate
export STGAT_GRAPH_FRAME=ego_v6 PYTHONUNBUFFERED=1 MKL_NUM_THREADS=1
exec python3 experiments/scripts/layer2_forecast_ablation.py "$@"
