#!/bin/bash
source /opt/ros/humble/setup.bash
source /home/kvadner/Desktop/Dissertation/autoware/install/setup.bash
cd /home/kvadner/Desktop/Dissertation/Risk-Aware-Control
source .venv/bin/activate
export PYTHONPATH=$PWD:$PYTHONPATH STGAT_GRAPH_FRAME=ego_v6 OMP_NUM_THREADS=4
python3 -u experiments/scripts/layer2_uncertainty_baselines.py --part "$1"
