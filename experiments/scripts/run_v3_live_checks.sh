#!/bin/bash
# 2026-12-05: framework v3 with the identified twin (identified_planned), offline and with live-only
# information, a regression check of the hook fix, then the live supervisor's shadow replay.
set -e
cd "$(dirname "$0")/../.."
S=experiments/scripts
python3 $S/framework_eval_v3.py --split dev --families lidar --jobs 6 --only lidar_          # regression (kinematic)
python3 $S/framework_eval_v3.py --split dev --plant identified_planned --jobs 6
python3 $S/framework_eval_v3.py --split heldout --plant identified_planned --jobs 6
python3 $S/framework_eval_v3.py --split dev --plant identified_planned --live-info --jobs 6
python3 $S/framework_eval_v3.py --split heldout --plant identified_planned --live-info --jobs 6
python3 $S/live_shadow_replay.py --split all --plant identified_planned --jobs 6 --pool 6
echo ALL_DONE
