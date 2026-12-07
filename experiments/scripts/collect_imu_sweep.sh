#!/bin/bash
# =============================================================================
# IMU severity sweep collection, in the runbook's order (docs/lab_runbook_lidar_sweep.md,
# session 2). AWSIM and Autoware must already run, Autoware WITHOUT --lidar-relay.
#
#   experiments/scripts/collect_imu_sweep.sh            next block with missing trials
#   experiments/scripts/collect_imu_sweep.sh BLOCK      one block (control stuck scale bias
#                                                       drift_pulse harmless h2)
#   experiments/scripts/collect_imu_sweep.sh --status   progress per block (no ROS needed)
#
# Extra options go to collect.sh (e.g. --max-trials 12, --on-invalid continue).
# collect.sh stops every --max-trials trials and asks for an Autoware restart; run this
# again afterwards and it carries on with whatever is missing.
# =============================================================================
set -eo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
PIPE="$REPO/experiments/scripts/imu_sweep_pipeline.py"
cd "$REPO"

if [[ "$1" == "--status" ]]; then exec python3 "$PIPE" status; fi

# The sweep is scored by the frozen v2 evaluator; freeze before the first trial.
if [[ ! -f experiments/configs/framework_eval_v2_freeze.json ]]; then
    echo "The evaluator is not frozen yet: python3 $PIPE freeze (then commit it)."; exit 1
fi
if grep -q "pointcloud_raw_ex_faulted" <<< "$(ps -eo args | grep -v grep | grep lidar_fault_injector || true)"; then
    echo "The LiDAR relay is running: restart Autoware without --lidar-relay for the IMU sweep."; exit 1
fi

blocks() { python3 - <<'EOF'
import sys; sys.path.insert(0, 'experiments/scripts')
import imu_sweep_pipeline as P
for b, cs in P.BLOCKS: print(b, ' '.join(cs))
EOF
}

BLOCK=""; ARGS=()
for a in "$@"; do
    if [[ -z "$BLOCK" && "$a" != -* && ${#ARGS[@]} -eq 0 ]]; then BLOCK="$a"; else ARGS+=("$a"); fi
done

if [[ -z "$BLOCK" ]]; then
    # first block that still has missing trials
    while read -r b cs; do
        if python3 experiments/scripts/run_experiments.py --status $cs | tail -1 | \
           awk '{split($2,v,"/"); exit !(v[1] < v[2])}'; then BLOCK="$b"; break; fi
    done < <(blocks)
    [[ -z "$BLOCK" ]] && { echo "Every block is complete."; exit 0; }
fi
CAMPS="$(blocks | awk -v b="$BLOCK" '$1==b {$1=""; print}')"
[[ -z "$CAMPS" ]] && { echo "Unknown block $BLOCK"; blocks | cut -d' ' -f1; exit 1; }

# braking-gated H2 cells can miss the gate on a trial: do not stop the batch for it
[[ "$BLOCK" == "h2" ]] && ARGS+=(--on-invalid continue)
echo "Block $BLOCK:$CAMPS"
exec ./collect.sh $CAMPS "${ARGS[@]}"
