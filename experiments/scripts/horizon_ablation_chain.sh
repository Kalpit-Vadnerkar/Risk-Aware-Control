#!/usr/bin/env bash
# Forecast-horizon ablation driver (2026-11-28): for each output horizon, in
# order and one at a time, extract the ego_v6 nominal cache, verify the goal
# split, train ST-GAT with the h30_30_ego6_nov22 flags, then run
# horizon_ablation_eval.py. Input fixed at 30 steps (3 s); the existing
# h30_30_ego6_nov22 model is the 3 s point. Nothing is promoted: --out is a
# relative path, so train.py's `args.out == cfg.CHECKPOINT_DIR` check is
# false and st_gat/models/<tag>/ is never written.
#
# Launch (survives the session; Linger=yes on this machine):
#   systemd-run --user --collect --unit=horizon-ablation -p MemoryMax=40G \
#     /usr/bin/bash experiments/scripts/horizon_ablation_chain.sh 20 40 60
# Re-running is safe: extraction skips cached trials, a horizon whose
# training finished (status file line "h30_<H> train rc=0") is not retrained.
#
# Memory gate: training holds the whole train+cal set in RAM (h30_30 ~20 GB in
# the main process, scales roughly with 30+H), and another agent's Layer 2
# jobs may be running; each training step waits until MemAvailable >= the
# per-horizon threshold below (override with HZ_MEM_GB_<H>). If a run with the
# original --workers 4 dies (e.g. OOM), it is retried once with --workers 0.
REPO=/home/kvadner/Desktop/Dissertation/Risk-Aware-Control
source /opt/ros/humble/setup.bash
source "$REPO/../autoware/install/setup.bash"
cd "$REPO"
source .venv/bin/activate
set -u   # only after sourcing: the ROS setup scripts reference unset vars
export PYTHONPATH=$PWD:${PYTHONPATH:-}
export STGAT_GRAPH_FRAME=ego_v6
export STGAT_INPUT_SEQ_LEN=30
L=experiments/analysis/_logs
ST=$L/horizon_ablation_chain.status
log() { echo "$(date '+%F %T') $*" | tee -a "$ST"; }

mem_avail_gb() { awk '/MemAvailable/ {printf "%d", $2/1048576}' /proc/meminfo; }
disk_avail_gb() { df -BG --output=avail "$REPO" | tail -1 | tr -dc 0-9; }
wait_mem() {   # $1 = GB required
    local n=0
    while [ "$(mem_avail_gb)" -lt "$1" ]; do
        [ $((n % 6)) -eq 0 ] && log "  waiting for memory: MemAvailable $(mem_avail_gb) GB < $1 GB"
        n=$((n + 1)); sleep 300
    done
}

HORIZONS=("$@"); [ ${#HORIZONS[@]} -eq 0 ] && HORIZONS=(20 40 60)
log "chain start: horizons ${HORIZONS[*]} (input 30)"
for H in "${HORIZONS[@]}"; do
    export STGAT_OUTPUT_SEQ_LEN=$H
    TAG=h30_${H}
    OUT=st_gat/checkpoints/${TAG}_ego6
    if grep -q "^.* ${TAG} train rc=0" "$ST" 2>/dev/null && [ -f "$OUT/best_model.pth" ]; then
        log "$TAG already trained, skipping to eval"
    else
        if [ "$(disk_avail_gb)" -lt 15 ]; then log "ABORT: disk $(disk_avail_gb) GB free < 15 GB"; exit 1; fi
        wait_mem 10
        log "$TAG extract start (disk $(disk_avail_gb) GB, mem $(mem_avail_gb) GB)"
        python3 -m st_gat.pipeline.run_pipeline > "$L/extract_ego_v6_${TAG}.log" 2>&1
        rc=$?; log "$TAG extract rc=$rc"
        python3 experiments/scripts/manage_goal_split.py verify >> "$L/extract_ego_v6_${TAG}.log" 2>&1
        vrc=$?; log "$TAG verify rc=$vrc"
        if [ $rc -ne 0 ] || [ $vrc -ne 0 ]; then log "ABORT: $TAG extraction/verify failed"; exit 1; fi

        case $H in 20) need=26;; 40) need=34;; 60) need=42;; *) need=$((26 + (H - 20) * 2 / 5));; esac
        v=HZ_MEM_GB_$H; need=${!v:-$need}
        wait_mem "$need"
        log "$TAG train start (workers 4, mem $(mem_avail_gb) GB)"
        python3 -m st_gat.train --selection kinematic --out "$OUT" > "$L/train_ego_v6_${TAG}.log" 2>&1
        rc=$?
        if [ $rc -ne 0 ]; then
            log "$TAG train (workers 4) rc=$rc -- retrying with --workers 0"
            wait_mem "$need"
            python3 -m st_gat.train --selection kinematic --workers 0 --out "$OUT" >> "$L/train_ego_v6_${TAG}.log" 2>&1
            rc=$?
        fi
        log "$TAG train rc=$rc"
        if [ $rc -ne 0 ]; then log "ABORT: $TAG training failed"; exit 1; fi
    fi
    python3 experiments/scripts/horizon_ablation_eval.py --horizon "$H" > "$L/horizon_ablation_eval_${TAG}.log" 2>&1
    log "$TAG eval rc=$?"
done
unset STGAT_OUTPUT_SEQ_LEN
python3 experiments/scripts/horizon_ablation_eval.py --report >> "$L/horizon_ablation_eval_report.log" 2>&1
log "report rc=$?"
log "ALLDONE"
