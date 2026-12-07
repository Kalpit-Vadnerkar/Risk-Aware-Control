#!/bin/bash
# 2026-12-07: v3 with the NDT hold-out as a correction (act first, verify after) vs drop, same code
# (batched fit, explicit tie-break), identified_planned twin, recorded and live information; then the
# shadow replay (live timing, concurrent rollout schedule) for both. Log: experiments/analysis/_logs/hold_correct.log
set -u
cd "$(dirname "$0")/../.."
S=experiments/scripts
for hc in "" "--hold-correct"; do
  for li in "" "--live-info"; do
    for sp in dev heldout; do
      echo "=== v3 $sp $li $hc $(date)"
      python3 $S/framework_eval_v3.py --plant identified_planned --split $sp --jobs 6 $li $hc | tail -3
    done
  done
done
for hc in "" "--hold-correct"; do
  echo "=== replay $hc $(date)"
  python3 $S/live_shadow_replay.py --split all --jobs 6 --pool 6 $hc --tag _v2sched | tail -12
done
echo "=== DONE $(date)"
