#!/bin/bash
# 2026-12-07: supervisor latency before / after the speed-ups, same trials, one process each, run after
# the evaluation chain so the machine is otherwise idle. Log: experiments/analysis/_logs/latency_compare.log
set -u
cd "$(dirname "$0")/../.."
S=experiments/scripts
python3 $S/latency_profile.py --split all --every 3 --loop-fit --staged --tag before | tail -30
python3 $S/latency_profile.py --split all --every 3 --hold-correct --tag after | tail -30
echo "=== v3 + guard on release only $(date)"
for li in "" "--live-info"; do for sp in dev heldout; do
  python3 $S/framework_eval_v3.py --plant identified_planned --split $sp --jobs 6 --hold-correct --guard-release 0.08 $li | tail -3
done; done
echo "=== replay hold-correct + guard-release $(date)"
python3 $S/live_shadow_replay.py --split all --jobs 6 --pool 6 --hold-correct --guard-release 0.08 --tag _v2sched | tail -12
echo "=== DONE $(date)"
