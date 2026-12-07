#!/bin/bash
# 2026-12-07: supervisor latency before / after the speed-ups, same trials, one process each, run after
# the evaluation chain so the machine is otherwise idle. Log: experiments/analysis/_logs/latency_compare.log
set -u
cd "$(dirname "$0")/../.."
S=experiments/scripts
while systemctl --user is-active --quiet hold-correct2; do sleep 60; done
python3 $S/latency_profile.py --split all --loop-fit --staged --tag before | tail -30
python3 $S/latency_profile.py --split all --hold-correct --tag after | tail -30
echo "=== DONE $(date)"
