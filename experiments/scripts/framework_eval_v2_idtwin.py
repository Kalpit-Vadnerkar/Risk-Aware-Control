#!/usr/bin/env python3
"""framework_eval_v2 (frozen, NOT edited) re-scored on the identified twin (2026-12-05).

The fair ablation for v3: same twin for both. Runs v2's own main() with
  - twin_v3.use_plant('identified_planned') installed before the pool forks,
  - v2's plan_windows wrapped to add the gyro substitute windows (twin_v3 'subst') wherever v2
    holds out or corrects the gyro, exactly as framework_eval_v3 does, so v2 gets the same
    imperfect substitute rather than a perfect gyro,
  - outputs redirected to experiments/analysis/framework_eval/v2_idtwin/ (the frozen v2 outputs
    are never overwritten).
  python3 framework_eval_v2_idtwin.py --split dev|heldout [--jobs 6]
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import framework_eval_v2 as V  # noqa: E402
import twin_v3 as TW           # noqa: E402

V.OUT = os.path.join(V.OUT, 'v2_idtwin')
os.makedirs(V.OUT, exist_ok=True)
TW.use_plant('identified_planned')
_orig_plan = V.plan_windows


def plan_windows(wins, hold_side, t_hold, action, t_r, est=None):
    out = _orig_plan(wins, hold_side, t_hold, action, t_r, est)
    if action == 'none':
        return out
    end_hold = t_r if action in ('monitor', 'correct') else float('inf')
    corr_side = None if action != 'correct' or est is None else ('ndt' if est['kind'] == 'ndt' else 'gyro')
    subs = []
    if hold_side == 'gyro' and t_hold is not None:
        subs.append((t_hold, end_hold if corr_side != 'gyro' else 1e12))
    if corr_side == 'gyro':
        subs.append((t_r, 1e12))
    return out + [{'kind': 'subst', 'on': a, 'off': min(b, 1e12)} for a, b in subs if b > a]


V.plan_windows = plan_windows

if __name__ == '__main__':
    V.main()
