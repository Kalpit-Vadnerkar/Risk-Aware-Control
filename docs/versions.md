# Framework versions

One entry per version of the fault-to-response framework: what changed, why, and what was
re-checked. Files keep their names across versions. The exact file contents of each frozen
version are pinned (sha256 + commit) in `experiments/configs/framework_freeze.json`
(`python3 experiments/scripts/freeze.py history`). Results scored on a frozen version are
reported beside a later version's, never replaced by them.

How to make a change:
1. Edit the files and test the change (offline replay, `replay_core.py` on the live trials).
2. Commit.
3. `python3 experiments/scripts/freeze.py freeze --version <next> --note "<one line>"`, then commit
   the record.
4. Add the entry below.

Older evaluators keep their own records: v1 rules in `docs/framework_eval_freeze.md`
(2026-11-30); v2 in `experiments/configs/framework_eval_v2_freeze.json` (2026-12-04, IMU sweep).
`framework_eval_v2.py`, `framework_offline_eval.py` and `predict_imu_sweep.py` stay as they were
frozen for v2. Later versions only patch values at run time.

## v3.1 (2026-12-11): conformal alarm thresholds

Frozen 2026-12-11 at commit d0e506d (`experiments/configs/framework_freeze.json`; `freeze.py check`).

- **Change.** Alarm thresholds for C₁, K₁, Y₁ are set by split conformal prediction on fault-free
  driving instead of 1.2 × the largest value seen on 6 nominal drives.
  - Thresholds: 0.248°, 1.869°, 0.131 m (were 0.298°, 1.222°, 0.142 m).
  - Calibration: 12 571 one-second blocks from 143 drives; α = 0.0003 per second, so ≤ 0.024 % of
    fault-free seconds raise an alarm.
  - The release rule uses the same band, since it reads the same floors.
- **Where.** `conformal_floors.py` (fit, `apply()`, `restore()`) and
  `configs/framework_eval_floors_conformal.json`. `explain_v3s.py` calls `apply()` at import, so the
  offline evaluator, `supervisor_core` and the live node all use v3.1.
  `conformal_floors.restore()` switches back to the v3 thresholds for comparisons.
- **Why.** The old rule had no stated false-alarm rate and rested on 16 minutes of driving.
- **Checked** (`findings.md` §5, "Conformal alarm thresholds, v3.1"):
  - 0 exceedances on 2 115 held-out fault-free seconds.
  - On all 141 scored fault trials, detection is never later than v3 and there are 0 pre-onset alarms.
  - Offline evaluator on the 54 live fault trials: the same decision as v3 on every trial.
  - Live code path (`replay_core.py`, all 60 live trials): same faulty sensor on all 54 fault trials,
    alarm earlier on 15, otherwise equal up to the replay's 0.1 s step phase; 0 alarms on the 6 fault-free drives.
  - Out-of-library: 94.5 % right sensor, unchanged.
- **Not changed.** Error models, twin, decision rule, response.

## v3 (2026-12-05 → 12-10): per-sensor error models, identified twin, live supervisor

- Witness residuals C, K (slip-aware), Y. Per-sensor error models with BIC selection and a free-curve
  fallback. A twin of the stack identified from fault-free driving. The live supervisor and relays.
- Changes during the live phase, each in the commit log and findings §5:
  - act-first NDT hold-out (12-07);
  - release on evidence (12-09);
  - stop needs evidence from the plausible set, not from futures (12-10);
  - re-arm after an NDT loss and NDT-lost detection while the gap is open (12-10).
- Scored live: 54 fault trials + 6 fault-free (`paper_results/results.md`).

## v2 (2026-12-03): BIC model selection, hold-out at the alarm

- One BIC test over gyro / NDT fault models; hold-out at the alarm; real stop profiles. Frozen for
  the IMU sweep (2026-12-04).

## v1 (2026-11-30): rule-based attribution

- Fixed attribution rules (`classify()`), the 1.2 × nominal-max floors, monitor / correct / stop.
