# Framework offline evaluator: frozen rules (2026-11-30)

`experiments/scripts/framework_offline_eval.py` at the commit that adds this file is the
evaluator that scores held-out data. Do not change its rules, constants or floors before
scoring the held-out set below. A change after that is a new version: say so, and rescore
dev and held-out together.

## What is frozen

- **Nominal floors:** `experiments/configs/framework_eval_floors.json`, computed from the 6
  nominal trials cached on 2026-11-30 (goal_007 and goal_012, t1–t3).
  - |R1| 0.30°, |L1| 0.14 m, |β| 1.33° (each 1.2 × the nominal max).
  - Reference lost: 0.5 s of NDT silence while moving (the nominal max gap is 0.1 s).
  - Frozen gyro: 1 s raw std below 5.5e-7 rad/s, 1 % of the nominal minimum.
- **Constants:**
  - `EVID_S` 2.0, `ACT_S` 0.3, `HORIZON_S` 60, `STOP_DECEL` 2.5, `MAX_EVID_S` 6.0;
  - `K_MIN` 0.1, `CORR_MIN` 0.5, `STEADY_FRAC` 0.3, `LOST_S` 0.5, `LOST_X` 3.0.
- **Attribution rules,** in `classify()` order:
  1. β → NDT yaw;
  2. quick or β-confirmed heading plateau → NDT yaw;
  3. sideways jump with no heading growth → NDT lateral;
  4. raw gyro frozen while moving → stuck;
  5. residual back under the floor → unconfirmed (monitor only);
  6. scale (needs k > 0.1, corr(g, w) > 0.5 and an identifiable yaw rate) versus bias. At low
     yaw rate a bias call needs a steady residual.
- **Channels:** consistency (R1 / L1) and reference lost (NDT silent). A reference-lost
  detection has nothing to size or correct: the framework predicts dead reckoning and
  monitors or stops.
- **Responses:** monitor if predicted safe, else correct if predicted safe, else stop.
  Correction is not available for reference lost.

## Held-out set

These trials were never used to tune a rule. They are listed in
`experiments/configs/framework_eval_heldout.json`:

- every LiDAR trial collected after the 2026-11-29 screen: the moving-onset replication,
  29 fault trials, plus 6 relay-nominal controls;
- every IMU trial from a campaign not in `IMU_CAMPAIGNS`: the IMU sweep, not yet collected.

Score them with `framework_offline_eval.py --split heldout`.

## Exposure, stated honestly

During development, one run on 2026-11-30 accidentally included the LiDAR replication
trials, before the split existed. Only its aggregate summary was looked at:

- detected 47/56;
- consequences prevented 4/13 under those earlier rules.

No per-trial row of the replication was read. The rule changes made after that run were each
motivated by a named dev trial:

| Rule | Dev trials that motivated it |
|---|---|
| steadiness, k > 0 | the IMU bias trials |
| identifiability | imu_scale goal_012 t2/t3 |
| unconfirmed, corr(g, w) | lidar_decim_all_005 |
| raw frozen-gyro test | imu_sweep_stuck_straight t1 |

## Dev results with the frozen rules

| | IMU (31 fault trials) | LiDAR (27 fault trials) |
|---|---|---|
| Detected | 31/31 (median 1.21 s after onset) | 18/18 manifested; 9 undetected faults left no trace or happened while parked |
| Predicted consequential yes/no matches the trial | 30/30 | 10/10 |
| Consequences prevented / caused | 17/17 / 0 | 3/3 / 0 |
| Acted on a harmless trial | 0 | 1 (correction of a real 0.3 m offset) |
| Pre-onset false alarms | 0 | 0 |

- **Reference lost** caught 3 dev trials: range 8 m, delay top, and extr_yaw_top_50. In the
  last one NDT went silent before the heading step was confirmed, so the framework stopped
  and the consequence was prevented.
