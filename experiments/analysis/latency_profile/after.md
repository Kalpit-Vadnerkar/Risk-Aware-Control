# Supervisor latency profile (after, split all, 29 trials, 1 process; fit batched, rollouts concurrent, early exit, NDT hold correct)

## Per call

| stage | calls / trial (median) | mean (ms) | max (ms) |
|---|---|---|---|
| channels | 441 | 1.0 | 2 |
| detect | 286 | 0.1 | 0 |
| effect | 7 | 0.1 | 1 |
| fit_all | 8 | 30.2 | 238 |
| hypotheses | 2 | 0.1 | 0 |
| live_prof | 2 | 23.7 | 253 |
| rollout | 13 | 1168.3 | 1453 |
| select | 8 | 0.0 | 1 |

## Counts and times (median / max over trials with a decision)

- models fitted per step: 20.00 / 20.00
- tau candidates per model: 30.00 / 30.00
- alarm -> side decided (s of data): 0.00 / 1.60
- alarm -> settled (s of data): 0.50 / 6.00
- hypotheses per decision: 7.00 / 8.00
- rollouts per decision: 12.00 / 16.00
- rollout wall per decision, serial: 12.03 / 20.76 s; with 6 workers: 2.66 / 4.00 s
- per rollout: 1.31 / 1.34 s
- fit_all per 0.1 s step: 0.01 / 0.09 s (mean per trial)
- channels per 0.1 s step: 0.00 / 0.00 s

## Budget: Autoware onset -> consequence on the same trial (s)

| trial | budget | alarm | side | settled | decision (6 workers) | response at (onset +) |
|---|---|---|---|---|---|---|
| lidar_extr_dy_all_10__goal_012__t3_20261129_2052 | 2.2 | 0.09 | 0.0 | 0.7 | 3.0 | 4.1 LATE |
| lidar_extr_dy_all_10__goal_007__t4_20261129_2202 | 2.8 | 0.0 | 0.0 | 0.7 | 1.7 | 2.7 |
| lidar_extr_yaw_all_50__goal_007__t2_20261129_213 | 4.0 | 0.32 | 0.0 | 0.5 | 3.0 | 4.2 LATE |
| imu_stuck__goal_007__t1_20261122_070856 | 5.9 | 2.51 | 0.0 | 0.5 | 2.7 | 6.0 LATE |
| lidar_extr_yaw_all_50__goal_012__t1_20261129_192 | 6.5 | 0.09 | 0.0 | 0.5 | 1.3 | 2.2 |
| imu_scale__goal_007__t1_20261122_063255 | 9.9 | 3.82 | 0.0 | 0.5 | 3.1 | 7.7 |
| lidar_extr_yaw_top_50__goal_012__t1_20261129_195 | 16.4 | 0.01 | 0.2 | 2.1 | 2.5 | 5.0 |
| imu_stuck__goal_012__t1_20261122_071259 | 26.9 | 6.6 | 0.0 | 0.5 | 3.1 | 10.5 |
| imu_scale__goal_012__t1_20261122_063652 | 29.2 | 20.5 | 0.0 | 0.5 | 2.8 | 24.1 |
| imu_sweep_stuck_ttt06__goal_012__t1_20261129_134 | 31.3 | 7.9 | 0.0 | 0.5 | 3.2 | 11.9 |
| lidar_extr_dy_all_10__goal_007__t1_20261129_1610 | 33.6 | 0.01 | 0.0 | 0.5 | 2.7 | 3.5 |
| imu_bias_008__goal_007__t1_20261122_055545 | 112.9 | 0.14 | 0.0 | 0.7 | 3.1 | 4.2 |
