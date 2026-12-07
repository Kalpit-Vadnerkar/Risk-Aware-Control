# Twin horizon check (review notes, section 7)

Source: saved v2 results (dev + held-out), no new simulation. Times in s after the final decision.

- predicted (estimated fault) rollouts that end consequential: 70; violation after decision: median 4.8, p90 22.2, p99 39.5, max 39.5; before decision 0; later than 10 s 24, 20 s 8, 30 s 6
- counterfactual (true fault) rollouts that end consequential: 53; violation after decision: median 2.4, p90 18.3, p99 39.0, max 39.5; before decision 0; later than 10 s 10, 20 s 4, 30 s 3

Rollouts violating more than 10 s after the decision:

| source | trial | model | response | violation after decision (s) |
|---|---|---|---|---|
| pred | imu_bias_008__goal_007__t3_20261122_062002 | bias | none | 39.5 |
| pred | imu_bias_008__goal_007__t3_20261122_062002 | bias | monitor | 39.5 |
| cf | imu_bias_008__goal_007__t3_20261122_062002 | true | monitor | 39.5 |
| pred | lidar_extr_dy_all_03__goal_007__t1_20261129_160552 | ndt_lat | none | 38.6 |
| pred | lidar_extr_dy_all_03__goal_007__t1_20261129_160552 | ndt_lat | monitor | 38.6 |
| cf | lidar_extr_dy_all_03__goal_007__t1_20261129_160552 | true | monitor | 38.6 |
| pred | lidar_extr_dy_all_10__goal_007__t1_20261129_161043 | ndt_lat | none | 32.7 |
| pred | lidar_extr_dy_all_10__goal_007__t1_20261129_161043 | ndt_lat | monitor | 32.7 |
| cf | lidar_extr_dy_all_10__goal_007__t1_20261129_161043 | true | monitor | 32.7 |
| pred | imu_sweep_stuck_ttt06__goal_012__t1_20261129_134730 | frozen | none | 22.2 |
| pred | imu_sweep_stuck_ttt06__goal_012__t1_20261129_134730 | frozen | monitor | 22.2 |
| cf | imu_sweep_stuck_ttt06__goal_012__t1_20261129_134730 | true | monitor | 21.6 |
| pred | imu_stuck__goal_012__t1_20261122_071259 | frozen | none | 19.1 |
| pred | imu_stuck__goal_012__t1_20261122_071259 | frozen | monitor | 19.1 |
| cf | imu_stuck__goal_012__t1_20261122_071259 | true | monitor | 19.1 |
| pred | imu_stuck__goal_012__t2_20261122_072140 | frozen | none | 18.7 |
| pred | imu_stuck__goal_012__t2_20261122_072140 | frozen | monitor | 18.7 |
| cf | imu_stuck__goal_012__t2_20261122_072140 | true | monitor | 18.4 |
| cf | imu_stuck__goal_012__t3_20261122_072938 | true | monitor | 17.8 |
| pred | imu_stuck__goal_012__t3_20261122_072938 | frozen | none | 17.5 |
| pred | imu_stuck__goal_012__t3_20261122_072938 | frozen | monitor | 17.5 |
| pred | lidar_extr_yaw_top_50__goal_007__t1_20261129_161932 | ndt_lost | none | 17.4 |
| pred | lidar_extr_yaw_top_50__goal_007__t1_20261129_161932 | ndt_lost | correct | 17.4 |
| pred | lidar_extr_yaw_all_ramp__goal_007__t2_20261129_214234 | ndt_lat | none | 17.0 |
| pred | lidar_extr_yaw_all_ramp__goal_007__t2_20261129_214234 | ndt_lat | monitor | 17.0 |
| cf | imu_sweep_stuck_straight__goal_007__t2_20261129_140259 | true | monitor | 12.8 |
| cf | imu_sweep_stuck_straight__goal_007__t3_20261129_140737 | true | monitor | 12.8 |
| pred | imu_sweep_stuck_straight__goal_007__t1_20261129_135734 | frozen | monitor | 11.9 |
| pred | imu_sweep_stuck_straight__goal_007__t3_20261129_140737 | frozen | monitor | 11.9 |
| cf | imu_sweep_stuck_straight__goal_007__t1_20261129_135734 | true | monitor | 11.8 |
| pred | imu_sweep_stuck_straight__goal_007__t2_20261129_140259 | frozen | monitor | 11.8 |
| pred | imu_sweep_stuck_straight__goal_007__t1_20261129_135734 | frozen | none | 11.3 |
| pred | imu_sweep_stuck_straight__goal_007__t3_20261129_140737 | frozen | none | 11.1 |
| pred | imu_sweep_stuck_straight__goal_007__t2_20261129_140259 | frozen | none | 11.0 |

## Choice with a shorter horizon

Choice re-derived with rollouts cut at H s after the decision; outcome judged on the full 60 s.

| H (s) | choice changed | stop / correct / monitor | consequences prevented (of Autoware-consequential, twin-faithful) | caused |
|---|---|---|---|---|
| 3 | 23/66 | 0 / 6 / 60 | 7/30 | 0 |
| 5 | 14/66 | 0 / 15 / 51 | 14/30 | 0 |
| 10 | 11/66 | 0 / 18 / 48 | 17/30 | 0 |
| 15 | 8/66 | 0 / 21 / 45 | 20/30 | 0 |
| 20 | 3/66 | 1 / 25 / 40 | 24/30 | 0 |
| 30 | 2/66 | 1 / 26 / 39 | 25/30 | 0 |
| 60 | 0/66 | 1 / 28 / 37 | 27/30 | 0 |
