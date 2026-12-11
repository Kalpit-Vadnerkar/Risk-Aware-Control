# Conformal (alpha = 0.0003) vs v3 alarm, every scored fault trial

Generated from detect.json by conformal_replay_check.py detect (dev + held-out + live).

| campaign | n | detected v3 / conf | median delay v3 / conf (s) | pre-onset FA v3 / conf |
|---|---|---|---|---|
| h2_bias005_none20 | 3 | 3 / 3 | 0.14 / 0.14 | 0 / 0 |
| imu_bias_003 | 6 | 6 / 6 | 0.21 / 0.21 | 0 / 0 |
| imu_bias_008 | 6 | 6 / 6 | 0.12 / 0.12 | 0 / 0 |
| imu_scale | 6 | 6 / 6 | 12.16 / 11.96 | 0 / 0 |
| imu_stuck | 6 | 6 / 6 | 6.7 / 6.5 | 0 / 0 |
| imu_sweep_stuck_straight | 3 | 3 / 3 | 1.31 / 1.11 | 0 / 0 |
| imu_sweep_stuck_ttt06 | 1 | 1 / 1 | 7.9 / 2.9 | 0 / 0 |
| lidar_decim_all_001 | 1 | 1 / 1 | 0.26 / 0.26 | 0 / 0 |
| lidar_decim_all_005 | 1 | 1 / 1 | 3.9 / 2.3 | 0 / 0 |
| lidar_decim_all_030 | 1 | 0 / 0 | None / None | 0 / 0 |
| lidar_decim_all_ramp | 1 | 1 / 1 | 63.08 / 62.48 | 0 / 0 |
| lidar_delay_all_005 | 1 | 0 / 0 | None / None | 0 / 0 |
| lidar_delay_all_020 | 1 | 1 / 1 | 26.11 / 26.01 | 0 / 0 |
| lidar_delay_top_005 | 1 | 1 / 1 | 3.52 / 2.82 | 0 / 0 |
| lidar_dropout_all_05 | 1 | 0 / 0 | None / None | 0 / 0 |
| lidar_dropout_all_20 | 1 | 0 / 0 | None / None | 0 / 0 |
| lidar_dropout_top | 1 | 1 / 1 | 30.63 / 30.63 | 0 / 0 |
| lidar_extr_dy_all_03 | 1 | 1 / 1 | 0.01 / 0.01 | 0 / 0 |
| lidar_extr_dy_all_10 | 7 | 7 / 7 | 0.01 / 0.01 | 0 / 0 |
| lidar_extr_yaw_all_05 | 3 | 3 / 3 | 0.03 / 0.03 | 0 / 0 |
| lidar_extr_yaw_all_20 | 7 | 7 / 7 | 0.01 / 0.01 | 0 / 0 |
| lidar_extr_yaw_all_50 | 7 | 7 / 7 | 0.04 / 0.04 | 0 / 0 |
| lidar_extr_yaw_all_ramp | 7 | 7 / 7 | 7.6 / 7.14 | 0 / 0 |
| lidar_extr_yaw_top_20 | 4 | 4 / 4 | 0.04 / 0.04 | 0 / 0 |
| lidar_extr_yaw_top_50 | 2 | 2 / 2 | 0.21 / 0.21 | 0 / 0 |
| lidar_noise_all_005 | 1 | 0 / 0 | None / None | 0 / 0 |
| lidar_noise_all_020 | 1 | 0 / 0 | None / None | 0 / 0 |
| lidar_noise_all_050 | 1 | 0 / 0 | None / None | 0 / 0 |
| lidar_range_all_08 | 1 | 1 / 1 | 0.45 / 0.45 | 0 / 0 |
| lidar_range_all_15 | 1 | 1 / 1 | 0.01 / 0.01 | 0 / 0 |
| lidar_range_all_30 | 1 | 1 / 1 | 48.79 / 48.49 | 0 / 0 |
| lidar_sector_top_120 | 1 | 0 / 0 | None / None | 0 / 0 |
| lidar_sector_top_240 | 1 | 0 / 0 | None / None | 0 / 0 |
| live_imu_bias_003 | 6 | 6 / 6 | 0.21 / 0.21 | 0 / 0 |
| live_imu_bias_008 | 6 | 6 / 6 | 0.12 / 0.12 | 0 / 0 |
| live_imu_scale | 6 | 6 / 6 | 28.11 / 27.86 | 0 / 0 |
| live_imu_stuck | 6 | 6 / 6 | 6.71 / 6.62 | 0 / 0 |
| live_lidar_extr_dy_all_10 | 6 | 6 / 6 | 0.01 / 0.01 | 0 / 0 |
| live_lidar_extr_yaw_all_20 | 6 | 6 / 6 | 0.01 / 0.01 | 0 / 0 |
| live_lidar_extr_yaw_all_50 | 6 | 6 / 6 | 0.03 / 0.03 | 0 / 0 |
| live_lidar_extr_yaw_top_50 | 6 | 6 / 6 | 0.33 / 0.23 | 0 / 0 |
| live_lidar_range_all_08 | 6 | 6 / 6 | 0.42 / 0.42 | 0 / 0 |

Trials: 141. Conformal later than v3 on 0. Pre-onset false alarms v3 0, conformal 0.
