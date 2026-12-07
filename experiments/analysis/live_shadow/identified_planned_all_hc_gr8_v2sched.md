# Live supervisor, shadow replay (identified_planned, rollout pool 6)

Recorded trials streamed through `supervisor_core.py` (the code the live node runs), scored in the twin against the true fault. "offline v3" is framework_eval_v3 with the same plant and --live-info.

| trial | Autoware | detect (s) | side | choice | latency (s) | outcome: offline timing / live timing | offline v3 choice -> outcome |
|---|---|---|---|---|---|---|---|
| h2_bias005_none20 goal_007 t1_20261129_141236 | ok (0.95 m) | 0.14 | gyro | correct | 3.5 | ok (0.07 m) / ok (0.07 m) | - -> – |
| h2_bias005_none20 goal_007 t2_20261129_141732 | ok (1.03 m) | 0.14 | gyro | correct | 3.3 | ok (0.08 m) / ok (0.08 m) | - -> – |
| h2_bias005_none20 goal_007 t3_20261129_142222 | ok (0.95 m) | 0.10 | gyro | correct | 3.5 | ok (0.08 m) / ok (0.08 m) | - -> – |
| imu_bias_003 goal_007 t1_20261122_051305 | ok (0.54 m) | 0.25 | gyro | correct | 3.4 | ok (0.16 m) / ok (0.16 m) | - -> – |
| imu_bias_003 goal_007 t2_20261122_052425 | ok (0.53 m) | 0.24 | gyro | correct | 3.4 | ok (0.18 m) / ok (0.18 m) | - -> – |
| imu_bias_003 goal_007 t3_20261122_053747 | ok (0.53 m) | 0.20 | gyro | correct | 3.4 | ok (0.19 m) / ok (0.19 m) | - -> – |
| imu_bias_003 goal_012 t1_20261122_051725 | ok (0.39 m) | 0.22 | gyro | correct | 4.2 | ok (0.15 m) / ok (0.15 m) | - -> – |
| imu_bias_003 goal_012 t2_20261122_052920 | ok (0.39 m) | 0.22 | gyro | correct | 4.2 | ok (0.16 m) / ok (0.16 m) | - -> – |
| imu_bias_003 goal_012 t3_20261122_054716 | ok (0.39 m) | 0.21 | gyro | correct | 4.1 | ok (0.15 m) / ok (0.15 m) | - -> – |
| imu_bias_008 goal_007 t1_20261122_055545 | ok (0.22 m) | 0.14 | gyro | correct | 3.3 | ok (0.12 m) / ok (0.12 m) | - -> – |
| imu_bias_008 goal_007 t2_20261122_060917 | CONSEQ@11.4 | 0.13 | gyro | correct | 3.3 | ok (0.22 m) / ok (0.22 m) | - -> – |
| imu_bias_008 goal_007 t3_20261122_062002 | CONSEQ@41.3 | 0.05 | gyro | correct | 3.4 | ok (0.27 m) / ok (0.27 m) | - -> – |
| imu_bias_008 goal_012 t1_20261122_060329 | ok (0.97 m) | 0.10 | gyro | correct | 3.4 | ok (0.22 m) / ok (0.22 m) | - -> – |
| imu_bias_008 goal_012 t2_20261122_061346 | ok (1.03 m) | 0.14 | gyro | correct | 3.4 | ok (0.20 m) / ok (0.20 m) | - -> – |
| imu_bias_008 goal_012 t3_20261122_062630 | ok (0.98 m) | 0.11 | gyro | correct | 3.4 | ok (0.22 m) / ok (0.22 m) | - -> – |
| imu_scale goal_007 t1_20261122_063255 | CONSEQ@9.9 | 3.82 | gyro | correct | 3.2 | ok (0.37 m) / ok (0.37 m) | - -> – |
| imu_scale goal_007 t2_20261122_064105 | CONSEQ@8.6 | 2.76 | gyro | correct | 3.2 | ok (0.38 m) / ok (0.38 m) | - -> – |
| imu_scale goal_007 t3_20261122_064958 | CONSEQ@8.8 | 3.24 | gyro | correct | 3.2 | ok (0.11 m) / ok (0.11 m) | - -> – |
| imu_scale goal_012 t1_20261122_063652 | CONSEQ@29.2 | 20.50 | gyro | correct | 3.0 | ok (0.13 m) / ok (0.13 m) | - -> – |
| imu_scale goal_012 t2_20261122_064449 | CONSEQ@43.7 | 35.23 | gyro | correct | 2.9 | ok (0.15 m) / ok (0.15 m) | - -> – |
| imu_scale goal_012 t3_20261122_070401 | CONSEQ@29.9 | 21.21 | gyro | correct | 3.0 | ok (0.14 m) / ok (0.14 m) | - -> – |
| imu_stuck goal_007 t1_20261122_070856 | CONSEQ@5.9 | 2.51 | gyro | correct | 2.8 | ok (0.29 m) / ok (0.29 m) | - -> – |
| imu_stuck goal_007 t2_20261122_071728 | CONSEQ@41.3 | 37.34 | gyro | correct | 2.5 | ok (0.30 m) / ok (0.30 m) | - -> – |
| imu_stuck goal_007 t3_20261122_072607 | CONSEQ@6.0 | 1.31 | gyro | correct | 3.3 | ok (0.29 m) / ok (0.29 m) | - -> – |
| imu_stuck goal_012 t1_20261122_071259 | CONSEQ@26.9 | 6.60 | gyro | correct | 3.3 | ok (0.28 m) / ok (0.28 m) | - -> – |
| imu_stuck goal_012 t2_20261122_072140 | CONSEQ@26.7 | 6.80 | gyro | correct | 3.3 | ok (0.45 m) / ok (0.45 m) | - -> – |
| imu_stuck goal_012 t3_20261122_072938 | CONSEQ@25.9 | 7.21 | gyro | correct | 3.3 | ok (0.46 m) / ok (0.46 m) | - -> – |
| imu_sweep_stuck_straight goal_007 t1_20261129_13 | ok (0.36 m) | -44.09 | steer | none | – | ok (0.36 m) / ok (0.36 m) | - -> – |
| imu_sweep_stuck_straight goal_007 t2_20261129_14 | CONSEQ@18.8 | 1.35 | gyro | correct | 3.5 | ok (0.08 m) / ok (0.08 m) | - -> – |
| imu_sweep_stuck_straight goal_007 t3_20261129_14 | CONSEQ@19.1 | 1.32 | gyro | correct | 3.5 | ok (0.12 m) / ok (0.12 m) | - -> – |
| imu_sweep_stuck_ttt06 goal_012 t1_20261129_13473 | CONSEQ@31.3 | 7.90 | gyro | correct | 3.4 | ok (0.46 m) / ok (0.46 m) | - -> – |
| lidar_decim_all_001 goal_007 t1_20261129_164736 | ok (0.08 m) | 0.26 | ndt | - | – | – / – | - -> – |
| lidar_decim_all_005 goal_007 t1_20261129_164337 | ok (0.05 m) | 3.90 | ndt | - | – | – / – | - -> – |
| lidar_decim_all_030 goal_007 t1_20261129_163852 | ok (0.05 m) | – | - | - | – | – / – | - -> – |
| lidar_decim_all_ramp goal_007 t1_20261129_175238 | ok (0.08 m) | 63.08 | gyro | - | – | – / – | - -> – |
| lidar_delay_all_005 goal_007 t1_20261129_173250 | ok (0.09 m) | 60.05 | ndt | - | – | – / – | - -> – |
| lidar_delay_all_020 goal_007 t1_20261129_173740 | ok (0.26 m) | 26.11 | ndt | - | – | – / – | - -> – |
| lidar_delay_top_005 goal_007 t1_20261129_174226 | ok (0.11 m) | 3.52 | ndt | monitor | 1.4 | ok (0.11 m) / ok (0.11 m) | - -> – |
| lidar_dropout_all_05 goal_007 t1_20261129_162907 | ok (0.06 m) | – | - | - | – | – / – | - -> – |
| lidar_dropout_all_20 goal_007 t1_20261129_163402 | ok (0.05 m) | – | - | - | – | – / – | - -> – |
| lidar_dropout_top goal_007 t1_20261129_162419 | ok (0.12 m) | 30.63 | ndt | - | – | – / – | - -> – |
| lidar_extr_dy_all_03 goal_007 t1_20261129_160552 | ok (0.37 m) | 0.01 | ndt | correct | 2.9 | ok (0.12 m) / ok (0.12 m) | - -> – |
| lidar_extr_dy_all_10 goal_007 t1_20261129_161043 | CONSEQ@33.6 | 0.01 | ndt | correct | 2.9 | ok (0.17 m) / ok (0.17 m) | - -> – |
| lidar_extr_dy_all_10 goal_007 t2_20261129_215510 | CONSEQ@2.7 | 0.04 | ndt | correct | 3.2 | ok (0.19 m) / ok (0.19 m) | - -> – |
| lidar_extr_dy_all_10 goal_007 t3_20261129_215854 | CONSEQ@2.8 | 0.01 | ndt | correct | 3.2 | ok (0.19 m) / ok (0.19 m) | - -> – |
| lidar_extr_dy_all_10 goal_007 t4_20261129_220238 | CONSEQ@2.8 | 0.00 | ndt | correct | 1.8 | ok (0.18 m) / ok (0.18 m) | - -> – |
| lidar_extr_dy_all_10 goal_012 t1_20261129_204029 | CONSEQ@2.0 | 0.06 | ndt | correct | 3.1 | ok (0.28 m) / ok (0.28 m) | - -> – |
| lidar_extr_dy_all_10 goal_012 t2_20261129_204624 | CONSEQ@2.0 | 0.01 | ndt | correct | 3.1 | ok (0.35 m) / ok (0.35 m) | - -> – |
| lidar_extr_dy_all_10 goal_012 t3_20261129_205211 | CONSEQ@2.2 | 0.09 | ndt | correct | 3.1 | ok (0.36 m) / ok (0.36 m) | - -> – |
| lidar_extr_yaw_all_05 goal_007 t1_20261129_15574 | ok (0.12 m) | 0.02 | ndt | monitor | 1.4 | ok (0.21 m) / ok (0.21 m) | - -> – |
| lidar_extr_yaw_all_05 goal_012 t2_20261129_19002 | ok (0.13 m) | 0.03 | ndt | monitor | 1.4 | ok (0.17 m) / ok (0.17 m) | - -> – |
| lidar_extr_yaw_all_05 goal_012 t3_20261129_19062 | ok (0.11 m) | 0.02 | ndt | correct | 4.3 | ok (0.14 m) / ok (0.14 m) | - -> – |
| lidar_extr_yaw_all_20 goal_007 t1_20261129_15300 | ok (0.44 m) | 0.03 | ndt | monitor | 1.4 | ok (0.26 m) / ok (0.28 m) | - -> – |
| lidar_extr_yaw_all_20 goal_007 t2_20261129_21183 | ok (0.41 m) | 0.01 | ndt | monitor | 1.4 | ok (0.31 m) / ok (0.30 m) | - -> – |
| lidar_extr_yaw_all_20 goal_007 t3_20261129_21225 | ok (0.41 m) | 0.00 | ndt | monitor | 1.4 | ok (0.31 m) / ok (0.30 m) | - -> – |
| lidar_extr_yaw_all_20 goal_007 t4_20261129_21264 | ok (0.37 m) | 0.01 | ndt | monitor | 1.4 | ok (0.28 m) / ok (0.29 m) | - -> – |
| lidar_extr_yaw_all_20 goal_012 t1_20261129_18290 | ok (0.44 m) | 0.03 | ndt | monitor | 2.8 | ok (0.37 m) / ok (0.33 m) | - -> – |
| lidar_extr_yaw_all_20 goal_012 t3_20261129_19173 | ok (0.37 m) | 0.06 | ndt | monitor | 1.4 | ok (0.29 m) / ok (0.30 m) | - -> – |
| lidar_extr_yaw_all_20 goal_012 t5_20261129_20101 | ok (0.37 m) | 0.01 | ndt | monitor | 1.4 | ok (0.28 m) / ok (0.29 m) | - -> – |
| lidar_extr_yaw_all_50 goal_007 t1_20261129_16015 | CONSEQ@3.4 | 0.03 | ndt | correct | 1.8 | ok (0.22 m) / ok (0.22 m) | - -> – |
| lidar_extr_yaw_all_50 goal_007 t2_20261129_21305 | CONSEQ@4.0 | 0.32 | ndt | correct | 3.2 | ok (0.17 m) / ok (0.17 m) | - -> – |
| lidar_extr_yaw_all_50 goal_007 t3_20261129_21344 | CONSEQ@3.7 | 0.00 | ndt | correct | 1.8 | ok (0.22 m) / ok (0.22 m) | - -> – |
| lidar_extr_yaw_all_50 goal_007 t4_20261129_21383 | CONSEQ@3.6 | 0.06 | ndt | correct | 1.8 | ok (0.21 m) / ok (0.21 m) | - -> – |
| lidar_extr_yaw_all_50 goal_012 t1_20261129_19235 | CONSEQ@6.5 | 0.09 | ndt | correct | 1.8 | ok (0.17 m) / ok (0.18 m) | - -> – |
| lidar_extr_yaw_all_50 goal_012 t2_20261129_19282 | CONSEQ@2.7 | 0.03 | ndt | correct | 2.2 | ok (0.17 m) / ok (0.14 m) | - -> – |
| lidar_extr_yaw_all_50 goal_012 t3_20261129_19321 | CONSEQ@2.9 | 0.02 | ndt | correct | 2.2 | ok (0.17 m) / ok (0.15 m) | - -> – |
| lidar_extr_yaw_all_ramp goal_007 t1_20261129_174 | ok (0.67 m) | 7.17 | ndt | correct | 2.8 | ok (0.18 m) / ok (0.18 m) | - -> – |
| lidar_extr_yaw_all_ramp goal_007 t2_20261129_214 | ok (0.70 m) | 8.24 | ndt | correct | 2.8 | ok (0.17 m) / ok (0.17 m) | - -> – |
| lidar_extr_yaw_all_ramp goal_007 t3_20261129_214 | ok (0.69 m) | 7.60 | ndt | correct | 2.8 | ok (0.15 m) / ok (0.15 m) | - -> – |
| lidar_extr_yaw_all_ramp goal_007 t4_20261129_215 | ok (0.67 m) | 5.36 | ndt | correct | 2.8 | ok (0.15 m) / ok (0.15 m) | - -> – |
| lidar_extr_yaw_all_ramp goal_012 t1_20261129_201 | ok (0.16 m) | 8.50 | ndt | correct | 2.8 | ok (0.11 m) / ok (0.11 m) | - -> – |
| lidar_extr_yaw_all_ramp goal_012 t2_20261129_202 | ok (0.15 m) | 7.14 | ndt | correct | 2.8 | ok (0.08 m) / ok (0.08 m) | - -> – |
| lidar_extr_yaw_all_ramp goal_012 t3_20261129_203 | ok (0.16 m) | 8.41 | ndt | correct | 2.8 | ok (0.11 m) / ok (0.11 m) | - -> – |
| lidar_extr_yaw_top_20 goal_007 t1_20261129_16153 | ok (0.38 m) | 0.03 | ndt | monitor | 1.4 | ok (0.31 m) / ok (0.31 m) | - -> – |
| lidar_extr_yaw_top_20 goal_012 t1_20261129_19362 | ok (0.40 m) | 0.06 | ndt | correct | 3.5 | ok (0.19 m) / ok (0.19 m) | - -> – |
| lidar_extr_yaw_top_20 goal_012 t2_20261129_19431 | ok (0.39 m) | 0.06 | ndt | monitor | 1.4 | ok (0.32 m) / ok (0.33 m) | - -> – |
| lidar_extr_yaw_top_20 goal_012 t3_20261129_19495 | ok (0.36 m) | 0.02 | ndt | monitor | 1.4 | ok (0.29 m) / ok (0.30 m) | - -> – |
| lidar_extr_yaw_top_50 goal_007 t1_20261129_16193 | CONSEQ@3.9 | 0.41 | ndt | monitor | 1.4 | CONSEQ@3.9 / CONSEQ@3.9 | - -> – |
| lidar_extr_yaw_top_50 goal_012 t1_20261129_19554 | CONSEQ@16.4 | 0.01 | ndt | monitor | 2.7 | ok (0.69 m) / ok (0.65 m) | - -> – |
| lidar_noise_all_005 goal_007 t1_20261129_171923 | ok (0.04 m) | – | - | - | – | – / – | - -> – |
| lidar_noise_all_020 goal_007 t1_20261129_172400 | ok (0.05 m) | – | - | - | – | – / – | - -> – |
| lidar_noise_all_050 goal_007 t1_20261129_172807 | ok (0.08 m) | -7.56 | steer | - | – | – / – | - -> – |
| lidar_range_all_08 goal_007 t1_20261129_170341 | ok (0.20 m) | 0.45 | ndt | stop | 1.3 | ok (0.11 m) / ok (0.14 m) | - -> – |
| lidar_range_all_15 goal_007 t1_20261129_165904 | ok (0.14 m) | 0.01 | ndt | - | – | – / – | - -> – |
| lidar_range_all_30 goal_007 t1_20261129_165417 | ok (0.07 m) | 48.79 | gyro | - | – | – / – | - -> – |
| lidar_sector_top_120 goal_007 t1_20261129_170841 | ok (0.05 m) | – | - | - | – | – / – | - -> – |
| lidar_sector_top_240 goal_007 t1_20261129_171332 | ok (0.06 m) | – | - | - | – | – / – | - -> – |

## Summary

- offline timing: prevented 28/29, caused 0 (of 38 harmless), on the 67 trials where the twin reproduces Autoware
- live timing: prevented 28/29, caused 0 (of 38 harmless), on the 67 trials where the twin reproduces Autoware
- choices: {'correct': 54, 'none': 17, 'monitor': 15, 'stop': 1}
- decision compute latency with 6 workers: median 3.0 s, max 4.3 s
- same choice as offline v3: 0/0
- false alarms before onset (whole trial, armed after 20 s of driving): 2/87
- fault-free drives with any alarm: 0/13 (none)
- replay wall time per trial: median 21 s
