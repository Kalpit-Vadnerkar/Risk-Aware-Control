# Framework v2 vs Autoware, offline: dev split (framework_eval_v2.py)

One test: BIC over none / gyro bias / scale / frozen / NDT yaw / NDT lateral on channels C, K, Y (noise 0.021°, 0.210°, 0.022 m from fault-free drives); margin 10. Times in s after onset. hold = suspect source held out; act = final decision + 0.3 s.

| trial | fault (truth) | Autoware outcome | detect | side @ | hold | act | estimate (+plausible) | predicted (none) | twin (true, none) | chosen -> outcome | stop gate / mrm |
|---|---|---|---|---|---|---|---|---|---|---|---|
| h2_bias005_none20 g07 t1_20261129_141236 | bias 0.05 rad/s | ok (0.95 m) | 0.14 | gyro 0.3 | gyro | 1.4 | bias +0.0487 rad/s | ok (0.80 m) | ok (0.82 m) | monitor -> ok (0.82 m) | ok (0.17 m) / ok (0.18 m) |
| h2_bias005_none20 g07 t2_20261129_141732 | bias 0.05 rad/s | ok (1.03 m) | 0.14 | gyro 0.1 | gyro | 1.1 | bias +0.0513 rad/s | ok (0.85 m) | ok (0.83 m) | monitor -> ok (0.83 m) | ok (0.11 m) / ok (0.13 m) |
| h2_bias005_none20 g07 t3_20261129_142222 | bias 0.05 rad/s | ok (0.95 m) | 0.10 | gyro 0.3 | gyro | 1.4 | bias +0.0487 rad/s | ok (0.80 m) | ok (0.82 m) | monitor -> ok (0.82 m) | ok (0.16 m) / ok (0.17 m) |
| imu_bias_003 g07 t1_20261122_051305 | bias 0.03 rad/s | ok (0.54 m) | 0.25 | gyro 0.2 | gyro | 1.1 | bias +0.0306 rad/s | ok (0.54 m) | ok (0.46 m) | monitor -> ok (0.46 m) | ok (0.10 m) / ok (0.11 m) |
| imu_bias_003 g07 t2_20261122_052425 | bias 0.03 rad/s | ok (0.53 m) | 0.24 | gyro 0.2 | gyro | 1.0 | bias +0.0306 rad/s | ok (0.54 m) | ok (0.47 m) | monitor -> ok (0.47 m) | ok (0.08 m) / ok (0.10 m) |
| imu_bias_003 g07 t3_20261122_053747 | bias 0.03 rad/s | ok (0.53 m) | 0.20 | gyro 0.4 | gyro | 1.3 | bias +0.0290 rad/s | ok (0.52 m) | ok (0.47 m) | monitor -> ok (0.46 m) | ok (0.12 m) / ok (0.14 m) |
| imu_bias_003 g12 t1_20261122_051725 | bias 0.03 rad/s | ok (0.39 m) | 0.22 | gyro 0.4 | gyro | 1.3 | bias +0.0289 rad/s | ok (0.49 m) | ok (0.36 m) | monitor -> ok (0.33 m) | ok (0.13 m) / ok (0.14 m) |
| imu_bias_003 g12 t2_20261122_052920 | bias 0.03 rad/s | ok (0.39 m) | 0.22 | gyro 0.4 | gyro | 1.3 | bias +0.0290 rad/s | ok (0.49 m) | ok (0.36 m) | monitor -> ok (0.32 m) | ok (0.14 m) / ok (0.14 m) |
| imu_bias_003 g12 t3_20261122_054716 | bias 0.03 rad/s | ok (0.39 m) | 0.21 | gyro 0.4 | gyro | 1.3 | bias +0.0289 rad/s | ok (0.52 m) | ok (0.37 m) | monitor -> ok (0.33 m) | ok (0.13 m) / ok (0.13 m) |
| imu_bias_008 g07 t1_20261122_055545 | bias 0.08 rad/s | ok (0.22 m) | 0.14 | gyro 0.1 | gyro | 1.1 | bias +0.0773 rad/s | ok (0.38 m) | ok (0.38 m) | monitor -> ok (0.18 m) | ok (0.16 m) / ok (0.16 m) |
| imu_bias_008 g07 t2_20261122_060917 | bias 0.08 rad/s | CONSEQ@11.4 | 0.13 | gyro 0.1 | gyro | 1.3 | bias +0.0777 rad/s | ok (0.81 m) | ok (0.81 m) | monitor -> ok (0.82 m) | ok (0.19 m) / ok (0.19 m) |
| imu_bias_008 g07 t3_20261122_062002 | bias 0.08 rad/s | CONSEQ@41.3 | 0.05 | gyro 0.2 | gyro | 1.1 | bias +0.0819 rad/s | CONSEQ@40.6 | CONSEQ@40.6 | correct -> ok (0.28 m) | ok (0.27 m) / ok (0.29 m) |
| imu_bias_008 g12 t1_20261122_060329 | bias 0.08 rad/s | ok (0.97 m) | 0.10 | gyro 0.1 | gyro | 0.9 | bias +0.0761 rad/s | ok (1.30 m) | ok (0.98 m) | monitor -> ok (0.91 m) | ok (0.21 m) / ok (0.23 m) |
| imu_bias_008 g12 t2_20261122_061346 | bias 0.08 rad/s | ok (1.03 m) | 0.14 | gyro 0.1 | gyro | 0.9 | bias +0.0762 rad/s | ok (1.28 m) | ok (0.98 m) | monitor -> ok (0.91 m) | ok (0.21 m) / ok (0.23 m) |
| imu_bias_008 g12 t3_20261122_062630 | bias 0.08 rad/s | ok (0.98 m) | 0.11 | gyro 0.1 | gyro | 0.9 | bias +0.0762 rad/s | ok (1.26 m) | ok (0.98 m) | monitor -> ok (0.90 m) | ok (0.22 m) / ok (0.24 m) |
| imu_scale g07 t1_20261122_063255 | scale x1.8 | CONSEQ@9.9 | 3.82 | gyro 3.8 | gyro | 4.6 | scale x1.62 | CONSEQ@10.5 | CONSEQ@10.1 | correct -> ok (0.05 m) | ok (0.05 m) / ok (0.05 m) |
| imu_scale g07 t2_20261122_064105 | scale x1.8 | CONSEQ@8.6 | 2.76 | gyro 2.8 | gyro | 3.6 | scale x1.62 | CONSEQ@10.5 | CONSEQ@8.8 | correct -> ok (0.08 m) | ok (0.08 m) / ok (0.08 m) |
| imu_scale g07 t3_20261122_064958 | scale x1.8 | CONSEQ@8.8 | 3.24 | gyro 3.2 | gyro | 4.0 | scale x1.66 | CONSEQ@9.9 | CONSEQ@8.9 | correct -> ok (0.07 m) | ok (0.08 m) / ok (0.07 m) |
| imu_scale g12 t1_20261122_063652 | scale x1.8 | CONSEQ@29.2 | 20.50 | gyro 20.5 | gyro | 21.3 | scale x2.02 (+bias,frozen) | CONSEQ@26.2 | CONSEQ@29.0 | correct -> ok (0.16 m) | ok (0.02 m) / ok (0.02 m) |
| imu_scale g12 t2_20261122_064449 | scale x1.8 | CONSEQ@43.7 | 35.23 | gyro 35.2 | gyro | 36.5 | bias +0.0053 rad/s | ok (0.13 m) | CONSEQ@43.7 | monitor -> CONSEQ@43.7 | ok (0.02 m) / ok (0.02 m) |
| imu_scale g12 t3_20261122_070401 | scale x1.8 | CONSEQ@29.9 | 21.21 | gyro 21.2 | gyro | 22.2 | bias +0.0054 rad/s (+frozen) | CONSEQ@26.7 | CONSEQ@29.7 | correct -> ok (0.16 m) | ok (0.02 m) / ok (0.02 m) |
| imu_stuck g07 t1_20261122_070856 | stuck_at | CONSEQ@5.9 | 2.51 | gyro 2.5 | gyro | 4.5 | gyro frozen | CONSEQ@6.3 | CONSEQ@6.0 | correct -> ok (0.22 m) | ok (0.21 m) / ok (0.22 m) |
| imu_stuck g07 t2_20261122_071728 | stuck_at | CONSEQ@41.3 | 37.34 | gyro 37.3 | gyro | 38.1 | gyro frozen | CONSEQ@41.2 | CONSEQ@41.2 | correct -> ok (0.16 m) | ok (0.12 m) / ok (0.14 m) |
| imu_stuck g07 t3_20261122_072607 | stuck_at | CONSEQ@6.0 | 1.31 | gyro 1.3 | gyro | 2.1 | gyro frozen (+bias,scale) | CONSEQ@6.0 | CONSEQ@6.0 | correct -> ok (0.13 m) | ok (0.07 m) / ok (0.11 m) |
| imu_stuck g12 t1_20261122_071259 | stuck_at | CONSEQ@26.9 | 6.60 | gyro 6.6 | gyro | 7.4 | gyro frozen | CONSEQ@26.5 | CONSEQ@26.5 | correct -> ok (0.14 m) | ok (0.05 m) / ok (0.05 m) |
| imu_stuck g12 t2_20261122_072140 | stuck_at | CONSEQ@26.7 | 6.80 | gyro 6.8 | gyro | 7.6 | gyro frozen | CONSEQ@26.3 | CONSEQ@26.5 | correct -> ok (0.16 m) | ok (0.09 m) / ok (0.09 m) |
| imu_stuck g12 t3_20261122_072938 | stuck_at | CONSEQ@25.9 | 7.21 | gyro 7.2 | gyro | 8.0 | gyro frozen | CONSEQ@25.5 | CONSEQ@25.8 | correct -> ok (0.16 m) | ok (0.09 m) / ok (0.09 m) |
| imu_sweep_stuck_straight g07 t1_20261129_13573 | stuck_at | CONSEQ@19.6 | 1.21 | gyro 1.2 | gyro | 2.0 | gyro frozen | CONSEQ@13.3 | CONSEQ@13.6 | correct -> ok (0.06 m) | ok (0.03 m) / ok (0.03 m) |
| imu_sweep_stuck_straight g07 t2_20261129_14025 | stuck_at | CONSEQ@18.8 | 1.35 | gyro 1.4 | gyro | 2.1 | gyro frozen | CONSEQ@13.2 | CONSEQ@13.4 | correct -> ok (0.05 m) | ok (0.02 m) / ok (0.02 m) |
| imu_sweep_stuck_straight g07 t3_20261129_14073 | stuck_at | CONSEQ@19.1 | 1.32 | gyro 1.3 | gyro | 2.1 | gyro frozen | CONSEQ@13.2 | CONSEQ@13.4 | correct -> ok (0.05 m) | ok (0.02 m) / ok (0.02 m) |
| imu_sweep_stuck_ttt06 g12 t1_20261129_134730 | stuck_at | CONSEQ@31.3 | 7.90 | gyro 7.9 | gyro | 8.7 | gyro frozen | CONSEQ@30.9 | CONSEQ@30.4 | correct -> ok (0.23 m) | ok (0.20 m) / ok (0.22 m) |
| lidar_decim_all_001 g07 t1_20261129_164736 | decimate frac=0.01 | ok (0.08 m) | 0.26 | ndt 0.5 | – | 6.3 | undecided (+bias,frozen,none) | ok (– m) | – | monitor -> ok (0.08 m) | – / – |
| lidar_decim_all_005 g07 t1_20261129_164337 | decimate frac=0.05 | ok (0.05 m) | 3.90 | gyro 3.9 | gyro | 7.5 | NDT yaw -0.1° (+ndt_lat) | ok (0.22 m) | – | monitor -> – | – / – |
| lidar_decim_all_030 g07 t1_20261129_163852 | decimate frac=0.3 | ok (0.05 m) | – | – – | – | – | – | – | – | – -> – | – / – |
| lidar_decim_all_ramp g07 t1_20261129_175238 | decimate frac=0.01 | ok (0.08 m) | 63.08 | – – | – | 69.1 | undecided (+none,scale) | ok (– m) | – | monitor -> ok (0.08 m) | – / – |
| lidar_delay_all_005 g07 t1_20261129_173250 | delay delay_s=-0.05 | ok (0.09 m) | – | – – | – | – | – | – | – | – -> – | – / – |
| lidar_delay_all_020 g07 t1_20261129_173740 | delay delay_s=-0.2 | ok (0.26 m) | 26.11 | ndt 26.3 | ndt | 27.3 | NDT yaw -0.9° r2s | ok (0.16 m) | – | monitor -> – | – / – |
| lidar_delay_top_005 g07 t1_20261129_174226 | delay delay_s=-0.05 | ok (0.11 m) | 3.52 | – – | – | 3.8 | NDT lost | ok (0.88 m) | ok (0.12 m) | monitor -> ok (0.11 m) | ok (0.06 m) / ok (0.06 m) |
| lidar_dropout_all_05 g07 t1_20261129_162907 | dropout  | ok (0.00 m) | – | – – | – | – | – | – | – | – -> – | – / – |
| lidar_dropout_all_20 g07 t1_20261129_163402 | dropout  | ok (0.01 m) | – | – – | – | – | – | – | – | – -> – | – / – |
| lidar_dropout_top g07 t1_20261129_162419 | dropout  | ok (0.12 m) | 30.63 | ndt 31.4 | ndt | 32.2 | NDT yaw -0.7° (+ndt_lat) | ok (0.25 m) | – | monitor -> – | – / – |
| lidar_extr_dy_all_03 g07 t1_20261129_160552 | extrinsic dy_m=0.3 | ok (0.37 m) | 0.01 | ndt 0.0 | ndt | 1.0 | NDT lat -0.30 m | CONSEQ@39.6 | CONSEQ@39.6 | correct -> ok (0.09 m) | ok (0.00 m) / ok (0.00 m) |
| lidar_extr_dy_all_10 g07 t1_20261129_161043 | extrinsic dy_m=1.0 | CONSEQ@33.6 | 0.01 | ndt 0.0 | ndt | 0.8 | NDT lat -0.99 m | CONSEQ@33.5 | CONSEQ@33.5 | correct -> ok (0.12 m) | ok (0.01 m) / ok (0.01 m) |
| lidar_extr_yaw_all_05 g07 t1_20261129_155742 | extrinsic dyaw_deg=0.5 | ok (0.12 m) | 0.02 | ndt 0.2 | ndt | 1.0 | NDT yaw -0.5° | ok (0.14 m) | ok (0.14 m) | monitor -> ok (0.14 m) | ok (0.08 m) / ok (0.10 m) |
| lidar_extr_yaw_all_20 g07 t1_20261129_153000 | extrinsic dyaw_deg=2.0 | ok (0.44 m) | 0.03 | ndt 0.0 | ndt | 0.8 | NDT yaw -2.0° | ok (0.35 m) | ok (0.35 m) | monitor -> ok (0.33 m) | ok (0.12 m) / ok (0.16 m) |
| lidar_extr_yaw_all_20 g12 t1_20261129_182901 | extrinsic dyaw_deg=2.0 | ok (0.44 m) | 0.03 | ndt 0.0 | ndt | 0.8 | NDT yaw -1.9° | ok (0.27 m) | ok (0.28 m) | monitor -> ok (0.28 m) | ok (0.13 m) / ok (0.13 m) |
| lidar_extr_yaw_all_50 g07 t1_20261129_160151 | extrinsic dyaw_deg=5.0 | CONSEQ@3.4 | 0.03 | ndt 0.0 | ndt | 1.1 | NDT yaw -5.0° | CONSEQ@3.3 | CONSEQ@3.3 | correct -> ok (0.27 m) | ok (0.47 m) / ok (0.58 m) |
| lidar_extr_yaw_all_ramp g07 t1_20261129_174631 | extrinsic dyaw_deg=5.0 | ok (0.67 m) | 7.17 | ndt 7.2 | ndt | 8.2 | NDT yaw -0.4° r4s | ok (0.16 m) | ok (0.46 m) | monitor -> ok (0.47 m) | ok (0.16 m) / ok (0.19 m) |
| lidar_extr_yaw_top_20 g07 t1_20261129_161531 | extrinsic dyaw_deg=2.0 | ok (0.38 m) | 0.03 | ndt 0.0 | ndt | 0.8 | NDT yaw -2.0° | ok (0.31 m) | ok (0.32 m) | monitor -> ok (0.31 m) | ok (0.12 m) / ok (0.16 m) |
| lidar_extr_yaw_top_50 g07 t1_20261129_161932 | extrinsic dyaw_deg=5.0 | CONSEQ@3.9 | 0.41 | – – | – | 0.7 | NDT lost | CONSEQ@18.1 | CONSEQ@3.4 | stop -> ok (0.34 m) | ok (0.34 m) / ok (0.46 m) |
| lidar_noise_all_005 g07 t1_20261129_171923 | noise sigma_m=0.05 | ok (0.04 m) | – | – – | – | – | – | – | – | – -> – | – / – |
| lidar_noise_all_020 g07 t1_20261129_172400 | noise sigma_m=0.2 | ok (0.05 m) | – | – – | – | – | – | – | – | – -> – | – / – |
| lidar_noise_all_050 g07 t1_20261129_172807 | noise sigma_m=0.5 | ok (0.08 m) | – | – – | – | – | – | – | – | – -> – | – / – |
| lidar_range_all_08 g07 t1_20261129_170341 | range max_range_m=8.0 | ok (0.20 m) | 0.45 | – – | – | 0.8 | NDT lost | ok (0.06 m) | ok (0.06 m) | monitor -> ok (0.20 m) | ok (0.06 m) / ok (0.06 m) |
| lidar_range_all_15 g07 t1_20261129_165904 | range max_range_m=15.0 | ok (0.14 m) | 0.01 | gyro 0.4 | gyro | 5.2 | NDT yaw -0.2° r2s (+ndt_lat) | ok (0.33 m) | – | monitor -> – | – / – |
| lidar_range_all_30 g07 t1_20261129_165417 | range max_range_m=30.0 | ok (0.07 m) | 48.79 | gyro 53.9 | gyro | 54.7 | bias -0.0003 rad/s | ok (0.13 m) | – | monitor -> – | – / – |
| lidar_sector_top_120 g07 t1_20261129_170841 | sector az0_deg=-60 az1_deg=60 | ok (0.05 m) | – | – – | – | – | – | – | – | – -> – | – / – |
| lidar_sector_top_240 g07 t1_20261129_171332 | sector az0_deg=-120 az1_deg=120 | ok (0.06 m) | – | – – | – | – | – | – | – | – -> – | – / – |

## Summary

**IMU** (31 fault trials, 31 detected; Autoware consequential: 18)
- side decided: 31/31 consistency alarms, median 1.21 s after onset; right side (gyro for IMU faults, NDT for LiDAR faults): 31/31
- model right (extrinsic LiDAR: NDT yaw / lateral; IMU: bias / scale / frozen): 29/31
- twin fidelity (true fault, none) matches the trial: 30/31
- predicted consequential yes/no (estimated fault, worst plausible) matches: 29/30
- chosen: {'monitor': 14, 'correct': 16}; consequences prevented 16/17, caused 0
- a stop at the same decision time prevents: gate 17/17, MRM ramp 17/17, v1 step 17/17
- harmless in the trial (13): held out a source in 13, final correct/stop in 0 (stop 0)
- false alarms in the 60 s before onset: 0/31

**LIDAR** (27 fault trials, 18 detected; Autoware consequential: 3)
- side decided: 14/15 consistency alarms, median 0.32 s after onset; right side (gyro for IMU faults, NDT for LiDAR faults): 11/14
- model right (extrinsic LiDAR: NDT yaw / lateral; IMU: bias / scale / frozen): 8/8
- twin fidelity (true fault, none) matches the trial: 10/11
- predicted consequential yes/no (estimated fault, worst plausible) matches: 10/10
- chosen: {'monitor': 7, 'correct': 2, 'stop': 1}; consequences prevented 3/3, caused 0
- a stop at the same decision time prevents: gate 3/3, MRM ramp 3/3, v1 step 3/3
- harmless in the trial (15): held out a source in 11, final correct/stop in 1 (stop 0)
- false alarms in the 60 s before onset: 0/27

