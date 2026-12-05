# Framework v3 (per-sensor error model) vs v2, offline: dev split (framework_eval_v3.py)

Futures band: off. Twin horizon 60 s. Same trials, same twin, same response rules; v2 numbers recomputed from v2's saved rows on the same trial set.

| trial | truth | AW | v2 side / choice -> outcome | v3 detect | v3 side @ | v3 best (+hyps) | v3 decide | v3 choice -> outcome |
|---|---|---|---|---|---|---|---|---|
| h2_bias005_none20 g07 t1_20261129_141236 | bias 0.05 rad/s | ok (0.95 m) | gyro / monitor -> ok (0.82 m) | 0.14 consistency | gyro 0.1 | gyro:b+c (4) | 1.7 | monitor -> ok (0.82 m) |
| h2_bias005_none20 g07 t2_20261129_141732 | bias 0.05 rad/s | ok (1.03 m) | gyro / monitor -> ok (0.83 m) | 0.14 consistency | gyro 0.1 | gyro:b+c (4) | 1.9 | monitor -> ok (0.83 m) |
| h2_bias005_none20 g07 t3_20261129_142222 | bias 0.05 rad/s | ok (0.95 m) | gyro / monitor -> ok (0.82 m) | 0.10 consistency | gyro 0.1 | gyro:b+c (4) | 1.1 | correct -> ok (0.12 m) |
| imu_bias_003 g07 t1_20261122_051305 | bias 0.03 rad/s | ok (0.54 m) | gyro / monitor -> ok (0.46 m) | 0.25 consistency | gyro 0.2 | gyro:b (4) | 1.1 | correct -> ok (0.13 m) |
| imu_bias_003 g07 t2_20261122_052425 | bias 0.03 rad/s | ok (0.53 m) | gyro / monitor -> ok (0.47 m) | 0.24 consistency | gyro 0.2 | gyro:b (4) | 1.0 | correct -> ok (0.12 m) |
| imu_bias_003 g07 t3_20261122_053747 | bias 0.03 rad/s | ok (0.53 m) | gyro / monitor -> ok (0.46 m) | 0.20 consistency | gyro 0.2 | gyro:b (4) | 1.0 | correct -> ok (0.13 m) |
| imu_bias_003 g12 t1_20261122_051725 | bias 0.03 rad/s | ok (0.39 m) | gyro / monitor -> ok (0.33 m) | 0.22 consistency | gyro 0.2 | gyro:b (4) | 1.0 | correct -> ok (0.16 m) |
| imu_bias_003 g12 t2_20261122_052920 | bias 0.03 rad/s | ok (0.39 m) | gyro / monitor -> ok (0.32 m) | 0.22 consistency | gyro 0.2 | gyro:b (4) | 1.0 | correct -> ok (0.17 m) |
| imu_bias_003 g12 t3_20261122_054716 | bias 0.03 rad/s | ok (0.39 m) | gyro / monitor -> ok (0.33 m) | 0.21 consistency | gyro 0.2 | gyro:b (4) | 1.0 | correct -> ok (0.17 m) |
| imu_bias_008 g07 t1_20261122_055545 | bias 0.08 rad/s | ok (0.22 m) | gyro / monitor -> ok (0.18 m) | 0.14 consistency | gyro 0.1 | gyro:b+c (3) | 1.9 | monitor -> ok (0.16 m) |
| imu_bias_008 g07 t2_20261122_060917 | bias 0.08 rad/s | CONSEQ@11.4 | gyro / monitor -> ok (0.82 m) | 0.13 consistency | gyro 0.1 | gyro:b+c (3) | 1.8 | correct -> ok (0.19 m) |
| imu_bias_008 g07 t3_20261122_062002 | bias 0.08 rad/s | CONSEQ@41.3 | gyro / correct -> ok (0.28 m) | 0.05 consistency | gyro 0.2 | gyro:b+c (3) | 1.8 | correct -> ok (0.28 m) |
| imu_bias_008 g12 t1_20261122_060329 | bias 0.08 rad/s | ok (0.97 m) | gyro / monitor -> ok (0.91 m) | 0.10 consistency | gyro 0.1 | gyro:b (4) | 0.9 | correct -> ok (0.23 m) |
| imu_bias_008 g12 t2_20261122_061346 | bias 0.08 rad/s | ok (1.03 m) | gyro / monitor -> ok (0.91 m) | 0.14 consistency | gyro 0.1 | gyro:b (4) | 0.9 | correct -> ok (0.23 m) |
| imu_bias_008 g12 t3_20261122_062630 | bias 0.08 rad/s | ok (0.98 m) | gyro / monitor -> ok (0.90 m) | 0.11 consistency | gyro 0.1 | gyro:b (4) | 0.9 | correct -> ok (0.24 m) |
| imu_scale g07 t1_20261122_063255 | scale x1.8 | CONSEQ@9.9 | gyro / correct -> ok (0.05 m) | 3.82 consistency | gyro 3.8 | gyro:c (3) | 4.6 | correct -> ok (0.05 m) |
| imu_scale g07 t2_20261122_064105 | scale x1.8 | CONSEQ@8.6 | gyro / correct -> ok (0.08 m) | 2.76 consistency | gyro 2.8 | gyro:b+c (4) | 3.6 | correct -> ok (0.08 m) |
| imu_scale g07 t3_20261122_064958 | scale x1.8 | CONSEQ@8.8 | gyro / correct -> ok (0.07 m) | 3.24 consistency | gyro 3.2 | gyro:c (3) | 4.0 | correct -> ok (0.07 m) |
| imu_scale g12 t1_20261122_063652 | scale x1.8 | CONSEQ@29.2 | gyro / correct -> ok (0.16 m) | 20.50 consistency | gyro 20.5 | gyro:b (3) | 21.3 | correct -> ok (0.16 m) |
| imu_scale g12 t2_20261122_064449 | scale x1.8 | CONSEQ@43.7 | gyro / monitor -> CONSEQ@43.7 | 35.23 consistency | gyro 35.2 | gyro:b (3) | 36.0 | monitor -> CONSEQ@43.7 |
| imu_scale g12 t3_20261122_070401 | scale x1.8 | CONSEQ@29.9 | gyro / correct -> ok (0.16 m) | 21.21 consistency | gyro 21.2 | gyro:b (4) | 22.0 | correct -> ok (0.16 m) |
| imu_stuck g07 t1_20261122_070856 | stuck_at | CONSEQ@5.9 | gyro / correct -> ok (0.22 m) | 2.51 consistency | gyro 2.5 | gyro:b+d+c (2) | 3.3 | correct -> ok (0.22 m) |
| imu_stuck g07 t2_20261122_071728 | stuck_at | CONSEQ@41.3 | gyro / correct -> ok (0.16 m) | 37.34 consistency | gyro 37.3 | gyro:b+d+c (2) | 38.3 | correct -> ok (0.16 m) |
| imu_stuck g07 t3_20261122_072607 | stuck_at | CONSEQ@6.0 | gyro / correct -> ok (0.13 m) | 1.31 consistency | gyro 1.3 | gyro:c (6) | 2.1 | correct -> ok (0.13 m) |
| imu_stuck g12 t1_20261122_071259 | stuck_at | CONSEQ@26.9 | gyro / correct -> ok (0.14 m) | 6.60 consistency | gyro 6.6 | gyro:b+c (4) | 7.4 | correct -> ok (0.14 m) |
| imu_stuck g12 t2_20261122_072140 | stuck_at | CONSEQ@26.7 | gyro / correct -> ok (0.16 m) | 6.80 consistency | gyro 6.8 | gyro:b+d (4) | 7.6 | correct -> ok (0.16 m) |
| imu_stuck g12 t3_20261122_072938 | stuck_at | CONSEQ@25.9 | gyro / correct -> ok (0.16 m) | 7.21 consistency | gyro 7.2 | gyro:c (3) | 8.5 | correct -> ok (0.16 m) |
| imu_sweep_stuck_straight g07 t1_20261129_135 | stuck_at | CONSEQ@19.6 | gyro / correct -> ok (0.06 m) | 1.21 consistency | gyro 1.2 | gyro:b+c (4) | 2.0 | correct -> ok (0.06 m) |
| imu_sweep_stuck_straight g07 t2_20261129_140 | stuck_at | CONSEQ@18.8 | gyro / correct -> ok (0.05 m) | 1.35 consistency | gyro 1.4 | gyro:b+c (4) | 2.1 | correct -> ok (0.05 m) |
| imu_sweep_stuck_straight g07 t3_20261129_140 | stuck_at | CONSEQ@19.1 | gyro / correct -> ok (0.05 m) | 1.32 consistency | gyro 1.3 | gyro:b+c (4) | 2.1 | correct -> ok (0.05 m) |
| imu_sweep_stuck_ttt06 g12 t1_20261129_134730 | stuck_at | CONSEQ@31.3 | gyro / correct -> ok (0.23 m) | 7.90 consistency | gyro 7.9 | gyro:b+c (3) | 8.7 | correct -> ok (0.23 m) |
| lidar_decim_all_001 g07 t1_20261129_164736 | decimate frac=0.01 | ok (0.08 m) | ndt / monitor -> ok (0.08 m) | 0.26 consistency | ndt 0.5 | none (3) | 6.3 | monitor -> ok (0.08 m) |
| lidar_decim_all_005 g07 t1_20261129_164337 | decimate frac=0.05 | ok (0.05 m) | gyro / monitor -> – | 3.90 consistency | ndt 6.6 | ndt_lat:d (6) | 7.6 | correct -> – |
| lidar_decim_all_030 g07 t1_20261129_163852 | decimate frac=0.3 | – | – / – -> – | – None | – – | – (0) | – | – -> – |
| lidar_decim_all_ramp g07 t1_20261129_175238 | decimate frac=0.01 | ok (0.08 m) | None / monitor -> ok (0.08 m) | 63.08 consistency | gyro 64.6 | gyro:b+d+c (3) | 68.3 | correct -> – |
| lidar_delay_all_005 g07 t1_20261129_173250 | delay delay_s=-0.05 | – | – / – -> – | – None | – – | – (0) | – | – -> – |
| lidar_delay_all_020 g07 t1_20261129_173740 | delay delay_s=-0.2 | ok (0.26 m) | ndt / monitor -> – | 26.11 consistency | ndt 26.1 | ndt_yaw:spline (1) | 26.9 | correct -> – |
| lidar_delay_top_005 g07 t1_20261129_174226 | delay delay_s=-0.05 | ok (0.11 m) | – / monitor -> ok (0.11 m) | 3.52 lost | ndt – | ndt_lost (0) | 3.8 | monitor -> ok (0.11 m) |
| lidar_dropout_all_05 g07 t1_20261129_162907 | dropout  | – | – / – -> – | – None | – – | – (0) | – | – -> – |
| lidar_dropout_all_20 g07 t1_20261129_163402 | dropout  | – | – / – -> – | – None | – – | – (0) | – | – -> – |
| lidar_dropout_top g07 t1_20261129_162419 | dropout  | ok (0.12 m) | ndt / monitor -> – | 30.63 consistency | ndt 30.6 | ndt_yaw:a+d (2) | 31.6 | correct -> – |
| lidar_extr_dy_all_03 g07 t1_20261129_160552 | extrinsic dy_m=0.3 | ok (0.37 m) | ndt / correct -> ok (0.09 m) | 0.01 consistency | ndt 0.0 | ndt_lat:a (3) | 0.8 | correct -> ok (0.09 m) |
| lidar_extr_dy_all_10 g07 t1_20261129_161043 | extrinsic dy_m=1.0 | CONSEQ@33.6 | ndt / correct -> ok (0.12 m) | 0.01 consistency | ndt 0.0 | ndt_lat:a (3) | 0.8 | correct -> ok (0.12 m) |
| lidar_extr_yaw_all_05 g07 t1_20261129_155742 | extrinsic dyaw_deg=0.5 | ok (0.12 m) | ndt / monitor -> ok (0.14 m) | 0.02 consistency | ndt 0.2 | ndt_both:a (1) | 1.0 | monitor -> ok (0.14 m) |
| lidar_extr_yaw_all_20 g07 t1_20261129_153000 | extrinsic dyaw_deg=2.0 | ok (0.44 m) | ndt / monitor -> ok (0.33 m) | 0.03 consistency | ndt 0.0 | ndt_both:a (1) | 0.8 | monitor -> ok (0.33 m) |
| lidar_extr_yaw_all_20 g12 t1_20261129_182901 | extrinsic dyaw_deg=2.0 | ok (0.44 m) | ndt / monitor -> ok (0.28 m) | 0.03 consistency | ndt 0.0 | ndt_yaw:a (3) | 1.0 | monitor -> ok (0.27 m) |
| lidar_extr_yaw_all_50 g07 t1_20261129_160151 | extrinsic dyaw_deg=5.0 | CONSEQ@3.4 | ndt / correct -> ok (0.27 m) | 0.03 consistency | ndt 0.0 | ndt_both:a (1) | 0.8 | monitor -> CONSEQ@3.8 |
| lidar_extr_yaw_all_ramp g07 t1_20261129_1746 | extrinsic dyaw_deg=5.0 | ok (0.67 m) | ndt / monitor -> ok (0.47 m) | 7.17 consistency | ndt 7.2 | ndt_yaw:a+d (1) | 8.0 | monitor -> ok (0.47 m) |
| lidar_extr_yaw_top_20 g07 t1_20261129_161531 | extrinsic dyaw_deg=2.0 | ok (0.38 m) | ndt / monitor -> ok (0.31 m) | 0.03 consistency | ndt 0.0 | ndt_both:a (1) | 0.8 | monitor -> ok (0.31 m) |
| lidar_extr_yaw_top_50 g07 t1_20261129_161932 | extrinsic dyaw_deg=5.0 | CONSEQ@3.9 | – / stop -> ok (0.34 m) | 0.41 lost | ndt – | ndt_lost (0) | 0.7 | stop -> ok (0.34 m) |
| lidar_noise_all_005 g07 t1_20261129_171923 | noise sigma_m=0.05 | – | – / – -> – | – None | – – | – (0) | – | – -> – |
| lidar_noise_all_020 g07 t1_20261129_172400 | noise sigma_m=0.2 | – | – / – -> – | – None | – – | – (0) | – | – -> – |
| lidar_noise_all_050 g07 t1_20261129_172807 | noise sigma_m=0.5 | – | – / – -> – | – None | – – | – (0) | – | – -> – |
| lidar_range_all_08 g07 t1_20261129_170341 | range max_range_m=8.0 | ok (0.20 m) | – / monitor -> ok (0.20 m) | 0.45 lost | ndt – | ndt_lost (0) | 0.8 | monitor -> ok (0.20 m) |
| lidar_range_all_15 g07 t1_20261129_165904 | range max_range_m=15.0 | ok (0.14 m) | gyro / monitor -> – | 0.01 consistency | ndt 0.0 | ndt_yaw:spline (1) | 4.6 | correct -> – |
| lidar_range_all_30 g07 t1_20261129_165417 | range max_range_m=30.0 | ok (0.07 m) | gyro / monitor -> – | 48.79 consistency | gyro 50.4 | ndt_yaw:spline (0) | 55.1 | monitor -> ok (0.07 m) |
| lidar_sector_top_120 g07 t1_20261129_170841 | sector az0_deg=-60 az1_deg=60 | – | – / – -> – | – None | – – | – (0) | – | – -> – |
| lidar_sector_top_240 g07 t1_20261129_171332 | sector az0_deg=-120 az1_deg=120 | – | – / – -> – | – None | – – | – (0) | – | – -> – |

## Summary

| family | version | detected | side right | twin fidelity | Autoware consequential | prevented | caused | harmless trials: stop / correct | choices | decision median (s) | pre-onset false alarms |
|---|---|---|---|---|---|---|---|---|---|---|---|
| imu | v2 | 31/31 | 31/31 | 30/31 | 17 | 16/17 | 0 | 0 / 0 of 13 | {'monitor': 14, 'correct': 16} | 2.06 | 0 |
| imu | v3 | 31/31 | 31/31 | 30/31 | 17 | 16/17 | 0 | 0 / 10 of 13 | {'monitor': 4, 'correct': 26} | 2.06 | 0 |
| lidar | v2 | 18/27 | 11/14 | 10/11 | 3 | 3/3 | 0 | 0 / 0 of 7 | {'monitor': 7, 'correct': 2, 'stop': 1} | 0.83 | 0 |
| lidar | v3 | 18/27 | 13/15 | 10/11 | 3 | 2/3 | 0 | 0 / 0 of 7 | {'monitor': 8, 'correct': 1, 'stop': 1} | 0.83 | 0 |
