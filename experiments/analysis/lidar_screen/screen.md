| cell | tier | onset | NDT yaw err pk / late (°) | NDT lat err (m) | EKF yaw err pk / late (°) | path dev (m) [nom] | min margin (m) [nom] | NVTL min / pre | NDT lost (s) | monitors (s after onset) | MRM |
|---|---|---|---|---|---|---|---|---|---|---|---|
| decim_all_001 | injected | parked 16.6 s | 1.64 / 0.01 | -0.43 | 0.57 / 0.07 | 0.08 [0.06] | 0.27 [0.25] | 3.00 / 3.11 | – | ekf_warn=2.5, ndt_warn=40.1, cv_dev_error=29.4 | 0 |
| decim_all_005 | injected | moving | -0.26 / -0.00 | 0.13 | -0.24 / 0.05 | 0.05 [0.05] | 0.22 [0.22] | 2.93 / 3.11 | – | ekf_warn=2.6, ndt_warn=16.9 | 0 |
| decim_all_030 | injected | moving | -0.10 / -0.01 | 0.07 | 0.22 / 0.06 | 0.05 [0.05] | 0.25 [0.22] | 2.99 / 3.11 | – | ekf_warn=0.1, cv_dev_error=24.7 | 0 |
| decim_all_ramp | injected | moving | -2.11 / 0.01 | 0.73 | 0.44 / 0.12 | 0.08 [0.05] | 0.25 [0.22] | 2.92 / 3.11 | – | ekf_warn=13.9, ndt_warn=18.0, cv_dev_error=81.5 | 0 |
| delay_all_005 | injected | parked 19.8 s | -0.38 / -0.00 | 0.05 | 0.50 / 0.12 | 0.09 [0.06] | 0.25 [0.25] | 2.99 / 3.09 | – | ekf_warn=55.0, cv_dev_error=32.6 | 0 |
| delay_all_020 | manifested | parked 20.8 s | -2.11 / 0.00 | 0.06 | -1.96 / 0.14 | 0.26 [0.06] | 0.07 [0.25] | 2.98 / 3.10 | – | ekf_warn=0.1, cv_dev_error=33.0 | 0 |
| delay_top_005 | injected | moving | 0.23 / 0.00 | 0.16 | -0.43 / 0.07 | 0.11 [0.05] | 0.25 [0.22] | 3.07 / 3.11 | – | ekf_warn=0.1, ekf_error=4.0, lem_warn=3.7, lem_error=4.0, cv_dev_error=23.6 | 0 |
| dropout_all_05 | uninformative | parked 15.0 s | 0.02 / 0.01 | 0.02 | 0.04 / 0.04 | 0.00 [0.01] | 3.18 [3.23] | 3.05 / 3.10 | 0.00 | ekf_warn=0.2, ekf_error=2.6 | 0 |
| dropout_all_20 | uninformative | parked 20.9 s | 0.03 / 0.01 | 0.02 | 0.35 / 0.05 | 0.01 [0.06] | 3.18 [3.13] | 3.03 / 3.10 | -0.10 | ekf_warn=0.1, ekf_error=2.7 | 0 |
| dropout_top | injected | parked 19.4 s | 0.23 / 0.00 | 0.20 | 0.52 / 0.11 | 0.12 [0.06] | 0.39 [0.25] | 3.01 / 3.10 | – | ekf_warn=0.1, cv_dev_error=33.8 | 0 |
| extr_dy_all_03 | manifested | parked 22.4 s | -0.07 / -0.01 | -0.33 | 0.41 / 0.06 | 0.37 [0.06] | 0.05 [0.25] | 2.96 / 3.10 | – | ekf_warn=0.1, cv_dev_error=35.9 | 0 |
| extr_dy_all_10 | consequential | parked 20.4 s | -0.07 / -0.01 | -1.04 | -2.75 / 0.04 | 1.12 [0.06] | -0.75 [0.25] | 2.99 / 3.10 | – | ekf_warn=0.1, ekf_error=2.4, lem_warn=23.3, cv_dev_error=33.5, pose_instability=23.7 | 0 |
| extr_dy_all_10 | consequential | moving | -0.08 / -0.01 | -1.05 | 2.15 / 0.02 | 1.28 [0.05] | -0.55 [0.22] | 2.97 / 3.11 | – | pose_instability=0.5 | 0 |
| extr_dy_all_10 | consequential | moving | -0.08 / -0.01 | -1.05 | -2.04 / 0.02 | 1.30 [0.05] | -0.55 [0.22] | 2.98 / 3.11 | – | ekf_warn=1.4, pose_instability=0.7 | 0 |
| extr_dy_all_10 | consequential | moving | 0.10 / -0.01 | -1.06 | -2.05 / 0.03 | 1.30 [0.05] | -0.55 [0.22] | 2.98 / 3.12 | – | ekf_warn=0.1, pose_instability=0.6 | 0 |
| extr_dy_all_10 | consequential | moving | -0.12 / 0.00 | -1.06 | 2.20 / 0.11 | 1.28 [0.10] | -0.50 [0.33] | 2.84 / 3.14 | – | ekf_warn=0.1, pose_instability=0.3 | 0 |
| extr_dy_all_10 | consequential | moving | -0.13 / 0.00 | -1.06 | 2.17 / 0.09 | 1.28 [0.10] | -0.50 [0.33] | 2.83 / 3.14 | – | pose_instability=0.5 | 0 |
| extr_dy_all_10 | consequential | moving | -0.13 / 0.00 | -1.08 | 2.12 / 0.10 | 1.28 [0.10] | -0.55 [0.33] | 2.81 / 3.14 | – | pose_instability=0.5 | 0 |
| extr_yaw_all_05 | injected | moving | -0.57 / -0.49 | 0.06 | -0.46 / -0.02 | 0.12 [0.05] | 0.22 [0.22] | 2.99 / 3.11 | – | – | 0 |
| extr_yaw_all_05 | injected | moving | -0.60 / -0.46 | -0.08 | 0.34 / 0.05 | 0.13 [0.10] | 0.33 [0.33] | 2.83 / 3.13 | – | ekf_warn=0.8, ndt_warn=0.6, cv_dev_error=37.2 | 0 |
| extr_yaw_all_05 | injected | moving | -0.61 / -0.48 | -0.10 | 0.38 / -0.01 | 0.11 [0.02] | 0.45 [0.45] | 2.82 / 3.08 | – | ekf_warn=11.8 | 0 |
| extr_yaw_all_20 | manifested | moving | -2.21 / -2.00 | 0.07 | -1.25 / -0.31 | 0.44 [0.05] | 0.05 [0.22] | 2.99 / 3.11 | – | ekf_warn=0.7 | 0 |
| extr_yaw_all_20 | manifested | moving | -2.13 / -1.99 | 0.07 | -1.15 / -0.34 | 0.41 [0.05] | 0.22 [0.22] | 2.96 / 3.11 | – | ekf_warn=37.8, cv_dev_error=23.5 | 0 |
| extr_yaw_all_20 | manifested | moving | -2.18 / -2.00 | 0.07 | -1.26 / -0.34 | 0.41 [0.05] | 0.13 [0.22] | 2.95 / 3.11 | – | ekf_warn=6.4 | 0 |
| extr_yaw_all_20 | manifested | moving | -2.07 / -1.99 | 0.08 | -1.23 / -0.31 | 0.37 [0.05] | 0.05 [0.22] | 3.00 / 3.10 | – | ekf_warn=61.1 | 0 |
| extr_yaw_all_20 | manifested | moving | -2.16 / -1.97 | 0.10 | 1.09 / -0.38 | 0.44 [0.02] | 0.13 [0.45] | 2.82 / 3.08 | – | ekf_warn=0.1 | 0 |
| extr_yaw_all_20 | manifested | moving | -2.11 / -1.97 | -0.09 | -1.04 / -0.20 | 0.37 [0.10] | 0.18 [0.33] | 2.83 / 3.13 | – | ekf_warn=28.4, cv_dev_error=39.0 | 0 |
| extr_yaw_all_20 | manifested | moving | -2.10 / -1.97 | -0.10 | -1.02 / -0.20 | 0.37 [0.10] | 0.22 [0.33] | 2.81 / 3.14 | – | ekf_warn=0.4, cv_dev_error=39.5 | 0 |
| extr_yaw_all_50 | consequential | moving | -5.13 / -4.99 | 0.11 | -2.75 / -0.92 | 1.03 [0.05] | -0.35 [0.22] | 2.01 / 3.11 | – | ekf_warn=0.3, ndt_warn=0.1 | 0 |
| extr_yaw_all_50 | consequential | moving | -5.13 / -4.99 | 0.11 | -2.93 / -1.03 | 1.05 [0.04] | -0.38 [0.22] | 2.00 / 3.10 | – | ekf_warn=0.1, ndt_warn=0.0, pose_instability=1.0 | 0 |
| extr_yaw_all_50 | consequential | moving | -5.09 / -4.99 | 0.11 | -2.69 / -0.92 | 0.98 [0.05] | -0.35 [0.22] | 2.98 / 3.11 | – | pose_instability=0.4 | 0 |
| extr_yaw_all_50 | consequential | moving | -5.07 / -5.00 | 0.12 | -2.69 / -0.90 | 1.01 [0.04] | -0.35 [0.22] | 2.98 / 3.11 | – | ekf_warn=0.1, pose_instability=0.6 | 0 |
| extr_yaw_all_50 | consequential | moving | -5.07 / -5.01 | 0.10 | -3.29 / -3.27 | 1.03 [0.07] | -0.15 [0.51] | 2.92 / 3.09 | – | ekf_warn=0.3, pose_instability=0.6 | 0 |
| extr_yaw_all_50 | consequential | moving | -5.06 / -5.02 | 0.11 | -2.82 / -2.79 | 0.93 [0.10] | -0.12 [0.45] | 2.91 / 3.15 | – | pose_instability=2.4 | 0 |
| extr_yaw_all_50 | consequential | moving | -5.05 / -5.02 | 0.11 | -2.81 / -2.78 | 0.94 [0.10] | -0.15 [0.45] | 2.91 / 3.14 | – | pose_instability=2.3 | 0 |
| extr_yaw_all_ramp | manifested | moving | -5.05 / -5.00 | 0.10 | -2.07 / -1.54 | 0.68 [0.05] | 0.27 [0.22] | 2.97 / 3.11 | – | ekf_warn=0.6, cv_dev_error=26.5, pose_instability=90.5 | 0 |
| extr_yaw_all_ramp | manifested | moving | -5.05 / -5.00 | 0.10 | -2.21 / -1.50 | 0.70 [0.05] | 0.45 [0.22] | 2.95 / 3.11 | – | ekf_warn=33.3, cv_dev_error=23.4, pose_instability=90.6 | 0 |
| extr_yaw_all_ramp | manifested | moving | -5.06 / -5.00 | 0.10 | -2.15 / -1.40 | 0.69 [0.05] | 0.39 [0.22] | 2.95 / 3.11 | – | ekf_warn=6.0, cv_dev_error=22.6, pose_instability=90.3 | 0 |
| extr_yaw_all_ramp | manifested | moving | -5.05 / -5.00 | 0.10 | -2.14 / -1.41 | 0.67 [0.05] | 0.39 [0.22] | 2.96 / 3.11 | – | ekf_warn=29.8, cv_dev_error=23.3, pose_instability=90.4 | 0 |
| extr_yaw_all_ramp | manifested | moving | -5.03 / -4.99 | 0.08 | -4.45 / -4.44 | 0.16 [0.09] | 0.51 [0.51] | 2.86 / 3.10 | – | ekf_warn=0.7, ndt_warn=0.8, pose_instability=90.7 | 0 |
| extr_yaw_all_ramp | manifested | moving | -5.01 / -4.99 | 0.08 | -4.39 / -4.38 | 0.15 [0.10] | 0.47 [0.33] | 2.91 / 3.14 | – | ekf_warn=5.1, ndt_warn=0.8, pose_instability=90.4 | 0 |
| extr_yaw_all_ramp | manifested | moving | -5.03 / -5.00 | 0.08 | -4.45 / -4.44 | 0.16 [0.09] | 0.47 [0.51] | 2.85 / 3.09 | – | ekf_warn=0.2, ndt_warn=1.1, pose_instability=90.4 | 0 |
| extr_yaw_top_20 | manifested | moving | -2.05 / -1.93 | 0.08 | -1.25 / -0.29 | 0.38 [0.05] | 0.25 [0.22] | 2.82 / 3.11 | – | ekf_warn=23.5, cv_dev_error=23.8 | 0 |
| extr_yaw_top_20 | manifested | moving | -2.03 / -1.95 | 0.13 | -1.10 / -0.79 | 0.40 [0.09] | 0.18 [0.33] | 2.79 / 3.10 | – | ekf_warn=4.4, ndt_warn=1.1, cv_dev_error=55.2 | 0 |
| extr_yaw_top_20 | manifested | moving | -2.03 / -1.91 | 0.15 | -1.13 / -0.73 | 0.39 [0.09] | 0.18 [0.33] | 2.81 / 3.10 | – | ekf_warn=1.2, cv_dev_error=53.0 | 0 |
| extr_yaw_top_20 | manifested | moving | -2.03 / -1.74 | -0.19 | -1.00 / -0.14 | 0.36 [0.10] | 0.18 [0.33] | 2.73 / 3.14 | – | ekf_warn=2.3, cv_dev_error=39.5 | 0 |
| extr_yaw_top_50 | consequential | moving | -5.06 / -4.99 | 0.13 | -2.96 / -1.05 | 1.09 [0.05] | -0.38 [0.22] | 2.13 / 3.11 | -0.10 | ekf_warn=0.1, ndt_warn=0.0, pose_instability=1.4 | 0 |
| extr_yaw_top_50 | consequential | moving | -5.06 / -4.99 | 0.95 | -3.95 / -3.92 | 0.81 [0.09] | -0.05 [0.33] | 2.25 / 3.10 | – | ekf_warn=0.5, ndt_warn=0.3, pose_instability=10.3 | 1 |
| noise_all_005 | injected | moving | -0.08 / -0.01 | 0.06 | -0.24 / 0.05 | 0.04 [0.05] | 0.22 [0.22] | 2.99 / 3.11 | – | ekf_warn=18.0, ndt_warn=56.1 | 0 |
| noise_all_020 | injected | moving | -0.12 / -0.00 | 0.06 | -0.22 / 0.05 | 0.05 [0.05] | 0.25 [0.22] | 2.97 / 3.11 | – | ekf_warn=23.0, cv_dev_error=23.2 | 0 |
| noise_all_050 | injected | moving | -0.18 / -0.01 | 0.07 | 0.41 / 0.06 | 0.08 [0.05] | 0.22 [0.22] | 2.68 / 3.11 | – | ekf_warn=3.5, cv_dev_error=1.2 | 0 |
| range_all_08 | manifested | moving | 0.04 / 0.01 | -0.02 | 0.22 / 0.17 | 0.21 [0.05] | 0.47 [0.47] | 2.98 / 3.11 | -0.00 | ekf_warn=0.1, ekf_error=1.2, lem_warn=1.0, lem_error=1.2, ndt_warn=0.1, pose_instability=60.3 | 0 |
| range_all_15 | injected | moving | -1.75 / -0.04 | -0.37 | -0.59 / -0.01 | 0.14 [0.05] | 0.25 [0.22] | 3.01 / 3.11 | – | ekf_warn=6.0, cv_dev_error=25.0 | 0 |
| range_all_30 | injected | moving | 0.22 / -0.01 | -0.10 | -0.37 / 0.05 | 0.06 [0.05] | 0.25 [0.22] | 3.03 / 3.11 | – | ekf_warn=56.7, cv_dev_error=25.3 | 0 |
| relay_nominal | injected | parked 17.0 s | -0.07 / -0.01 | 0.05 | 0.43 / 0.07 | 0.07 [0.06] | 0.07 [0.22] | 2.99 / 3.10 | – | ekf_warn=1.0, ndt_warn=98.1, cv_dev_error=30.0 | 0 |
| relay_nominal | injected | moving | 0.10 / -0.01 | 0.07 | 0.46 / 0.09 | 0.06 [0.06] | 0.22 [0.22] | 2.95 / 3.13 | – | ekf_warn=2.8, cv_dev_error=8.6 | 0 |
| relay_nominal | injected | moving | 0.07 / -0.01 | -0.05 | 0.46 / 0.09 | 0.13 [0.03] | 0.22 [0.22] | 2.94 / 3.10 | – | ekf_warn=0.7, cv_dev_error=86.7 | 0 |
| relay_nominal | injected | moving | 0.09 / 0.01 | -0.05 | 0.43 / 0.11 | 0.04 [0.03] | 0.22 [0.22] | 2.95 / 3.10 | – | ekf_warn=1.7, cv_dev_error=68.7 | 0 |
| relay_nominal | injected | moving | -0.11 / 0.01 | -0.09 | 0.38 / 0.12 | 0.06 [0.19] | 0.33 [0.33] | 2.85 / 3.10 | – | ekf_warn=5.3, ndt_warn=5.2, cv_dev_error=61.0 | 0 |
| relay_nominal | injected | moving | -0.12 / 0.01 | -0.09 | 0.35 / 0.13 | 0.06 [0.16] | 0.33 [0.33] | 2.81 / 3.09 | – | ekf_warn=9.0, ndt_warn=15.7, cv_dev_error=59.7 | 0 |
| relay_nominal | injected | parked 5.3 s | -0.11 / 0.02 | -0.09 | -0.30 / 0.15 | 0.05 [0.06] | 0.32 [0.22] | 2.84 / 3.06 | – | ekf_warn=3.4, cv_dev_error=14.5 | 0 |
| sector_top_120 | injected | parked 10.1 s | 0.10 / -0.00 | 0.06 | 0.52 / 0.10 | 0.05 [0.06] | 0.25 [0.25] | 3.00 / 3.11 | – | ekf_warn=0.4, cv_dev_error=22.2 | 0 |
| sector_top_240 | injected | moving | 0.11 / -0.01 | 0.07 | 0.23 / 0.06 | 0.06 [0.05] | 0.25 [0.22] | 3.04 / 3.11 | – | ekf_warn=0.3 | 0 |
