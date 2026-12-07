# Framework v3 (per-sensor error model) vs v2, offline: heldout split (framework_eval_v3.py)

Futures band: on. Twin horizon 60 s. Same trials, same twin, same response rules; v2 numbers recomputed from v2's saved rows on the same trial set.

| trial | truth | AW | v2 side / choice -> outcome | v3 detect | v3 side @ | v3 best (+hyps) | v3 decide | v3 choice -> outcome |
|---|---|---|---|---|---|---|---|---|
| lidar_extr_dy_all_10 g07 t2_20261129_215510 | extrinsic dy_m=1.0 | CONSEQ@2.7 | ndt / correct -> ok (0.46 m) | 0.04 consistency | ndt 0.0 | ndt_both:a (7) | 0.8 | correct -> ok (0.26 m) |
| lidar_extr_dy_all_10 g07 t3_20261129_215854 | extrinsic dy_m=1.0 | CONSEQ@2.8 | ndt / correct -> ok (0.45 m) | 0.01 consistency | ndt 0.0 | ndt_both:a (7) | 0.8 | correct -> ok (0.26 m) |
| lidar_extr_dy_all_10 g07 t4_20261129_220238 | extrinsic dy_m=1.0 | CONSEQ@2.8 | ndt / correct -> ok (0.45 m) | 0.00 consistency | ndt 0.0 | ndt_both:a (6) | 1.0 | correct -> ok (0.31 m) |
| lidar_extr_dy_all_10 g12 t1_20261129_204029 | extrinsic dy_m=1.0 | CONSEQ@2.0 | ndt / correct -> ok (0.67 m) | 0.06 consistency | ndt 0.1 | ndt_lat:a (7) | 0.9 | correct -> ok (0.41 m) |
| lidar_extr_dy_all_10 g12 t2_20261129_204624 | extrinsic dy_m=1.0 | CONSEQ@2.0 | ndt / correct -> ok (0.74 m) | 0.01 consistency | ndt 0.0 | ndt_lat:a (7) | 0.8 | correct -> ok (0.52 m) |
| lidar_extr_dy_all_10 g12 t3_20261129_205211 | extrinsic dy_m=1.0 | CONSEQ@2.2 | ndt / correct -> CONSEQ@2.0 | 0.09 consistency | ndt 0.1 | ndt_lat:a (7) | 0.9 | correct -> ok (0.53 m) |
| lidar_extr_yaw_all_05 g12 t2_20261129_190022 | extrinsic dyaw_deg=0.5 | ok (0.13 m) | ndt / monitor -> ok (0.19 m) | 0.03 consistency | ndt 0.0 | ndt_both:a (5) | 0.8 | monitor -> ok (0.16 m) |
| lidar_extr_yaw_all_05 g12 t3_20261129_190625 | extrinsic dyaw_deg=0.5 | ok (0.11 m) | ndt / monitor -> ok (0.08 m) | 0.02 consistency | ndt 0.0 | ndt_both:a (7) | 1.0 | monitor -> ok (0.14 m) |
| lidar_extr_yaw_all_20 g07 t2_20261129_211839 | extrinsic dyaw_deg=2.0 | ok (0.41 m) | ndt / monitor -> ok (0.31 m) | 0.01 consistency | ndt 0.0 | ndt_both:a (6) | 0.8 | monitor -> ok (0.31 m) |
| lidar_extr_yaw_all_20 g07 t3_20261129_212251 | extrinsic dyaw_deg=2.0 | ok (0.41 m) | ndt / monitor -> ok (0.31 m) | 0.00 consistency | ndt 0.0 | ndt_both:a (5) | 1.0 | monitor -> ok (0.30 m) |
| lidar_extr_yaw_all_20 g07 t4_20261129_212645 | extrinsic dyaw_deg=2.0 | ok (0.37 m) | ndt / monitor -> ok (0.29 m) | 0.01 consistency | ndt 0.0 | ndt_both:a (5) | 1.0 | monitor -> ok (0.28 m) |
| lidar_extr_yaw_all_20 g12 t3_20261129_191736 | extrinsic dyaw_deg=2.0 | ok (0.37 m) | ndt / monitor -> ok (0.30 m) | 0.06 consistency | ndt 0.1 | ndt_both:a (5) | 1.1 | monitor -> ok (0.28 m) |
| lidar_extr_yaw_all_20 g12 t5_20261129_201015 | extrinsic dyaw_deg=2.0 | ok (0.37 m) | ndt / monitor -> ok (0.30 m) | 0.01 consistency | ndt 0.0 | ndt_both:a (5) | 1.0 | monitor -> ok (0.28 m) |
| lidar_extr_yaw_all_50 g07 t2_20261129_213057 | extrinsic dyaw_deg=5.0 | CONSEQ@4.0 | ndt / correct -> ok (0.37 m) | 0.32 consistency | ndt 0.3 | ndt_yaw:a (7) | 1.1 | correct -> ok (0.24 m) |
| lidar_extr_yaw_all_50 g07 t3_20261129_213443 | extrinsic dyaw_deg=5.0 | CONSEQ@3.7 | ndt / correct -> ok (0.19 m) | 0.00 consistency | ndt 0.0 | ndt_both:a (5) | 0.8 | stop -> ok (0.19 m) |
| lidar_extr_yaw_all_50 g07 t4_20261129_213831 | extrinsic dyaw_deg=5.0 | CONSEQ@3.6 | ndt / correct -> ok (0.16 m) | 0.06 consistency | ndt 0.1 | ndt_both:a (6) | 0.9 | correct -> ok (0.19 m) |
| lidar_extr_yaw_all_50 g12 t1_20261129_192353 | extrinsic dyaw_deg=5.0 | CONSEQ@6.5 | ndt / monitor -> ok (0.74 m) | 0.09 consistency | ndt 0.1 | ndt_both:a (5) | 0.9 | correct -> ok (0.18 m) |
| lidar_extr_yaw_all_50 g12 t2_20261129_192821 | extrinsic dyaw_deg=5.0 | CONSEQ@2.7 | ndt / monitor -> ok (0.73 m) | 0.03 consistency | ndt 0.0 | ndt_both:a (5) | 1.0 | monitor -> ok (0.73 m) |
| lidar_extr_yaw_all_50 g12 t3_20261129_193218 | extrinsic dyaw_deg=5.0 | CONSEQ@2.9 | ndt / monitor -> ok (0.72 m) | 0.02 consistency | ndt 0.0 | ndt_both:a (5) | 0.8 | monitor -> ok (0.73 m) |
| lidar_extr_yaw_all_ramp g07 t2_20261129_2142 | extrinsic dyaw_deg=5.0 | ok (0.70 m) | ndt / correct -> ok (0.12 m) | 8.24 consistency | ndt 8.2 | ndt_yaw:a+d (5) | 9.0 | correct -> ok (0.16 m) |
| lidar_extr_yaw_all_ramp g07 t3_20261129_2146 | extrinsic dyaw_deg=5.0 | ok (0.69 m) | ndt / monitor -> ok (0.51 m) | 7.60 consistency | ndt 7.6 | ndt_yaw:a+d (5) | 8.4 | correct -> ok (0.14 m) |
| lidar_extr_yaw_all_ramp g07 t4_20261129_2151 | extrinsic dyaw_deg=5.0 | ok (0.67 m) | ndt / monitor -> ok (0.50 m) | 5.36 consistency | ndt 5.4 | ndt_yaw:a+d (5) | 6.2 | stop -> ok (0.10 m) |
| lidar_extr_yaw_all_ramp g12 t1_20261129_2016 | extrinsic dyaw_deg=5.0 | ok (0.16 m) | ndt / monitor -> ok (0.13 m) | 8.50 consistency | ndt 8.5 | ndt_yaw:a+d (5) | 9.3 | monitor -> ok (0.11 m) |
| lidar_extr_yaw_all_ramp g12 t2_20261129_2024 | extrinsic dyaw_deg=5.0 | ok (0.15 m) | ndt / monitor -> ok (0.14 m) | 7.14 consistency | ndt 7.1 | ndt_yaw:a+d (5) | 7.9 | monitor -> ok (0.08 m) |
| lidar_extr_yaw_all_ramp g12 t3_20261129_2032 | extrinsic dyaw_deg=5.0 | ok (0.16 m) | ndt / monitor -> ok (0.14 m) | 8.41 consistency | ndt 8.4 | ndt_yaw:a+d (5) | 9.2 | monitor -> ok (0.12 m) |
| lidar_extr_yaw_top_20 g12 t1_20261129_193627 | extrinsic dyaw_deg=2.0 | ok (0.40 m) | ndt / monitor -> ok (0.29 m) | 0.06 consistency | ndt 0.1 | ndt_both:a (7) | 0.9 | correct -> ok (0.19 m) |
| lidar_extr_yaw_top_20 g12 t2_20261129_194311 | extrinsic dyaw_deg=2.0 | ok (0.39 m) | ndt / monitor -> ok (0.29 m) | 0.06 consistency | ndt 0.1 | ndt_both:a (6) | 0.9 | monitor -> ok (0.33 m) |
| lidar_extr_yaw_top_20 g12 t3_20261129_194951 | extrinsic dyaw_deg=2.0 | ok (0.36 m) | ndt / monitor -> ok (0.30 m) | 0.02 consistency | ndt 0.0 | ndt_both:a (5) | 0.8 | monitor -> ok (0.29 m) |
| lidar_extr_yaw_top_50 g12 t1_20261129_195547 | extrinsic dyaw_deg=5.0 | CONSEQ@16.4 | ndt / monitor -> CONSEQ@3.9 | 0.01 consistency | ndt 0.2 | ndt_yaw:a (7) | 2.4 | monitor -> ok (0.73 m) |

## Summary

| family | version | detected | side right | twin fidelity | Autoware consequential | prevented | caused | harmless trials: stop / correct | choices | decision median (s) | pre-onset false alarms |
|---|---|---|---|---|---|---|---|---|---|---|---|
| lidar | v2 | 29/29 | 29/29 | 26/29 | 10 | 8/10 | 0 | 0 / 1 of 16 | {'correct': 10, 'monitor': 16} | 1.01 | 0 |
| lidar | v3 | 29/29 | 29/29 | 26/29 | 10 | 10/10 | 0 | 1 / 3 of 16 | {'correct': 11, 'monitor': 13, 'stop': 2} | 1.0 | 0 |
