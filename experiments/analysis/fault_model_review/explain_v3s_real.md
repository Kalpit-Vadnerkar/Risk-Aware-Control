# explain_v3s explain step on the real fault trials (explain only)

| set | trials | detected (v2 / v3) | side decided (v2 / v3) | right side (v2 / v3) | v3 best model (top) | v3 decision s median (v2) |
|---|---|---|---|---|---|---|
| dev IMU | 31 | 31 / 31 | 31 / 31 | 31 / 31 | gyro:b+c 12, gyro:b 10, gyro:c 5, gyro:b+d+c 3 | 1.71 (1.71) |
| dev LiDAR | 27 | 18 / 18 | 14 / 15 | 11 / 13 | ndt_both:a 4, ndt_yaw:spline 3, ndt_yaw:a+d 2, ndt_lat:a 2 | 4.31 (2.17) |
| held-out LiDAR | 29 | 29 / 29 | 29 / 29 | 29 / 29 | ndt_both:a 18, ndt_yaw:a+d 6, ndt_lat:a 3, ndt_yaw:a 2 | 0.70 (0.71) |

Trials where v2 and v3 differ in side:

- lidar_decim_all_001__goal_007__t1_20261129_164736 (decimate): v2 ndt / v3 none (none; channel consistency)
- lidar_decim_all_005__goal_007__t1_20261129_164337 (decimate): v2 gyro / v3 ndt (ndt_lat:d; channel consistency)
- lidar_decim_all_ramp__goal_007__t1_20261129_175238 (decimate): v2 None / v3 gyro (gyro:b+d+c; channel consistency)
- lidar_range_all_15__goal_007__t1_20261129_165904 (range): v2 gyro / v3 ndt (ndt_yaw:spline; channel consistency)
- lidar_range_all_30__goal_007__t1_20261129_165417 (range): v2 gyro / v3 ndt (ndt_yaw:spline; channel consistency)
