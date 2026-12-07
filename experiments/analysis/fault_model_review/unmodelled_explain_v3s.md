# Faults outside the library: explain step explain_v3s (open-loop injection)

1206 injections: 13 fault-free drives x onsets every 20 s (moving > 2 m/s; 'turn' = truth yaw rate > 0.1 rad/s within 8 s) x 18 faults. Side = the best model's side at the final decision. Side right = the faulty sensor's side (v2 has no steering side). Ahead = the fault's total effect on C, K, Y at decision + 10 s, model vs truth, 1/sigma weighted; good = relative error <= 0.3.

| fault | library | n | detected | detect s (median) | side right | side wrong | undecided | best model (top) | ahead scored | point good | rel. error median | band covers truth | band width median |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| gyro_bias | yes | 67 | 67 | 0.22 | 64 | 3 | 0 | gyro:b 36, gyro:b+d+c 11, gyro:c 8 | 67 | 44 | 0.05 | 67 | 2.87 |
| gyro_scale | yes | 67 | 48 | 0.77 | 45 | 3 | 0 | gyro:c 31, gyro:b+c 5, gyro:b 5 | 46 | 31 | 0.16 | 45 | 14.84 |
| gyro_frozen | yes | 67 | 53 | 1.55 | 53 | 0 | 0 | gyro:b+c 35, gyro:b+d+c 6, gyro:b+d 5 | 53 | 37 | 0.13 | 51 | 2.86 |
| ndt_yaw_step | yes | 67 | 67 | 0.02 | 67 | 0 | 0 | ndt_both:a 49, ndt_yaw:a 18 | 67 | 67 | 0.01 | 67 | 1.75 |
| ndt_lat_step | yes | 67 | 67 | 0.02 | 67 | 0 | 0 | ndt_lat:a 45, ndt_both:a 22 | 67 | 67 | 0.03 | 67 | 0.18 |
| gyro_sine | no | 67 | 67 | 0.52 | 62 | 5 | 0 | gyro:b+d+c 36, gyro:spline 14, gyro:b+d 4 | 58 | 0 | 61.40 | 58 | 154.09 |
| gyro_intermit | no | 67 | 67 | 0.15 | 65 | 2 | 0 | gyro:b 29, gyro:b+d+c 19, gyro:spline 6 | 67 | 2 | 0.92 | 67 | 6.82 |
| gyro_drift | no | 67 | 67 | 1.05 | 64 | 3 | 0 | gyro:b+d 46, gyro:b+c 9, gyro:c 4 | 67 | 47 | 0.05 | 64 | 1.25 |
| gyro_bias_scale | no | 67 | 67 | 0.30 | 65 | 2 | 0 | gyro:b 36, gyro:b+c 11, gyro:c 9 | 67 | 37 | 0.17 | 67 | 3.75 |
| gyro_delay | no | 67 | 47 | 3.35 | 44 | 3 | 0 | gyro:spline 13, gyro:b+c 9, gyro:b+d 8 | 42 | 1 | 11.36 | 42 | 41.12 |
| ndt_yaw_drift | no | 67 | 67 | 1.05 | 59 | 8 | 0 | ndt_yaw:d 43, ndt_both:spline 13, gyro:b 6 | 67 | 56 | 0.06 | 64 | 1.72 |
| ndt_yaw_sine | no | 67 | 67 | 0.12 | 50 | 17 | 0 | ndt_yaw:spline 45, gyro:b+d 8, ndt_yaw:d 5 | 67 | 0 | 71.46 | 66 | 104.39 |
| ndt_yaw_lat | no | 67 | 67 | 0.02 | 67 | 0 | 0 | ndt_both:a 67 | 67 | 67 | 0.02 | 67 | 0.00 |
| ndt_lat_drift | no | 67 | 67 | 0.70 | 66 | 1 | 0 | ndt_lat:d 53, ndt_both:spline 9, ndt_lat:spline 3 | 67 | 56 | 0.07 | 66 | 1.85 |
| ndt_lon_step | no | 67 | 32 | 4.47 | 31 | 1 | 0 | ndt_lat:d 16, ndt_both:spline 12, ndt_lat:a+d 3 | 32 | 17 | 0.29 | 30 | 1.88 |
| ndt_latency | no | 67 | 47 | 0.12 | 47 | 0 | 0 | ndt_both:spline 17, ndt_yaw:a+d 12, ndt_both:a 9 | 27 | 0 | 21.70 | 19 | 24.35 |
| steer_offset | no | 67 | 67 | 0.32 | 67 | 0 | 0 | steer:c 40, steer:b 16, steer:spline 6 | 67 | 55 | 0.09 | 67 | 1.95 |
| steer_scale | no | 67 | 33 | 2.42 | 33 | 0 | 0 | steer:c 20, steer:spline 7, steer:b+c 4 | 33 | 19 | 0.23 | 33 | 1.49 |

By onset place (unmodelled faults only):

| where | detected | side right | point good / scored | band covers / scored |
|---|---|---|---|---|
| straight | 541/650 | 522/541 | 282/513 | 503/513 |
| turn | 221/221 | 198/221 | 75/215 | 207/215 |
