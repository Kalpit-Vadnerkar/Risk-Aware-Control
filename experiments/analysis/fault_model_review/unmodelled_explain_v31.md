# Faults outside the library: explain step explain_v31 (open-loop injection)

1764 injections: 19 fault-free drives x onsets every 20 s (moving > 2 m/s; 'turn' = truth yaw rate > 0.1 rad/s within 8 s) x 18 faults. Side = the best model's side at the final decision. Side right = the faulty sensor's side (v2 has no steering side). Ahead = the fault's total effect on C, K, Y at decision + 10 s, model vs truth, 1/sigma weighted; good = relative error <= 0.3.

| fault | library | n | detected | detect s (median) | side right | side wrong | undecided | best model (top) | ahead scored | point good | rel. error median | band covers truth | band width median |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| gyro_bias | yes | 98 | 98 | 0.20 | 95 | 3 | 0 | gyro:b 60, gyro:c 12, gyro:b+c 10 | 98 | 72 | 0.04 | 98 | 2.91 |
| gyro_scale | yes | 98 | 70 | 0.60 | 67 | 3 | 0 | gyro:c 43, gyro:b 12, gyro:b+c 9 | 62 | 42 | 0.15 | 61 | 11.08 |
| gyro_frozen | yes | 98 | 82 | 1.36 | 82 | 0 | 0 | gyro:b+c 48, gyro:c 10, gyro:b+d 9 | 82 | 54 | 0.11 | 80 | 2.84 |
| ndt_yaw_step | yes | 98 | 98 | 0.02 | 98 | 0 | 0 | ndt_both:a 70, ndt_yaw:a 28 | 98 | 98 | 0.01 | 98 | 1.74 |
| ndt_lat_step | yes | 98 | 98 | 0.02 | 98 | 0 | 0 | ndt_lat:a 64, ndt_both:a 34 | 98 | 98 | 0.03 | 98 | 0.19 |
| gyro_sine | no | 98 | 98 | 0.49 | 96 | 2 | 0 | gyro:b+d+c 54, gyro:spline 27, gyro:b+c 6 | 87 | 0 | 77.11 | 87 | 161.64 |
| gyro_intermit | no | 98 | 98 | 0.12 | 97 | 1 | 0 | gyro:b 50, gyro:b+d+c 21, gyro:c 9 | 98 | 3 | 0.89 | 98 | 6.83 |
| gyro_drift | no | 98 | 98 | 0.95 | 91 | 7 | 0 | gyro:b+d 63, gyro:b+c 9, gyro:b+d+c 7 | 98 | 65 | 0.07 | 90 | 1.25 |
| gyro_bias_scale | no | 98 | 98 | 0.22 | 94 | 4 | 0 | gyro:b 56, gyro:b+c 18, gyro:c 13 | 98 | 61 | 0.11 | 97 | 3.45 |
| gyro_delay | no | 98 | 68 | 1.64 | 63 | 5 | 0 | gyro:spline 17, gyro:b+d 12, gyro:b+d+c 11 | 64 | 2 | 8.71 | 64 | 34.00 |
| ndt_yaw_drift | no | 98 | 98 | 0.90 | 85 | 13 | 0 | ndt_yaw:d 52, ndt_both:spline 24, gyro:b 10 | 98 | 81 | 0.06 | 92 | 1.75 |
| ndt_yaw_sine | no | 98 | 98 | 0.12 | 68 | 30 | 0 | ndt_yaw:spline 65, gyro:b+d 19, gyro:b+c 6 | 98 | 0 | 71.32 | 97 | 104.38 |
| ndt_yaw_lat | no | 98 | 98 | 0.02 | 98 | 0 | 0 | ndt_both:a 98 | 98 | 98 | 0.02 | 98 | 0.00 |
| ndt_lat_drift | no | 98 | 98 | 0.65 | 97 | 1 | 0 | ndt_lat:d 71, ndt_both:spline 21, ndt_lat:spline 4 | 98 | 85 | 0.07 | 97 | 1.83 |
| ndt_lon_step | no | 98 | 49 | 8.50 | 48 | 1 | 0 | ndt_lat:d 32, ndt_both:spline 10, ndt_lat:a+d 4 | 49 | 24 | 0.32 | 46 | 1.84 |
| ndt_latency | no | 98 | 69 | 0.05 | 69 | 0 | 0 | ndt_yaw:a+d 21, ndt_both:spline 20, ndt_both:a 14 | 39 | 0 | 26.94 | 28 | 28.66 |
| steer_offset | no | 98 | 98 | 0.43 | 98 | 0 | 0 | steer:c 57, steer:b 28, steer:b+c 9 | 98 | 84 | 0.05 | 98 | 1.89 |
| steer_scale | no | 98 | 45 | 3.22 | 45 | 0 | 0 | steer:b+c 18, steer:c 17, steer:spline 7 | 45 | 32 | 0.17 | 45 | 2.21 |

By onset place (unmodelled faults only):

| where | detected | side right | point good / scored | band covers / scored |
|---|---|---|---|---|
| straight | 788/949 | 762/788 | 417/755 | 738/755 |
| turn | 325/325 | 287/325 | 118/313 | 299/313 |
