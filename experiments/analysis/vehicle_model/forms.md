# Vehicle model forms vs AWSIM ground truth

Fit on the 6 nominal drives (9954 samples), tested on the 7 relay-nominal drives (11415). Turn speeds (|a_lat| >= 0.5): p5/p50/p95 = 2.5 / 3.3 / 4.5 m/s.

## Yaw rate r = v tan(delta) / (L D(v))

| form | parameters | rms train / turns (deg/s) | rms test / turns (deg/s) | dBIC train |
|---|---|---|---|---|
| kinematic (D = 1) | - | 0.259 / 0.463 | 0.264 / 0.480 | 8695 |
| textbook (1 + B v^2) | v2=0.0027562 | 0.175 / 0.263 | 0.179 / 0.286 | 844 |
| slip-velocity (1 + C v) | v=0.012666 | 0.171 / 0.253 | 0.173 / 0.262 | 465 |
| constant (1 + A) | 1=0.039902 | 0.188 / 0.262 | 0.187 / 0.259 | 2344 |
| current (1 + A + B v^2) | 1=0.017258, v2=0.0019135 | 0.167 / 0.245 | 0.171 / 0.258 | 0 |
| 1 + A + C v | 1=-0.022987, v=0.019072 | 0.169 / 0.255 | 0.172 / 0.272 | 180 |

## Sideslip at base_link

| form | s | rms train / turns (deg) | rms test / turns (deg) | dBIC train |
|---|---|---|---|---|
| s a_lat (linear tyres) | -0.015889 | 0.286 / 0.298 | 0.257 / 0.284 | 0 |
| s' r (slip-velocity tyres) | -0.053068 | 0.292 / 0.301 | 0.259 / 0.289 | 406 |
