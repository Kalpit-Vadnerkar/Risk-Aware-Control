# Lateral acceleration check (review notes, section 1)

13 fault-free drives (6 nominal + 7 relay-nominal), 21378 NDT samples moving > 1 m/s. Rates over 0.5 s. |a_lat| max 0.90 m/s^2, p99 0.81.

| abs(a_lat) bin (m/s^2) | n | K rate mean / rms (deg/s) | kin - truth mean / rms (deg/s) | Y rate rms (m/s) | Y angle mean / rms (deg) | truth slip mean / rms (deg) |
|---|---|---|---|---|---|---|
| 0-0.5 | 18795 | +0.109 / 0.210 | +0.108 / 0.213 | 0.032 | -0.03 / 0.41 | -0.03 / 0.27 |
| 0.5-1.0 | 2583 | +0.436 / 0.497 | +0.435 / 0.503 | 0.051 | -0.67 / 0.86 | -0.69 / 0.76 |

Means are signed by turn direction (positive = the same sign as the turn).

- slope of K against signed a_lat: +0.7508 per m/s^2 (intercept -0.0082)
- slope of kin_gt against signed a_lat: +0.7483 per m/s^2 (intercept -0.0090)
- slope of Yang against signed a_lat: -0.9302 per m/s^2 (intercept +0.1385)
- slope of slip against signed a_lat: -0.9587 per m/s^2 (intercept +0.1381)

## 3 s window residual (what sets sigma) by peak abs(a_lat) in the window

sigma used by v2: C 0.0211 deg, K 0.2097 deg, Y 0.0224 m

| peak abs(a_lat) (m/s^2) | windows | C rms (deg) | K rms (deg) | Y rms (m) |
|---|---|---|---|---|
| 0-0.5 | 1598 | 0.0191 | 0.1354 | 0.0181 |
| 0.5-1.0 | 423 | 0.0259 | 0.3803 | 0.0328 |

## Slip-aware correction: fit on 6 nominal drives, test on 7 relay-nominal drives

- K rate = a w + b v^2 w: a = +0.0180 (scale), b = +0.001932 s^2/m^2 (understeer); scale-only fit a = +0.0409
- Y angle = s a_lat: s = -0.882 deg per m/s^2

| test set, abs(a_lat) bin | n | K rms raw / scale-only / scale+understeer (deg/s) | Y angle rms raw / corrected (deg) |
|---|---|---|---|
| 0-0.5 | 10004 | 0.208 / 0.166 / 0.145 | 0.40 / 0.39 |
| 0.5-1.0 | 1418 | 0.508 / 0.259 / 0.263 | 0.85 / 0.51 |
| 0-all | 11422 | 0.264 / 0.180 / 0.164 | 0.48 / 0.41 |
