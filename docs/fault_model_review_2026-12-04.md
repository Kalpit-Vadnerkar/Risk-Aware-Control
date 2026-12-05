# Fault-model review checks (2026-12-04)

Checks run on the review notes ("Fault Models, Step by Step: Review Notes", Google Drive).
Offline, cache only; v2 (`framework_eval_v2.py`, frozen) is not changed. Outputs in
`experiments/analysis/fault_model_review/`.

## 1. Twin horizon (notes section 7): keep 60 s

`review_twin_horizon.py`, from the saved v2 results, no new simulation.

- Rollouts that end in a violation: median 4.8 s after the decision (estimated fault), but
  p90 22 s, max 39.5 s. 24 of 70 violate later than 10 s, 6 later than 30 s.
- The late ones are the slow faults: gyro bias 0.008, NDT lateral 0.3 / 1.0 m, frozen gyro on a
  straight, and nearly all under *monitor* or *none*.
- Choice re-derived with a shorter horizon (prevention judged on the full 60 s):

  | H (s) | prevented | changed choices |
  |---|---|---|
  | 3 | 7/30 | 23/66 |
  | 10 | 17/30 | 11/66 |
  | 20 | 24/30 | 3/66 |
  | 30 | 25/30 | 2/66 |
  | 60 | 27/30 | 0 |

  No horizon causes a consequence; a short one passes monitor where it fails later.
- The "settles within ~3 s" impression comes from correct and stop rollouts. Option 3 of the
  notes fits the data: a short horizon is enough for stop and correct, but monitor and
  slow-drift futures need the long one.

## 2. Lateral acceleration (notes section 1): both kinematic witnesses degrade

`review_lateral_accel.py`: 13 fault-free drives, 21 378 samples. The largest lateral
acceleration is only 0.9 m/s^2, so this covers gentle driving only.

| abs(a_lat) | K rate rms | kinematic minus truth, signed mean | truth slip at base_link, signed mean |
|---|---|---|---|
| < 0.5 m/s^2 | 0.21 deg/s | +0.11 deg/s | -0.03 deg |
| 0.5 - 1.0 | 0.50 deg/s | +0.44 deg/s | -0.69 deg |

- **K.** The bicycle model over-predicts the yaw rate by 0.75 deg/s per m/s^2. That is
  understeer plus steering scale, and it is the bicycle model itself: the gyro agrees with
  truth.
- **Y.** The rear axle really slips: -0.96 deg per m/s^2 in AWSIM truth, and NDT sees it
  correctly. "Kinematic sideslip ~0 at the rear axle" is therefore not true in AWSIM. State it
  as a limitation.
- **Correction.**
  - Model: K rate = (A + B v^2) w with A = 0.018, B = 0.00193 s^2/m^2; Y angle = -0.88 deg per
    m/s^2 of lateral acceleration.
  - Fitted on the 6 nominal drives and tested on the 7 relay-nominal drives.
  - K rms falls from 0.264 to 0.164 deg/s overall and from 0.51 to 0.26 in turns. Y in turns
    falls from 0.85 to 0.51 deg.
  - sigma_K falls from 0.210 to 0.111 deg.

## 3. Faults outside the library, v2 vs a per-sensor error model (notes section 3)

### The two explain steps compared

`explain_v3.py` (prototype) and `explain_v3s.py` (the same, with the slip-aware K).

- **Hypothesis.** Which single sensor is wrong (gyro, NDT, steering), or none.
- **Error model.** Each sensor has the standard sensor-error model, nested by complexity:
  - gyro: b + d t + c w;
  - NDT heading and NDT lateral: a + d t;
  - steering: b + c delta;
  - plus a free curve (linear spline, 1 s knots) for any shape.
- **v2's models are special cases.** Bias = {b}, scale = {c}, frozen = {b, c} with c = -1,
  NDT step = {a}.
- **Unchanged from v2:** the channels, the offsets, the deflation, BIC, the margin of 10 and
  the plausible set.
- **Settling.** Settled = the same *sensor*, and the predicted effect at alarm + 10 s is
  stable. Asking for the same named model made the IMU decisions 3 s slower.
- **K alarm.** Adds the steering witness. Floor = 1.2 x the nominal maximum: 1.35 deg, or
  1.21 deg with the slip-aware K. No crossings in the 0.42 h of held-out fault-free driving.
- **Error futures (section 7 idea).** Hold, trend, and the worst recent rate in either sign,
  added to the plausible models' predictions.

### Test 1: open-loop injection

`review_unmodelled.py`.

- **Set-up.** 18 faults (5 library controls, 13 unmodelled) x 67 onsets on the 13 fault-free
  drives = 1206 injections.
- **Scope.** It does not simulate Autoware's reaction. It tests detection, isolation and
  sizing, not the response.
- **"Ahead"** = the fault's effect on C, K and Y at decision + 10 s.

| | v2 | v3 | v3 + slip-aware K |
|---|---|---|---|
| library: right side | 296/302 | 290/302 | 296/302 |
| library: ahead point within 30 % | 258/299 | 243/300 | 246/300 |
| library: band covers truth | 282/299 | 294/300 | 297/300 |
| unmodelled: detected | 662/871 | 761/871 | 762/871 |
| unmodelled: right side | 557 (84 %) | 662 (87 %) | **720 (94 %)** |
| unmodelled: wrong side | 105 | 99 | **42** |
| unmodelled: ahead point within 30 % | 110/628 | 347/729 | 357/728 |
| unmodelled: band covers truth | 166/628 (26 %) | 706/729 | **710/728 (98 %)** |

By fault (v2 -> v3s, right side / band covers):

- **Steering offset and steering scale.** v2 never detects them (0/67 and 0/67). v3s detects
  67 and 33, and isolates 67/67 and 33/33.
- **NDT heading oscillation.** Right side rises from 2 to 50 of 67 (v2 blamed the gyro, which
  is the dangerous direction). The remaining 17 errors are in turns.
- **Gyro drift.** Ahead point rises from 0 to 47; NDT heading drift from 0 to 56; NDT lateral
  drift from 0 to 56.
- **Oscillating and intermittent errors** (gyro sine, gyro intermittent, NDT sine). No model
  predicts them (0-2 point good). The band covers them only through the futures, and it is
  then 7-150x wide: the honest answer is "unpredictable", which pushes toward stop.
- **Blind spots that remain.** NDT longitudinal shift (32/67 detected, late), NDT latency
  (47/67), gyro latency (47/67).

**Cost of the band.** For well-behaved faults the median band is 1.2-3.8x the true effect.
The "worst rate, either sign" future assumes the error can reverse, and the response stage
would pay for that with extra stops. That has not been measured: it needs the twin.

### Test 2: the real closed-loop trials

`review_v3_real.py`, explain step only.

| set | right side v2 | right side v3s | decision median v2 | decision median v3s |
|---|---|---|---|---|
| dev IMU | 31/31 | 31/31 | 1.71 s | 1.71 s |
| dev LiDAR | 11/14 | 13/15 | 2.17 s | 4.31 s |
| held-out LiDAR | 29/29 | 29/29 | 0.71 s | 0.70 s |

## 4. The per-sensor model in the twin (2026-12-05)

`framework_eval_v3.py`: v2's response stage (hold-out at the side, then monitor / correct /
stop, the least disruptive predicted safe under every hypothesis, 60 s horizon) driven by
`explain_v3s`. v2 and the twin's source are not edited; the twin's two fault hooks are wrapped
so a fitted sensor-error curve becomes a fault window (`gyro_gen`: b + d t + c w_twin + spline;
`ndt_gen`: the fitted offset, continued at its last rate). Same trials as v2.

Three fixes were needed before the comparison was fair (found on dev trials, so the numbers
below are development evidence, not held-out):
- **Gyro gain bound** (`explain_v3.C_MAX = 1`, gain 0-2). One sample after a change the scale
  term is not identified (c = -103 on a straight); in the twin's closed loop it spins the car,
  and the early check stopped harmless drives. v2 had the equivalent bound (k > 0.1); v3's was
  dead code.
- **Early check uses v2's level models only** (gyro b, gyro c, NDT heading a, NDT lateral a):
  drift, two-component and spline fits are not identified at the hold-out.
- **Correction tracks.** After "correct" each NDT hypothesis is subtracted by its own estimate,
  re-fitted continuously and following with a 2 s lag (v2's lag for a ramp). Subtracting the
  decision-time extrapolation instead made every plausible drift fail "correct" over 60 s.
  The counterfactual against the true fault still subtracts the best estimate, untracked.

| | dev IMU | dev LiDAR | held-out LiDAR |
|---|---|---|---|
| right side v2 / v3 | 31/31 / 31/31 | 11/14 / 13/15 | 29/29 / 29/29 |
| prevented v2 / v3 | 16/17 / 16/17 | 3/3 / 2/3 | 8/10 / 7/10 |
| caused | 0 / 0 | 0 / 0 | 0 / 0 |
| harmless: monitor / correct / stop, v2 | 13 / 0 / 0 | 14 / 1 / 0 | 15 / 1 / 0 |
| harmless: monitor / correct / stop, v3 | 3 / 10 / 0 | 7 / 7 / 1 | 12 / 4 / 0 |

- **Both losses are the same fault**, a 5 deg LiDAR yaw on goal_007 (dev t1, held-out t3).
  v3's best model is `ndt_both:a`: -5.03 deg plus a 0.06 m lateral part (plausibly real: the
  LiDAR rotates about its own mount, which moves base_link sideways). With it the twin
  predicts the car stays on the road under monitor; with the true (yaw-only) window it leaves
  at 4.4 s. A 6 cm difference flips the verdict: the response is safe under every plausible
  *model* but not under each model's *parameter* uncertainty.
- **Harmless trials end in "correct" more often**, mostly gyro bias 0.03 kept substituted (a
  real fault, the car drives on without it). Not a stop. One harmless stop: a 30 % LiDAR range
  cut explained by an NDT spline.
- **The futures band** (dev, `--no-futures` run): changes 2 of 58 choices and prevents
  nothing more. It causes the one harmless stop (range cut 30 %: stop instead of monitor) and
  one monitor -> correct (LiDAR yaw ramp). On these trials it is cost without benefit; its
  case rests on the open-loop coverage of unmodelled faults (98 % vs 26 %).
- **Reading.** On library faults the per-sensor model equals v2 at isolation and is slightly
  worse at prevention (25/30 vs 27/30), from one borderline fault. Its advantage is on faults
  outside the library (section 3), which the recorded trials do not contain. Closed-loop
  evidence for it needs new recordings with unmodelled faults (steering offset, NDT drift or
  oscillation, gyro drift).

## Not done yet

- **Parameter uncertainty in the response.** Add each plausible model's confidence interval
  (e.g. +-2 sigma on theta) as hypotheses; the one v3 loss is a 6 cm parameter question.
- **Closed-loop unmodelled faults.** Record steering offset, NDT drift / oscillation and gyro
  drift trials; the twin cannot simulate a steering-sensor fault yet (MPC reads the measured
  steer).
- **Section 2: continuous fitting.** It needs its own false-alarm calibration first.
- **Fix the futures band.** Make it state-dependent: a scale error's future depends on the
  route curvature, not on the recent rate.
- **Tuning on the test data.** The prototype was adjusted after seeing the injection results:
  - the smoothness of the free curve;
  - settling on the sensor rather than the model;
  - the step exclusion in the futures.

  Before it is frozen, re-test it on fresh onsets, or on different fault magnitudes.
