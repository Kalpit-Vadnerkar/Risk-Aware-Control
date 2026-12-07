# Pre-registration: where the forecaster should matter

Written 2026-11-28, **before** any of the data that evaluates it.
- Context: `experiments/analysis/h30_30_ego6/forecaster_relevance_review.md`
  and `layer1_gate_ablation/summary.md`. On the 24 IMU trials (road
  departure, 3 s horizon), neither the ST-GAT forecast nor the Layer 1 gate
  is necessary.
- Kalpit's position (2026-11-28): the forecaster makes sense for the general
  architecture. The null result comes from (a) the easy scenarios tested and
  (b) error growth that ignores the future motion.
- Approach: add harder scenarios where a forecaster should plausibly have an
  edge. Do not invent scenarios to make it win.

Rules:
- Any change to this file after evaluation data arrives is logged below with
  the date and the reason.
- The 24 existing trials are **development data**. Results on them are never
  quoted as evidence for these hypotheses.

## Fixed metrics (for every hypothesis)

1. Catches / lead time at 1% nominal FAR.
2. The same at a matched harmless-trial in-alarm share of 0.10. Both are
   always reported.
3. Brier and reliability of P(violation) on fault windows.
4. Energy score of the counterfactual spread vs truth (forecast quality,
   reported separately from consequence).
5. Three-tier labels (`experiment_plan.md`). The thresholds are unchanged from
   the gate ablation: manifested is |ψ|>0.34° or |lat|>0.06 m. A departure is
   the existing road-margin label with the 5 cm graze rule. **Consequential**
   (from 2026-11-29) is a road departure **or a lane exit**: the vehicle
   centre more than 1.5 m from its reference path, i.e. in another lane.
   - Route lanes have a median width of 3.0–3.2 m; the vehicle is 1.90 m wide.
   - Nominal drives stay within 0.89 m of the path.
   - |dev| > 0.6 m (body over the lane line) is reported as a descriptor only,
     because nominal driving reaches it once.
6. Stops during the fault window (where, and the light ahead) are reported
   with every trial. The light phase is a confound, not a stratum: AWSIM's
   lights run on a fixed cycle, so it follows the trial's timing.

Comparators, always the same set:
- ST-GAT
- CV
- CTRV
- CV / CTRV with the kinematic key
- CV with the embedding key, reported as "learned retrieval, simple forecast"
- Autoware's planned trajectory

The trials are independent units; the windows are not. Report counts of
independent situations (route × fault onset location), not only window counts.

## H1: forecast-driven error growth (fixes the model–code mismatch)

The code (`layer2_consequence_estimation.py:pose_counterfactuals`) grows the
heading error as ψ₀ + ė·t, a constant rate. The formulation in
`architecture.md` grows it as ∫ g(ω_true(s), v(s)) ds over the horizon. Under
a gyro-scale fault the error rate is (k−1)·ω(s), so it depends on the future
yaw rate, which only a forecast supplies. Under bias it is constant, and under
stuck it is −ω(s).

- **Change.** Estimate the fault-model parameters from evidence: bias b, scale
  k, or a stuck flag, from the past 3 s of step gaps against the rate sensor.
  Then integrate the error over the horizon using the yaw-rate profile *of each
  counterfactual*. This is a joint, not rigid, rotation.
- **Prediction if the forecaster matters:**
  - On scale and stuck faults with a turn inside the horizon, ST-GAT gives
    longer lead than CV/CTRV at matched harmless alarms.
  - CV, which has a constant ω, under-predicts error growth at turn onset.
- **Prediction if it doesn't:** equal lead within ±0.3 s, or the gain is
  explained by plan / CV-embedding-key alone.
- **Evaluation data:** the severity sweep (scale and stuck rows) on unseen
  goals.

## H2: harder scenarios in the severity sweep (no new fault types)

All of these are ordinary driving situations already present on the map and
already in the experiment plan. Only the onset placement is controlled.

| Scenario | Why a forecaster could matter | Stratum |
|---|---|---|
| Fault onset 3 / 6 s before a turn (vs none within 20 s) | the turn starts inside the horizon; CV/CTRV extrapolate straight | time-to-next-turn |
| Onset during deceleration to a stop / red light | speed profile changes inside the horizon, so along-track and the error integral change | braking vs cruise |
| Onset in a lane change or curve entry | the yaw-rate profile is non-constant | ω̇ magnitude |
| Dense NPC traffic, object-overlap safe set | others' futures enter P(violation) | object vs road violations |

- **Prediction if the forecaster matters:** ST-GAT's lead or Brier advantage
  over CV grows as time-to-turn falls below the horizon, and in braking /
  dense strata. It does not grow on straight cruise.
- **Prediction if it doesn't:** no stratum interaction.

## H3: LiDAR faults (the reference is corrupted)

The raw step gaps work because the NDT reference is clean.

- **Prediction:** under a reference fault (extrinsic offset, degradation), the
  raw gaps lose their independent anchor. Layer 1's behavioural channels,
  meaning "is the car moving the way this scene implies", become a necessary
  consistency source. They catch faults or give lead that the raw gaps do not.
- **First look:** the offline peek. This is development only, since it has no
  real consequence. **Evaluation:** the live LiDAR campaign.

## H4: object-overlap safe set (multi-agent)

About 44% of the nominal top-1% P windows are already object conflicts, not
road departures.

- **Prediction if the forecaster matters:** a forecaster that models
  interaction gives better-calibrated object-overlap P on nominal and fault
  data than CV extrapolation of the other agents.
- **First look:** feasibility on existing nominal data, development only.

## H5: closed-loop forecast under a suspected fault (added 2026-11-28)

Origin: development finding on the 24 IMU trials
(`h1_error_growth_dev/h1_fix_summary.md`, `stuck_rollout.json`).
- Under a stuck gyro the belief heading cannot turn. The controller keeps
  steering on the frozen estimate, and the physical car runs away by −70 to
  −108° in 3 s.
- A forecast of nominal behaviour cannot predict this. A forecast of the
  closed loop (controller + faulted estimator + vehicle) can.
- The untuned rollout on dev data: pure pursuit on the plan, frozen-yaw
  estimator, dead-reckoned position, kinematic bicycle. It cut the heading
  RMSE from 21.9° (constant rate) to 8.4°.

**Change.** For each fault hypothesis the evidence supports (bias / scale /
stuck), roll the closed loop forward over the horizon. The forecaster supplies
the plan / intent the controller tracks, and the fault model supplies the
estimator. The physical rollouts become the counterfactuals for 2c.

Comparators:
- (i) the constant-rate propagation (current)
- (ii) H1b (belief forecast + fault map)
- (iii) closed-loop rollouts with the plan from each forecaster: ST-GAT, CV,
  CTRV, Autoware plan
- (iv) as an upper bound, closed-loop rollouts with the recorded true speed
  profile

The lookahead rule, the controller form and the fault-hypothesis selection
are frozen on dev data **before** the sweep is collected. They are recorded
here when frozen.

- **Prediction if the closed-loop forecast matters:**
  - On stuck and large-scale faults, (iii) gives longer lead and better Brier
    than (i) and (ii) at matched harmless alarms.
  - Harmless arms (stuck released on a straight) stay quiet.
- **Prediction if the forecaster matters within (iii):** ST-GAT's plan beats
  CV/CTRV inside (iii) when a turn or braking falls within the horizon.
  Otherwise the gain is attributed to the closed-loop model, not the learned
  forecaster, and is reported that way.
- **Evaluation data:** the stuck and scale rows of the severity sweep and the
  H2 strata, on unseen trials.

## Not in this round

- Horizon-length ablation: no hypothesis registered yet. Models for 2 / 4 / 6 s
  outputs are being trained on nominal data (2026-11-28). A prediction must be
  added here before they are evaluated on fault data.
- Perception faults (parked; see `experiment_plan.md`).

## Change log

- 2026-11-28: created.
- 2026-11-28: horizon models started (no evaluation data yet). The offline
  LiDAR peek was dropped (Kalpit): H3 is evaluated on the live campaign only.
- 2026-11-28: H1 clarified on dev data, before any evaluation data. Forecasts
  predict the *belief* path, so under a scale fault the heading error grows as
  (1 − 1/k)·r̂_forecast, not (k − 1)·r̂_forecast. Under stuck, the belief
  cannot follow the road, so the physical runaway is a closed-loop effect
  (controller acting on a frozen estimate). H1's prediction is now restricted
  to bias and scale. Stuck is reported separately as needing a closed-loop
  rollout.
- 2026-11-28: H5 added (closed-loop forecast under a suspected fault), from the
  dev-data stuck rollout. Horizon models trained (2/4/6 s, nominal accuracy
  only, see `experiments/analysis/horizon_ablation/summary.md`); still no
  horizon hypothesis on fault data.
- 2026-11-29, after the first 7 sweep trials (stuck_ttt06 goal_012 ×1,
  stuck_straight and h2_bias005_none20 goal_007 ×3) and before the rest:
  - **Lane exit** (|dev| > 1.5 m) added to the consequential tier (metric 5).
    The stuck-straight trials went 5–10 m into another lane at 88–129° of
    heading error and stopped, with a positive road margin (wide road). The
    road-edge label alone scored them "manifested".
  - **Light-phase confound.** Two of the three cells met a red light inside
    the fault window, and so did the smoke trial. The h2 car stopped at s≈595
    before the curve its departure prediction depended on. Stops are now
    reported (metric 6), and predictions list the lights in each window and
    whether the nominal drive behind them stopped.
  - **Onset gates.** The straight / no-turn gate (`none_within`) also has to
    be clear of traffic-light approaches and gentle curves:
    `clear_of: [turn, curve, tl]`. Default behaviour is unchanged for the
    cells already collected.
    - New harmless arms on goal_012 only (no clear stretch is long enough on
      goal_007): `imu_sweep_stuck_clear`, `imu_sweep_scale_clear`,
      `h2_bias005_clear`.
    - `h2_bias005_none20_long` (60 s) re-tests the locked-offset mechanism at
      the goal_007 curve.
    - `imu_sweep_scale_straight` is retired uncollected.
  - The 7 trials stay evaluation data for their cells, scored with these
    labels.
