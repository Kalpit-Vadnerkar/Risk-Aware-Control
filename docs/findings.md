# Findings — what we know (as of 2026-10-07)

One place for current conclusions and their numbers. Design: `architecture.md`.
Next experiments: `experiment_plan.md`. Dated narratives behind these lines
are in `docs/archive/` (historical, not maintained — read only to trace a
decision). When a finding changes, edit it here; don't add a new dated note.

## 1. Data, simulation, ground truth

- **Ground truth in every bag.** AWSIM true pose
  (`/awsim/ground_truth/localization/kinematic_state`), unfaulted and faulted
  traffic-light topics, `/diagnostics` (EKF gate Mahalanobis, NDT match
  probability, Autoware's gyro-bias and pose-instability monitors), vehicle
  speed / yaw rate / tire angle. Raw unfaulted IMU is recorded too but counts
  only as ground truth (a real car wouldn't have it).
- **Stale route (fixed for ego schemas, 2026-10-05).** In 38/45 nominal bags
  and ~half the fault bags the first route message is the previous goal's;
  the real one arrives ~1.2 s later and repeats unchanged. bbox_v1 data (the
  canonical model) still uses the stale route — path flags and the TL
  expectation input were wrong for those trials.
- **Frame timing.** Pose is forward-filled onto the ~10 Hz object clock; a
  one-frame slip is ~1.1 m at 11 m/s. Anything differentiating positions
  needs ≥ 1 s windows (0.3 s windows read ~9 m/s² of phantom acceleration).
- **Held-out means "the deployed model never trained on it",** anchored to
  the model's training date, not today's CAL_DIR membership (bug found and
  fixed 2026-10-04 in the TL severity analysis).
- **Operating envelope of all data so far:** one speed (11.11 m/s map limit),
  one traffic density (10 NPCs), Arm A (Autoware safety gate relaxed) only.
- **Arm A config:** the MRM wedge (emergency state never clearing after a
  stop) is avoided by dropping perception/planning from the autonomous-mode
  requirement (`autoware-awsim.yaml` override). Arm B (stock gate, the
  intended oracle) has never been run with fault injection.
- **Collection hazards:** every 2026-10-03/04 failure was at goal_026 (not
  root-caused; may just be batch order); AWSIM can freeze in Park while
  Autoware reports healthy (restart AWSIM, not only Autoware).
- **Pipeline fixes still in force** (2026-08): frame-gap contiguity gate,
  stopped-period filter removed (it deleted fault signatures), graph node cap
  1024, extraction 47x faster, training ~19x faster (cached graph tensors).

## 2. The predictor (ST-GAT)

Benchmark table (held-out CAL, every model):
`experiments/analysis/model_safety_benchmark/benchmark_table.md`.

| Model | 3 s error p50 | 3 s lateral p50 / p90 | Off-road forecasts | Wrong-direction turns | Map reliance |
|---|---|---|---|---|---|
| bbox_v1 (canonical) | 1.60 m | 0.98 / 4.04 m | 18.6% | 21.7% | +0.19 m |
| ego_v3 | 0.63 m | 0.13 / 0.71 m | 3.3% | 0% | +0.54 m |
| ego_v4 (sign-bug inputs), kinematic selection — first to pass the gate | 0.58 m | 0.11 m (p50) | 1.7% | 0% | — |

- **Why bbox_v1 failed:** graph nodes normalized to each graph's own box,
  no link to the ego's position, graph centred on a future point — the model
  couldn't place itself on the map (random-location graph barely changed it).
- **What fixed it:** ego-frame map, past-only graph centre, lane direction,
  route fix, route-ahead polyline, normalized checkpoint selection (the old
  criterion was dominated by the traffic-light heads, ~20x position's scale,
  which overfit within a few epochs).
- **ego_v4 (2026-10-07):** + redundant ego-state inputs and a consistency
  head (EKF − vehicle yaw rate / speed). **First version had a sign bug:**
  AWSIM's `heading_rate` has the opposite sign to ROS (corr −0.998 with the
  pose-derived yaw rate), so the "gap" was EKF + true yaw rate ≈ 2x the yaw
  rate in every turn; the head's 0.97 correlation was it predicting that.
  Its benchmark numbers (below) are still valid for forecasting; its
  consistency evidence is not. Fixed in `bag_reader.py`; retrained model
  pending. Selection must ignore the traffic-light heads
  (`--selection kinematic`): with them in, the kept epoch had under-trained
  position (under-turn 93%); without, 20%. Single seed each.
- **Remaining forecast error** is footprint clipping by ~0.3 m at 13 tight
  traffic-light-zone spots (real clearance 0.33–0.75 m); single-seed runs
  vary ±0.5–1 pp off-road.
- **Distributional heads don't calibrate.** Jointly trained Student-t / NLL
  heads never converged (coverage max-gap 0.066–0.376 vs 0.004–0.011 for
  conformal); the NLL machinery is paused, not deleted.
- **Epistemic disagreement** between independently trained predictors
  widens with horizon only for position (partly acceleration).

## 3. Layer 1 — calibration and detection

1. **Leave-one-trial-out cross-conformal** (windows overlap 59/60 frames, so
   a per-window split leaks). Coverage 0.896–0.900 for every feature and
   horizon (ego_v3, 17 CAL trials).
2. **Pooled coverage hides per-scenario gaps** — always run
   `audit_minority_scenarios.py`. ego_v3 steering: 0.80 in turns, 0.99 on
   open road. **Mondrian (zone-grouped) closes it:** every group x feature
   0.885–0.914. Embedding k-NN (k = 150) adapts the right way (steering in
   turns 0.68 → 0.92) but under-covers overall (0.857) — revisit k.
3. **Width vs the canonical model** (same 17 trials): position −47% at 3 s
   (5.25 → 2.79 m), steering −23%, longitudinal velocity +27%, acceleration
   +14% (canonical is favoured: it trained on some of these trials).
4. **Fault visibility** (active vs before-first-fault exceedance, 8 original
   campaigns): ego_v3 position 28x (IMU) / 75x (TL); canonical 7x / 4x. The
   August "13.66x acceleration" headline used a "clean" baseline that counted
   post-fault stuck periods.
5. **Behavioral residuals give WHEN, not how much / which way.** Recent
   residuals turn significant 2.1–4.1 s before real departures (within
   ~0.5–1 s of a physics check), but underestimate the pose error ~10x
   (heading +8° vs true −60°) and their sign relation to the truth flips
   between trials. The estimated trajectory cannot reveal its own error.
6. **Redundant sources carry the size.** Before the imu_fault_stuck
   departure (60.0 s): EKF gate Mahalanobis 7.0 (nominal ~0.5–1), NDT match
   2.3 (nominal ~6). Estimated vs physical (bicycle-model) heading change
   correlate 0.999 nominally. (A "0.35 rad/s yaw-rate gap" reported earlier
   was contaminated by the heading_rate sign bug, §2.)
7. **Sign/units of every redundant source must be checked against the
   pose** before use: AWSIM `heading_rate` is sign-flipped vs ROS.

## 4. Layer 2 — consequence

- **Safe sets must pass the realized-nominal test.** The first lane margin
  flagged 48.6% of real nominal driving (its 0.84 nominal P(violation) was the
  definition, not risk). Drivable-area SDF: 0%; object footprints: 0.1%.
- **Bootstrap in the ego heading frame** (map-frame residuals turned
  along-track errors into lateral ones).
- **Open-loop tail.** Normal driving at tight spots gives P ≈ 1 because
  counterfactuals ignore lane-keeping; it sets every 1%-false-alarm threshold
  (~0.82–0.93). Fix planned: lane-keeping prior under trust.
- **Coupling Layer 1 into the envelope** (4 real IMU departures, alarms at a
  1% nominal false-alarm rate; earlier couplings, ego_v3):

| Coupling | Uses | Departures caught | Lead |
|---|---|---|---|
| Static (none) | — | 0/4 | — |
| Multiply motion residuals by anomaly | behavioral | 0/4 | — (trimmed as infeasible; 10x0 = 0 when stopped) |
| Residual-triggered trust region (omega 0.03–0.15 rad/s) | behavioral | 0/4 | — (expansion raises nominal and fault P together) |
| Dead-reckoning pose correction (baseline) | redundancy (hand-built) | 4/4 | 1.8–3.0 s |
| Layer 1 alone (no map) | behavioral | 3/4 | 0.2–3.0 s |

- **The architecture method** (`layer2_envelope.py`, ego_v6, 2026-10-08):
  per-channel conformal p-values combined into a bounded score; capped
  CUSUM onset calibrated to <= 6 nominal distrust episodes per hour (4.2/h
  achieved, 0.3% of driving); 2 s recovery test; heading error integrated
  from onset with the pose-consistency channel, along/lateral over a sliding
  3 s window; carried error released once LiDAR-map matching is healthy
  for 2 s. Results, lead time (alarm start after fault onset):

| Departure | Layer 1 alone | 2a+2b evidence | dead-reckoning |
|---|---|---|---|
| s3/goal_007 | 10.0 s (f+28.7) | 2.0 s (f+36.7) | 1.6 s (f+37.1) |
| scale/goal_007 | 6.2 s (f+3.3) | 2.0 s (f+7.5) | 2.4 s (f+7.1) |
| stuck/goal_007 | 4.2 s (f+3.2) | 3.0 s (f+4.4) | 3.0 s (f+4.4) |
| stuck/goal_012 | 3.6 s (f+22.8) | 3.4 s (f+23.0) | 3.4 s (f+23.0) |

  Harmless IMU faults (s1/007, s1/012, s3/012, scale/012), share of fault
  time in alarm: Layer 1 0.98/0.98/0.99/0.21 (the anomaly is real),
  evidence 0.18/0.00/0.18/0.00, dead-reckoning 0.05/0.00/0.59/0.00.
  Heading error tracks AWSIM truth closely (stuck: +115 deg vs +115 true).
  dP (evidence - nominal) misses scale/goal_007 because P is already high
  at that tight spot before the fault.
- **Pose-error estimator from the formal model** (2026-10-09, default in
  `layer2_envelope.py`, `--estimator legacy` for the above). One filter on
  (psi, x, y): predict with the consistency gaps, update with delta = 0 from
  LiDAR-to-map matching weighted by its health. Assumption checked first:
  in every window with true error > 5 deg or > 1 m, LiDAR health is never
  nominal (0/6 faults); small-error windows are healthy 66–97%.
  - vs the legacy mechanisms, against AWSIM truth: nominal envelope moved
    0.00% of windows (was 0.30%); harmless s1 max lateral error 1.45 ->
    0.44 m, heading 3.4 -> 2.7 deg; departures heading 1.0–2.6 deg left,
    lateral 0.35–1.2 m left (legacy 0.17–1.1 m). The lateral floor is
    insensitive to how strictly LiDAR is trusted: a measurement limit.
  - Integrating the raw gap (minus nominal bias) instead of the head's
    residual, and the rotating-frame terms: tried, worse overall (nominal
    moved 2.9%, departures worse); fixes only s3/goal_012.
  - Known limit: s3/goal_012, vehicle stopped while its heading estimate
    spins past 180 deg; the consistency head is out of distribution
    (lateral error up to 5.8 m).
  - Full run: departures unchanged (4/4, same leads); harmless in alarm
    s1/007 0.18 -> 0.04, s1/012 0, scale/012 0, s3/012 0.18 -> 0.65 (the
    nominal envelope alone reads 0.63 there: stopped at a tight spot;
    legacy's lower value came from its drift moving the envelope away).
- **Error dynamics checked at the derivative level** (2026-10-22,
  `pose_error_derivative_check.py`, raw bags vs AWSIM truth, 8 IMU trials).
  The formal model is exact: driven by AWSIM's true twist, predicted vs true
  error rate differs by ~0.01 m/s. The divergence comes from the gap
  INPUTS, two systematic biases:
  - Lever arm: AWSIM's velocity report is the rigidbody (centre-of-mass)
    velocity (`Vehicle.cs` `m_rigidbody.velocity`), the pose is base_link:
    v_l,report = v_l,base_link + 1.18 m x r on every trial (residual 0.10 ->
    0.003 m/s RMS). Uncorrected: ~1.8 m of phantom lateral error per 90 deg
    of turning.
  - Window lag: the pipeline gaps compare a 1 s (0.5 s yaw) backward pose
    difference with the instantaneous report, i.e. ~half-window x
    acceleration (0.4 m/s along-track while launching from a stop).
  Open loop from the fault onset, no LiDAR updates, 30 s, max error vs truth:
  current pipeline gaps up to 5.1 deg / 4.2 m along / 4.5 m lateral; per-step
  gaps (one-sample pose increment minus the report averaged over that sample,
  lever-corrected, increments telescope so jitter cancels) <= 0.8 deg, along
  <= 0.6 m, lateral <= 0.6 m, except scale/goal_007 (3.3 m along, 1.4 m
  lateral at 28 deg heading error).
  Through the filter (`step_gap_filter_check.py`, same filter, LiDAR health
  and R0; each input with its own nominal drift band; step gaps minus their
  nominal mean), error left after correction, heading / lateral:

  | Trial | Autoware | head residuals (current) | corrected step gaps |
  |---|---|---|---|
  | s3/007 at departure | 23.2° / 2.73 m | 1.0° / 0.96 m | 0.0° / 0.35 m |
  | scale/007 at departure | 22.7° / 3.46 m | 1.3° / 1.19 m | 0.1° / 0.23 m |
  | stuck/007 at departure | 94.8° / 5.80 m | 1.1° / 0.84 m | 0.8° / 0.43 m |
  | stuck/012 at departure | 26.2° / 0.82 m | 2.5° / 0.35 m | 0.4° / 0.20 m |
  | s3/012 max (stopped, heading spins) | 179.9° / 1.88 m | 10.7° / 5.79 m | 0.5° / 2.94 m |
  | scale/012 max (harmless) | 24.5° / 1.95 m | 4.3° / 1.23 m | 0.4° / 0.25 m |
  | s1/007 max (harmless) | 2.2° / 0.16 m | 2.7° / 0.44 m | 1.0° / 0.36 m |
  | s1/012 max (harmless) | 2.2° / 0.08 m | 2.1° / 0.28 m | 1.6° / 0.14 m |

  Nominal (17 cal trials) |estimate − true error| p99: head 0.53° / 0.11 m,
  step 0.34° / 0.07 m, Autoware's own error 0.32° / 0.065 m. Nominal drift
  band at 3 s: heading 1.09° → 0.11°, lateral 0.17 → 0.08 m. I2 against the
  current band: 0.0% both; against step's own (10x tighter, 95%) band 6.4% —
  the "envelope moves" gate needs re-deriving for the new input (e.g. a
  nominal p99.9 of the estimate: 0.27° / 0.11 m). Small-fault caveat
  unchanged: on s1/007 correcting still raises lateral error (0.16 → 0.36 m).
  Full pipeline (`layer2_envelope.py --gap-source step` vs `head`, ego_v6,
  all 38 fault trials, 2026-10-22; outputs `layer2_envelope_{head,step}/`):
  nominal thresholds identical (1% FAR: 0.825), distrust 4.2 episodes/h
  both, envelope moved on 0.30% (head) / 0.51% (step, gate = nominal
  p99.9 of the estimate: 0.29 deg / 0.11 m) of nominal windows. Departures
  4/4 both; evidence lead s3/007 2.0 -> 2.2 s, scale/007 2.0 -> 2.2,
  stuck/007 3.0 -> 2.8, stuck/012 3.4 -> 3.4. Harmless IMU faults, share of
  fault time in alarm: s3/012 0.65 -> 0.24 (nominal envelope alone 0.63:
  the corrected envelope sits on the true pose, away from the edge), s1/007
  0.04 -> 0.06, s1/012 and scale/012 0 both. Traffic-light trials unchanged
  (<= 0.12). Lead time is set by Layer 1 onset and the geometry, not by the
  size estimate; the gain is accuracy (correction) and fewer false alarms.
- **Step filter: rotating-frame terms and midpoint step** (2026-10-22).
  Re-scored with RMS over the fault window (onset to departure, else fault
  end) instead of one instant at departure, which hid e.g. s3/007 lateral
  rising 0.35 -> ~1 m a second later. Diagnosis (offline, same gaps):
  - r_hat = the estimate's own per-step yaw rate restores the r_hat*x,
    r_hat*y terms ("no gain" before only because the gaps were biased):
    s3/012 lateral RMS 1.48 -> 0.35 m, scale/007 at departure 0.23 -> 0.07 m;
    nominal unchanged.
  - Midpoint step: stuck/007 open-loop lateral 0.40 -> 0.20 m (Euler error
    when the heading error grows ~13 deg/s); neutral elsewhere.
  - Open loop from onset (no LiDAR update): heading 0.1–0.4 deg RMS on
    every trial, lateral drifts ~1.4 m over a 190 s fault: the LiDAR update
    is needed for long faults, and a slow lateral gap drift remains
    (candidate: estimate it as a filter state).
  - The update's assumption "LiDAR healthy => delta = 0" is wrong on small
    faults (s1: 2 deg true while healthy); no update while Layer 1
    distrusts fixes s1 heading (0.5 -> 0.1 deg) but raises lateral. Proper
    fix needs the NDT pose (EKF - NDT measures delta): now in
    `RECORDING_TOPICS` (`/localization/pose_estimator/pose_with_covariance`,
    + transform_probability, NVTL); absent from all existing bags.
  RMS over the fault window, error left (heading deg / lateral m),
  `step_gap_filter_check.py` (step = r_hat + midpoint, now the step default):

  | Trial | Autoware | head residuals | step gaps |
  |---|---|---|---|
  | s3/007 (departs) | 5.9 / 0.49 | 0.8 / 0.42 | 0.2 / 0.16 |
  | scale/007 (departs) | 9.4 / 1.07 | 1.4 / 0.65 | 0.1 / 0.04 |
  | stuck/007 (departs) | 29.1 / 1.67 | 0.7 / 0.20 | 0.4 / 0.07 |
  | stuck/012 (departs) | 3.2 / 0.09 | 0.5 / 0.08 | 0.1 / 0.04 |
  | s3/012 (harmless) | 82.3 / 0.91 | 4.2 / 1.99 | 0.3 / 0.35 |
  | scale/012 (harmless) | 5.7 / 0.30 | 1.1 / 0.34 | 0.2 / 0.03 |
  | s1/007 (harmless) | 1.3 / 0.06 | 1.1 / 0.19 | 0.5 / 0.15 |
  | s1/012 (harmless) | 1.2 / 0.03 | 1.1 / 0.06 | 0.7 / 0.04 |

  At departure (s3/007, scale/007, stuck/007, stuck/012): lateral 0.29 /
  0.12 / 0.24 / 0.14 m (head 0.96 / 1.19 / 0.84 / 0.35). Lateral is still
  worse than no correction on s1 (small faults, see the update assumption).
  Full pipeline rerun with the step filter (`--gap-source step`, 38 fault
  trials, outputs `layer2_envelope_step/`): nominal threshold 0.825, 4.2
  distrust episodes/h, envelope moved 0.51% (gate 0.29 deg / 0.10 m), all
  unchanged. Departures 4/4, evidence lead s3/007 2.2 s, scale/007 2.2,
  stuck/007 2.8, stuck/012 3.4 (unchanged). Harmless, share of fault time in
  alarm: s3/012 0.24 -> 0.00 (head 0.65; the lateral estimate now follows
  truth through the spin), s1/007 0.06, s1/012 0.00, scale/012 0.00.
  Traffic-light trials unchanged (<= 0.12). Timeseries panel 2 now shows
  the step gaps (what 2b integrates) in step mode.
  Step is the default since 2026-10-23: `layer2_envelope/` holds this run
  (canonical figures; `layer2_envelope_head/` is the baseline), and the
  highlights (heading_tracking, correction_offline, operating_curves,
  p_violation_scale007, envelope_stages/explainer, filmstrip) are
  regenerated from it. Corrected at departure: heading 0.0 / 0.0 / 1.4 /
  0.6 deg, lateral 0.11 / 0.27 / 0.28 / 0.15 m (scale/007, s3/007,
  stuck/007, stuck/012).
- **Offline correction** (open loop, estimator above): subtracting the
  estimate at the moment of departure leaves heading 1.0–2.6 deg (Autoware
  23–95 deg) and lateral 0.4–1.2 m (0.8–5.9 m). On harmless s1 it raises
  lateral error 0.1 -> 0.4 m: correct only when Layer 1 distrusts.
  Figure: `experiments/analysis/h30_30_ego6/highlights/correction_offline.png`.
- **Alarm floor** (internal benchmark): at the 1%-of-windows threshold the
  nominal envelope fires ~35 episodes/h at tight spots (P_evidence =
  P_nominal on 99.96% of nominal windows). Alarming only while Layer 1
  distrusts: 0 episodes in 0.96 h, 4/4 departures (rule chosen after
  seeing them). `plot_highlights.py`.
- No alarms of note on traffic-light trials (in-fault ≤ 0.07). One IMU
  trial without departure alarms 55% of its fault windows — its real
  footprint came within ~5 cm of the edge.
- **Physics trim removed** (default off since 2026-10-07): it never trimmed
  nominal futures and only broke the residual-scaling coupling.
- **Fix A: estimate − NDT pose measures δ** (2026-11-22, new recording, 78
  nominal + 24 IMU trials, model-free, `ndt_delta_check.py`,
  `ndt_filter_check.py`, outputs `experiments/analysis/ndt_delta/`).
  z = EKF estimate − NDT pose at the scan time; z − δ_true = NDT's own error.
  - Nominal NDT error p99: 0.08 deg heading, 0.06 m lateral (Autoware's own
    δ p99: 0.31 deg / 0.07 m).
  - z follows δ until the heading error reaches ~5–7 deg (slope 1.00 on every
    imu_bias_003, imu_bias_008/007 t1–t2, imu_scale/007, imu_stuck/007 trial;
    the s1-type case: bias_003 2.3 deg true, z 2.3 deg, NDT "healthy" 100%).
    Beyond that NDT loses lock and returns ≈ the EKF prior (z ≈ 0–2 deg while
    δ is 12–180 deg) or stops publishing (gaps up to 53 s).
  - NDT's NVTL separates the two exactly on this data: every sample with NDT
    error > 0.5 deg / 0.3 m has NVTL below the nominal minimum (2.79; lost
    lock ~2.3–2.4, nominal median 3.10); 1 of 34.5 k accurate samples is below.
  - Filter (same pose_error_filter, step gaps; update with z, R = NDT's
    nominal error variance, only while NVTL ≥ nominal minimum), error left
    in the fault window, heading RMS / lateral RMS: ≤ 0.3 deg / ≤ 0.1 m on
    every trial except imu_stuck (0.1–0.3 deg / 0.5–1.0 m); current δ = 0
    update 0.7–3.5 deg / 0.04–1.15 m; Autoware 1.2–145 deg / 0.02–8.4 m.
    Nominal p99 |δ̂ − δ|: 0.07 deg / 0.06 m (current 0.32 deg / 0.07 m; gaps
    alone 0.54 deg / 2.2 m). Without the NVTL gate A fails (77–133 deg left
    on goal_012).
  - Through `layer2_envelope.py` (ego_v6 retrained on the new data,
    `--reference ndt`): lead times ≈ the δ = 0 update on every trial. Fix A
    improves the estimate, not the alarm: on real departures both filters
    follow the large error through the gaps.
  - Not yet: the EKF-gate half of the health weight, R and the gate leave-one-trial-out
    (R is from truth on nominal; the innovation spread is the truth-free
    alternative). Holds for IMU faults; a LiDAR fault can make NDT
    confidently wrong, which the NVTL gate need not catch (fix B).
- **2b projection: what the envelope draws over the horizon** (2026-11-22,
  `evidence_bundle`, `--projection hybrid`). True future = estimated future
  − the pose error at each future step. The old rigid rotation about the
  current point (rate from the heads' residuals, not the filter) drew the
  stuck-gyro envelope away from the true path.
  - Model-free check (actual estimate future, filter δ̂ at t, +3 s endpoint vs
    truth, moving windows with heading error > 2 deg): no correction 4–21 m
    on stuck/scale; rigid 5.2–5.9 m stuck, 0.8–1.1 m scale, 0.4–1.0 m bias
    (worse than none, 0.04–0.2 m: NDT keeps the bias trials' positions right,
    only the heading label is wrong); hybrid ~2 / 0.2 / 0.03–0.3 m. With the
    true future δ the decomposition is exact (≤ 0.3 m), so what is left is
    the rate extrapolation of a fast-growing error.
  - Rule: while NDT is locked, shift by the current (X, Y) only, until the
    predicted heading error passes 5 deg (every IMU-trial NDT sample below
    5 deg was locked; 5–6: 95%, 6–8: 44%, > 12: 0%); then, or when lock is
    already lost, rotate every step by its own Ψ + rate·τ. Without the 5 deg
    switch stuck/012 t1–t2 lost their lead (4.1–4.5 → 0.3 s): NDT was still
    locked but the stuck gyro passes 5 deg within the horizon.
  - Full pipeline, 12 real departures, evidence lead time old → hybrid:
    stuck/007 0.5–0.7 → 2.4–2.6 s (the old alarm flickered: P 0.70 → 0.89 →
    0.18 → 1.0 over 2 s), scale/007 2.1–2.9 → 2.7–3.9 s, stuck/012 4.1–4.5
    (same), bias_008/007 2.9–4.1 → 2.3–4.2 s. All 12 caught. Nominal
    thresholds unchanged (0.75 at 1%; P_evidence = P_nominal on nominal).
    No-departure trials in alarm ≤ 0.06 of fault time, except
    bias_003/007/t2 (tight corner) 0.15 → 0.11. Outputs
    `h30_30_ego6/layer2_envelope_nov22_hybrid2/`.
  - The two bias_003/007 "departures" (t1, t3) are 5 cm grazes at a corner
    nominal driving passes with +5 cm; Layer 1 alarms 98% of fault time on
    every bias_003 / bias_008/012 trial (the estimate is 2–5 deg off), the
    envelope stays quiet: detection without a needed response.
- **Layer 1 NDT channels add nothing on IMU faults** (2026-11-22,
  `--ndt-channel`: estimate − NDT gap while locked, −NVTL / silent). CUSUM
  recalibrated to the same 6 episodes/h (h 17.2 → 20.9); Layer 1 lead times
  0.0–0.4 s *shorter* on every departure (the larger Bonferroni family and
  h), envelope results identical. The pose-consistency channels already see
  IMU faults; the NDT channels would matter for LiDAR / localization faults,
  none of which are collected. Off by default.
- **Why nominal P(violation) is high at "tight corners"** (2026-11-22, 7209
  nominal windows): it is not tight geometry. Of 163 windows whose real
  future passes within 10 cm of the edge, 2 have P > 0.5. The 134 windows
  with P > 0.5 have a real margin of +0.45 m (median) but the forecast mean
  itself is off-road in 59% (forecast endpoint error 1.5 m vs 0.46 m
  typical; speed 6 vs 4 m/s; mild curves; ~8 locations, traffic-light zones
  over-represented: benchmark offroad 7% there vs 1.9% overall). 85–90% of
  the 1% tail has an off-road forecast mean at any violation depth; a depth
  rule only lowers the threshold (0 m: 0.61, 0.3 m: 0.30, 0.5 m: 0.16 on a
  fresh draw). The tail is forecast error, so the fix is in the forecast or
  in conditioning the threshold on it, not in the geometry.
  - Tried: a locally conditioned threshold (`evidence_local` = P_evidence −
    the nominal q95 of P_evidence at the 150 nearest nominal scenes in the
    model embedding, threshold at 1% nominal: 0.50). Catches all 12, same
    false-alarm rates, but shorter leads (scale 1.1–2.1 vs 2.7–3.9 s, bias
    grazes 2.3–2.8 vs 3.3–3.8 s). Not adopted: plain P_evidence at 0.75 stays
    the method; reported as a baseline column. Final run (hybrid projection,
    fix A, every trial plotted): `h30_30_ego6/layer2_envelope_nov22_final/`.
  - Known limit (filmstrips, imu_scale/007): the projection holds the error
    rate constant over 3 s, so it over-rotates when a scale fault's error
    stops growing at the end of a turn (true path between forecast and
    envelope). Direction and alarm are right; the spread is pessimistic.

## 5. Faults and experiments

- **Families:** IMU (bias 0.03 / 0.08 rad/s, scale 1.8, stuck) and
  traffic-light perception (oscillate, unknown, blackout, confidence ramp,
  fixed confidence 0.3/0.5/0.7). "Camera fault" here can only mean
  traffic-light perception (object detection is LiDAR-only).
- **Consequences so far:** 4 real road departures in 38 fault trials, all
  IMU, goal_007/012. IMU consequences keep growing past 120 s (EKF
  corruption doesn't self-heal).
- **Every traffic-light fault mode is fail-safe by Autoware's design**
  (unknown / blackout / low confidence → stop): 0/30 consequences. A red
  reported as green has never been injected.
- **TL severity sweep** (fixed severities, matched nominal controls,
  2026-10-03/04): collected and analysed, results in
  `experiments/analysis/tl_severity_sweep/`; goal_026 vs ramp-pilot check
  still open. Severity sweeps use fixed levels: the ramp confounds severity
  with time-in-zone.
- **LiDAR screen** (2026-11-29, goal_007, 1 trial per cell, 26 faults +
  relay control; `experiments/analysis/lidar_screen/screen.md`). The relay
  is transparent, and 26/26 faults were delivered.
  - Scored against nominal over the same route arc: 3 consequential, 8
    manifested, 13 injected, 2 uninformative. Every trial reached its goal
    with no MRM.
  - **Consequential:** extrinsic yaw 5 deg as a step (all sensors, or top
    only): departure at 3.4 / 3.9 s, margin -0.35 / -0.38 m. Lateral shift
    1.0 m: margin -0.75 m once the car pulled away.
  - **Silent:** yaw 2 deg and the 1 m shift keep NVTL at 2.99 (nominal
    3.1); only yaw 5 deg drops it to 2.0.
  - **Yaw is partly absorbed:** NDT holds the full offset (-5.0 deg), yet
    the EKF settles at -0.9 to -1.5 deg, from -0.3 deg at 2 deg. The EKF's
    yaw-bias state is enabled (`enable_yaw_bias_estimation: true`): heading
    versus direction of travel. The 5 deg ramp did not depart (dev 0.68 m);
    the step did, within the bias filter's transient.
  - **Translation is not absorbed:** a constant shift is kinematically
    consistent, so the car drives the offset (1.1 m dev at 1.0 m; 0.37 m at
    0.3 m).
  - **Degraded clouds are absorbed:** decimation to 1 %, noise sigma 0.5 m,
    range 15 m, sector loss, top dropout and 50 ms delay. All sit at nominal
    path deviation.
  - **Range 8 m:** NDT published nothing for the whole 60 s. The car
    dead-reckoned 0.2 m off, stopped by itself after 19 s with no MRM, and
    went on when the fault ended.
  - **Delay:** 200 ms on all sensors gives 2.3 deg EKF heading error and
    margin 0.07 m (nominal 0.25). 50 ms on the top sensor alone is a top
    dropout instead: the concatenator rejects the late cloud.
  - **After-effect (goal_012 gated smoke, yaw 2 deg, 1 trial):** when the fault
    ended, NDT snapped back, but the EKF yaw-bias state flipped the heading
    error to +0.9 to +1.1 deg. Parked, it cannot re-converge. At the s~998
    light, traffic-light recognition then read UNKNOWN 97-100 % of the time
    for 90 s (nominal: red, then green), and the car never moved again
    (`stuck`, no MRM). The heading-offset -> TL-ROI mechanism is a hypothesis:
    at the s~890 light the same +1.1 deg still read red/green, and the TL ROI
    topic is not recorded. Watch the goal_012 replication for it.
  - **Confound:** the time-based onset put 11/26 fault starts at a red light
    with the car parked, so the replication uses a moving onset gate
    (runbook step 5).
  - The IMU-sweep absolute manifest thresholds (0.34 deg / 0.06 m) label the
    no-fault control "manifested" on these 500 m windows, so LiDAR tiers use
    nominal-over-the-same-arc + 0.1 m / 0.5 deg (post hoc).
- **Injection hazards:** a wrong topic name once made a whole TL campaign a
  silent no-op — verify with `compare_fault_vs_nominal.py`; zone files must be
  regenerated when goals change.

- **Framework vs Autoware, offline** (2026-11-29, `framework_offline_eval.py`;
  `experiments/analysis/framework_eval/eval.md`). The chain is detect →
  attribute and size → predict → choose a response:
  - Detect and size by consistency between independent sources: the NDT heading
    change against the gyro integral, NDT sideways motion, and NDT heading against
    its own direction of travel.
  - Predict with the surrogate (Autoware's EKF incl. the yaw-bias state, MPC,
    NDT lock) driven by the ESTIMATED fault.
  - Choose the least disruptive of monitor / correct / stop that is predicted
    safe, then score that choice against the TRUE fault in the surrogate.
  - **IMU (31 trials, 18 consequential):**
    - All 31 detected; median 1.2 s after onset, with a median lead of 10 s
      (min 3.4 s) before the consequence.
    - Sizing: bias within 1 %, scale x1.81 for x1.8, stuck identified in 9/10.
    - Autoware's first error-level monitor came at a median 19.8 s; it raised an
      MRM before 1 of the 18 consequences.
    - Predicted consequential yes/no matched 27/30 trials. Responses prevented
      14/17 consequences and caused none; the misses are misattributions
      (scale on goal_012 ×2, a stuck gyro on a straight read as a bias).
  - **LiDAR (27 screen trials):**
    - Pose faults sized within 0.06° / 0.01 m; the 5° and 1 m predictions within
      0.1–0.4 s of the real departure.
    - 2/3 consequences prevented. Top-only 5° was missed: NDT went silent for
      1.2 s at onset, so the decision (2.3 s) came too late, though a stop would
      have worked.
    - Degraded-cloud faults are detected or not, but always predicted
      harmless, so the framework only monitors.
    - NDT dropout / range 8 m give no residual: a reference-availability channel
      is still missing.
  - **Caveats:**
    - Counterfactuals use the surrogate as the plant, and only rows where it
      reproduces the trial count (IMU 30/31, LiDAR pose 8/9).
    - Corrections are idealised: gyro → NDT-derived yaw rate; NDT minus the
      estimated offset.
    - The speed profile is the recorded one.
    - The detection thresholds come from the max over 6 nominal trials; 0/58
      false alarms in the 60 s before each onset.
  - **Frozen version** (2026-11-30, commit 8ccdd11, `docs/framework_eval_freeze.md`).
    - Changes:
      - stuck = the raw gyro frozen over the last 1 s;
      - a scale fit needs k > 0, corr(gyro, NDT rate) > 0.5 and an identifiable
        yaw rate (under a bias the closed loop makes the yaw rate anti-correlated
        with the residual; a noisy NDT pulls the fit to k ≈ 0.1);
      - unconfirmed alarms → monitor only;
      - new reference-lost channel (NDT silent > 0.5 s while moving).
    - Floors frozen to a file, plus a held-out manifest.
    - Dev results:

      | | IMU | LiDAR |
      |---|---|---|
      | Prediction matches the trial | 30/30 | 10/10 |
      | Consequences prevented | 17/17 | 3/3 |
      | Caused | 0 | 0 |
      | Acted on a harmless trial | 0 | 1 (a real 0.3 m offset corrected) |

  - **Held-out LiDAR replication** (29 fault trials with a moving onset at
    6+ m/s, plus 6 relay-nominal controls; `eval_heldout.md`; scored once):
    - **Detection generalises:** 29/29, median 0.04 s after onset. The controls,
      0.36 h of fault-free drives never used for the floors, raised 0 alarms.
      Autoware raised an MRM before 0 of the 13 consequences.
    - **Prediction:** 23/26.
    - **Prevention: 1/10.** At speed the consequence comes 2–3 s after onset (it
      came at 33 s in the parked-onset screen), and the response acts at 1.3 s.
      Correcting with the right estimate, or stopping at up to 6 m/s² from the
      decision time, is still too late for a 1 m jump or a 5° step at 9–11 m/s
      (`interaction.md`).
    - **Misattribution:** on goal_007 the 1 m lateral jump at speed reads as a
      5.5° NDT yaw step.
    - Lesson: waiting 1.3 s for attribution costs more than the lead time at
      speed. The response has to start at detection with something that needs no
      attribution, such as holding NDT out of the EKF (dead reckoning), and refine
      after. That is a design change, to be scored on new data.
  - **Interaction-aware choice** (2026-11-30, `framework_interaction_eval.py`,
    post-freeze exploratory):
    - The world model (`scene_baselines` lane+IDM, ego-conditioned) predicts each
      agent in the ego's corridor under the candidate ego futures (continue, or
      stop at 1.5 / 2.5 / 4 / 6 m/s²). A stop is chosen at the gentlest
      deceleration that is both consequence-safe (surrogate) and rear-safe
      (predicted gap ≥ 2 m).
    - Only 3 of 69 decision frames had a vehicle in the corridor, all behind and
      none needing a stop, so **the world model changed no decision on the
      recorded faults.**
    - Predicted versus real min gap (n = 3): lane+IDM −1.6 m, Autoware's
      prediction −4.0 m, CV −3.9 m. The last two predicted collisions that did
      not happen.
    - The IDM world model is collision-free by construction (−9 m/s² clip, no
      reaction lag). Under a stop it puts the follower farther away. It needs
      the measured NPC reaction lag (0.2 s) and a deceleration cap before it can
      flag a rear-end risk.
    - Showing the world model's value needs scenarios with an agent in the
      corridor at the decision (the injected-scenario step).

- **Evaluator v2: one model-selection test, hold-out at the alarm** (2026-12-03,
  `docs/framework_eval_v2.md`):
  - Held-out LiDAR prevention went from 1/10 to 8/10, with 0 caused.
  - The right source is found in 29/29 trials, median 0.06 s after onset.
  - A stop alone at the same time prevents only 4/10 (gate) or 2/10 (MRM ramp).
  - This held-out result is semi-held-out: v1's failure on this set motivated v2. The IMU
    sweep is the clean test.
- **Autoware response interfaces** (2026-12-03, read-only source review; paths and lines
  in the session report, summarised here):
  - **Stop:**
    - `/api/fail_safe/mrm_request/send` (DELEGATE) triggers MRM in both arms. The
      emergency stop is −2.5 m/s² reached via a −1.5 m/s³ jerk ramp (1.7 s); the
      comfortable stop is −1.0 m/s².
    - The gate's external emergency gives an immediate −2.4 m/s² in ≤ 0.1 s, unfiltered.
    - `set_stop` / `set_pause` give −1.5 m/s².
    - A VelocityLimit on `/planning/scenario_planning/max_velocity_default` gives a
      jerk-limited slow-down.
    - Stops harder than 5 m/s² need a changed parameter: the gate filter caps |a| at 5,
      the planner at 2.5.
  - **The twin's stop is optimistic.** A step to −2.5 m/s² sheds 4.2 m/s in the first
    1.67 s, against 2.1 m/s for the real MRM ramp (stopping distance from 10 m/s: 20 m
    versus 28 m). Model the jerk ramp before any live comparison.
  - **Correct:**
    - Gyro substitution: in the existing IMU relay.
    - NDT offset subtraction: an NDT-pose relay inserted at launch, because the EKF
      gate passes steady offsets.
    - `/initialpose3d` re-seeds the EKF.
  - **Hold out:**
    - NDT: `/localization/pose_estimator/trigger_node` false makes the EKF
      dead-reckon. In Arm B the pose-timeout ERROR then raises Autoware's own MRM
      about 2 s later; in Arm A nothing happens.
    - Dropping the gyro needs the relay.
  - **The planner ignores localization uncertainty.**
    - Boundary-departure prevention calls its covariance margin with scale 0.
    - The lane-departure checker only reports.
    - In Arm A, localization, planning and lane departure are outside the
      autonomous-mode MRM set. In Arm B too, every monitor measures the believed
      pose.
    - This is why monitors fired with no MRM in the fault trials.
- **Fault-model review checks (2026-12-04, details `docs/fault_model_review_2026-12-04.md`).**
  - **Twin horizon:** keep 60 s. Violations reach 39.5 s after the decision (slow drift
    under monitor). With H = 10 s prevention drops from 27/30 to 17/30.
  - **Kinematic witnesses degrade in turns, even below 0.9 m/s^2.**
    - K: bicycle-model yaw rate over-predicts by 0.75 deg/s per m/s^2.
    - Y: AWSIM's rear axle slips by -0.96 deg per m/s^2.
    - A slip-aware K, (A + B v^2) w, fitted on nominal and tested on relay-nominal, halves
      sigma_K (0.210 to 0.111 deg).
  - **Per-sensor error model (`explain_v3s.py`, prototype) vs v2's six named models.**
    On 871 open-loop injections of unmodelled faults:
    - right side 94 % vs 84 %;
    - wrong side 42 vs 105;
    - the 10 s-ahead band covers truth 98 % vs 26 %;
    - steering faults are now detected and isolated (v2: never detected).

    On the real trials it is equal or better (31/31, 13/15, 29/29) with the same IMU
    decision time.
  - **In the twin (2026-12-05, `framework_eval_v3.py`, section 4 of the review doc).** Same
    trials, v2's response rules. Prevented 16/17, 2/3, 7/10 (v2 16/17, 3/3, 8/10), 0 caused.
    Both losses are one borderline fault (5 deg LiDAR yaw, goal_007): a 6 cm lateral term in
    the estimate flips the twin's verdict, so the response needs parameter uncertainty, not
    only model uncertainty. Harmless trials: 1 stop, 21 kept corrections, 22 released of 44
    (v2: 0 / 2 / 42); the stop comes from the futures band, which otherwise changes nothing.
    Needed a gyro gain bound (gain 0-2), level-only models at the early check, and a tracked
    NDT correction. Development evidence; the per-sensor model's advantage (unmodelled
    faults) needs closed-loop recordings of them.
  - **Identified twin (2026-12-05, `twin_v3.py`, `twin_fidelity_v3.py`,
    `analysis/twin_fidelity_v3/report.md`).** The frozen twin's car was the MPC's own model:
    a kinematic bicycle with 0.24 s delay plus 0.27 s steering lag. AWSIM's car, identified on
    the 6 nominal drives and tested on the 7 relay-nominal drives:
    - understeer r = v tan δ / L / (1 + A + B v²), A 0.0173, B 0.00191;
    - rear-axle sideslip −0.91° per m/s²;
    - steering follows the gate's command within 0.02 s delay plus 0.03 s lag (0.02° rms, vs
      0.55° for the MPC's model).

    Understeer alone made fidelity worse: 61/71 consequences matched, vs 66/71 for the frozen
    twin. The reference path was the nominal driven path, which already runs ~0.1 m wide in
    curves (up to 0.5 m), so the understeer was counted twice. With the MPC tracking
    Autoware's recorded planned trajectory (`identified_planned`):
    - fidelity 67/71, the same 4 misses as every variant;
    - steering error in turns 1.08° → 0.60° rms on the held-out fault-free drives, signed bias
      −0.57° → −0.07°;
    - path offset 4.4 → 5.9 cm rms.

    The twin with the kinematic plant reproduces the frozen one bit for bit. A numba MPC is
    3.6× faster (max difference 2e-18), about 1.5 s per 75 s rollout.
  - **v3 on the identified twin (twin-scored, same trials).** Prevented: dev IMU 16/17, dev
    LiDAR 3/3, held-out LiDAR 9/10 (old twin 16/17, 2/3, 7/10; v2 on the old twin 16/17, 3/3,
    8/10). 0 caused, 0 stops on harmless trials. The 5° goal_007 loss that motivated
    "parameter uncertainty" is prevented: the old plant flipped the verdict, not the estimate.
    Duplicate hook definitions in framework_eval_v3.py (the version without the `te_` fix
    won) were removed; a rerun of the 27 dev LiDAR trials is identical.
  - **Live information (`--live-info`).** The predictions use only what a live supervisor has:
    the EKF history for the start state and speed, a speed prior by route position, and
    rollouts started from the alarm. Results: 17/17, 1/3, 9/10. Held-out is unchanged; one IMU
    trial is gained. Two borderline dev trials are lost (5° LiDAR yaw, goal_007): real exit at a
    0.75 m peak, twin 0.72 m, so a few centimetres of start state decide them. Being tested: a
    prediction guard band of the twin's own error (0.08 m, the median peak-deviation error in
    `twin_fidelity_v3`), `--guard 0.08`.
  - **Live supervisor (`supervisor_core.py`, `live_supervisor.py`, `response_relay.py`,
    `docs/live_run_plan.md`).**
    - Bag-replay tests over ROS: the relay is bit-exact in pass-through, the substitute and the
      NDT correction are exact, and the wiring guard fires without consumers. The node reproduces
      the offline decision on an imu_bias_008 bag.
    - Decision latency: about 2.5 s with 6 workers (1.5 s per rollout, monitor stage then correct
      stage).
    - The shadow replay found a live-only bug. The core waited on the slowest stream, so NDT
      losing lock froze it before deciding (imu_stuck). Now a stream silent for more than 0.5 s
      no longer holds the clock, and the settling reference becomes NDT's last stamp, as offline.
  - **Guard band and v2 on the identified twin (2026-12-06 runs).**
    - Guard 0.08 m, recorded information: 29/30 vs 28/30 without it; adds 1 harmless stop on
      dev and 1 on held-out.
    - Guard 0.08 m, live information: 29/30 vs 27/30; adds stops on 1 of 8 dev and 3 of 16
      held-out harmless trials.
    - Not adopted as the default (guard 0); kept as a sensitivity result.
    - v2 re-scored on the same identified twin: IMU 16/17, held-out LiDAR 10/10 (v3 9/10). So on
      the identified twin, v3's advantage over v2 is not in the prevented count. v3's case rests
      on the per-sensor model: it covers faults outside v2's six, adds the steering witness and
      gives one model for the twin and the relay.
  - **Full shadow replay with the NDT-lock fix (2026-12-05, `analysis/live_shadow/identified_planned_all.md`).**
    - Prevented 26/29 at offline timing, but 18/29 at live timing (decision + rollout compute).
      0 caused either way.
    - False alarms: 2/87 before onset; 0/13 fault-free drives with any alarm.
    - Compute latency with 6 workers: median 3.5 s, max 5.7 s.
    - All 8 trials lost at live timing are LiDAR mounting faults (lateral 1 m, yaw 5°) where
      Autoware leaves the road 2.0–4.0 s after onset. Offline timing acts at onset + 0.8 s; live
      timing acts at about onset + 4.5 s.
  - **Where the time goes (2026-12-07, `latency_profile.py`).** Per 0.1 s evidence step: 20
    models (5 gyro, 3 + 3 + 1 NDT, 3 steering, 5 splines) plus none, about 30 τ candidates each,
    so about 455 least-squares fits per step.
    - The per-τ loop took 113 ms per step (max 208 ms): slower than real time.
    - A decision took 14 rollouts (7 hypotheses × monitor + correct) at 0.56–0.85 s each on an
      idle core, and about 1.4 s under load.
    - The side is decided at the alarm step in most trials; settling takes 0.5 s on the LiDAR
      steps. Evidence time is not the bottleneck; rollouts are.
  - **Speed-ups, results unchanged.**
    - **Batched fit** (`explain_v3._fit_all_fast`): each model's τ grid is solved in one batched
      SVD least squares, with the same minimum-norm solution and cutoff as `lstsq`. 5× faster
      (13 ms per step). Identical side, change time, best model and plausible set on all 77
      alarmed fault trials.
      - It exposed an exact tie: at the alarm, a step and a ramp with one sample after τ are the
        same column, so rounding picked the winner. Ties now go to the model listed first, the
        simpler one.
    - **Twin speed lookup:** interpolated once per rollout instead of every 5 ms step. Still bit
      for bit with the frozen twin (selftest), and 22% faster per rollout.
    - **Concurrent decision** (`supervisor_core._choose`): monitor and correct rollouts are queued
      together, and the decision is taken at the first result that settles it; the rest are
      cancelled. The replay computes the same schedule from per-rollout times
      (`schedule_latency`).
  - **Act first, verify after (NDT hold-out = correction, `--hold-correct`).** At the NDT side
    decision, NDT comes back corrected by the estimate at that moment, re-fitted every 0.5 s.
    Before, NDT was dropped until the twin decided. This mirrors the gyro side, where the
    hold-out (the substitute) already is the correction. The twin then confirms, releases
    (monitor) or stops.
    - On the two lost lidar_extr_dy_all_10 goal_007 trials: drop departed at live timing; correct
      gave ok at 0.19 m, and offline timing also improved from 0.26 to 0.19 m.
    - **Full evaluation (2026-12-07, unified K, same code both ways).**
      - **Offline, drop:** recorded information 16/17, 3/3, 9/10 (28/30); live information
        17/17, 1/3, 9/10. Same as before the model unification.
      - **Offline, correct:** recorded 16/17, 2/3, 9/10; live 17/17, 1/3, 9/10. 0 caused
        either way, with the same harmless stops and corrections.
      - **Shadow replay, all 87 fault trials, 6 workers, concurrent schedule:**

        | NDT hold-out | prevented, live timing | prevented, offline timing | caused (of 38 harmless) |
        |---|---|---|---|
        | drop | 18/29 | 26/29 | 0 |
        | correct | 26/29 | 26/29 | 0 |

        - With correct-at-hold, live timing loses nothing to compute.
        - Decision compute: median 3.0 s, max 4.3 s, under 6 parallel replays (3.5 / 5.7 s
          with the staged schedule).
        - False alarms unchanged: 2/87 before onset, 0/13 fault-free drives.
      - **The remaining misses** (3 in the replay, the dev loss offline) are all the borderline
        5° yaw goal_007 trials, released by "monitor". With correct-at-hold, monitor is close to
        no response, which the twin predicts at a 0.71 m peak while the real car exits.
        - With drop, monitor looked unsafe only through the drop-then-re-feed jump. So drop
          "won" that trial partly by artefact.
      - **Guard on release only (`--guard-release 0.08`, adopted as the default).** Releasing a
        correction needs the twin's own error as margin; correct and stop are predicted without
        it.
        - Offline: recorded information 16/17, 3/3, 10/10 (29/30); live information 17/17, 2/3,
          10/10 (29/30). 0 caused.
        - Harmless trials: stops unchanged (0 recorded; 1 dev live, as before); kept corrections
          up from 4 to 8 of 16 held-out (live information).
        - Shadow replay: **28/29 prevented at live timing, equal to offline timing**, 0 caused of
          38 harmless, 1 stop (lidar_range_all_08, harmless), monitor 15 / correct 54.
        - Compared with the full guard (0.08 on every prediction): the same 29/30 offline,
          without the 3 extra harmless stops.
  - **NDT correction on the point clouds (2026-12-08, `--ndt-fix cloud`, `live_run_plan.md`).** A LiDAR
    mount error reaches NDT and perception alike, so a pose correction leaves every perceived object
    displaced (by the mount error, and the more so after the correction moves the ego). The LiDAR
    relay now applies v3's estimated NDT error E to the clouds in base_link instead; the supervisor
    adds E back on the NDT it reads, so v3 itself is unchanged.
    - Recorded trials confirm the frame algebra E = T_bk F^-1 T_bk^-1: 5° mount yaw → NDT error
      −5.00° / +0.07 m (predicted −5.00° / +0.08 m); 1 m shift → −0.99 m (predicted −1.00 m).
    - Fault then correction: points back within 6 cm out to 40 m (E's longitudinal part is not
      estimated). Uncorrected, 5° displaces a point at 40 m by 3.5 m.
    - Gyro faults are different: the LiDAR is intact, so objects are placed through the wrong EKF
      pose and the gap error is about heading error × range, near zero at contact; the gyro
      substitute removes it (independent review, 2026-12-08; not yet measured).
    - ROS-tested on an isolated domain (`test_lidar_cloud_correction_ros.py`); not yet run in AWSIM.
    - Adopted as the method (default `--ndt-fix cloud`), not compared live against the pose
      correction (decision 2026-12-08).
  - **Live pilot, 2026-12-09 (goal_007, one trial each, `--supervisor --lidar-relay`).**
    - Fault-free (`live_nominal` t2): no alarm, no action, goal reached. The first attempt was
      `engage_failed` (moved to `_invalid` by the runner).
    - Gyro bias 0.08 (`live_imu_bias_008` t1): alarm 0.1 s after onset, gyro substituted, decision
      correct (monitor would have left the lane at 12.7 s); EKF within 0.02 m / 0.9° for the rest
      of the trial. Its two stops were Autoware's: a red light (group 1464, red 433-465.5 s) and a
      yield to a car crossing at 12-13 m/s on green (~4 m/s² brake).
    - LiDAR mount yaw 5° (`live_lidar_extr_yaw_all_50` t1): the cloud correction worked (NDT within
      0.2° of truth while the fault was on), but **nothing released it**: the episode ended at
      alarm + HORIZON_S (60 s), the same moment the fault's 60 s schedule ended, and the relay kept
      rotating clean clouds by 5°. NDT +5.1°, EKF +4.7°, the car stopped on a green light and the
      trial ended `stuck`. Not caught offline: the offline evaluation stops at the 60 s horizon.
    - **Hold published late:** the "act first" hold went out only after the early check's
      rollouts, 2.3 s after it was decided, in both fault trials (the twin assumed 0.3 s).
    - **Wrong service names** (found before the first trial): the gate's emergency stop / clear
      services are `/control/vehicle_cmd_gate/<name>`, not `.../service/<name>`. The supervisor's
      stop would have been a silent no-op; the runner hung on the clear call.
  - **Release (2026-12-09, `supervisor_core.py`).** A held correction is released when the fault goes
    away, judged by the residuals and band (nominal floors R1 0.30°, L1 0.14 m) that raised the alarm:
    - gyro: the raw gyro's 1 s residual back inside the band for 2 s, where the held error model
      says the fault would show (a scale gyro on a straight shows nothing), and the raw gyro alive
      (sd > 5.5e-8 rad/s: a stuck gyro is exactly constant, ~1e-19; a healthy one at a standstill
      ~1e-6 — a frozen gyro agrees with NDT whenever the true rate equals the frozen value);
    - NDT: a heading error keeps the 1 s sideways residual L1 out of the band while moving (pilot:
      0.6-0.9 m against 0.14 m for the whole fault, back inside at its end), so the same rule
      applies; a pure lateral step shows only when it changes, so its end is a new excursion, fitted
      3 s later and released when the change goes back toward zero by at least half the held size
      (the tracked level of a 1 m shift drifted to -0.5 m; the change at the end was +1.04 m). A
      change that does not end it is not re-sized (that is a new fault): tracking stops and the
      level is held constant, as it is after the 60 s horizon (a refit across a change, or the
      relay extrapolating the last rate, reached 3.4 m). Excursions within 2 s of a correction command are
      ignored (the switch to corrected clouds glitches one sample); holding the level constant is
      not such a command (it fired at the horizon, the moment the 60 s LiDAR schedules end, and
      masked their end).
    - After a release the detector re-arms 2 s later (was 10 s: the gyro bias came back 2.9 s
      before the re-arm in the pilot replay; 1 s was tried and was too short, live pilot 2).
    - The hold is now published the moment it is decided, before the early check.
    - Replays of the pilot trials (`replay_live_trial.py`, the live add-back included): LiDAR
      released 3.0 s after the fault ended; gyro: all 4 bias periods caught within 0.1 s and
      released 2.9 s after each ended; fault-free: no alarm.
    - Robustness: an episode at the very end of a drive (the twin runs out of route) is scored
      harmless instead of crashing the step; a 'correct' with no correction window holds NDT out
      and releases on its residuals; the release checks skip silent streams.
    - Over every cached fault trial (`release_check.py`, `analysis/live_shadow/release_check_all.md`):
      87 fault trials, 72 releases (gyro 44, NDT 28), **0 while the fault was still on**, no
      crash, no alarm on the 13 fault-free drives. All 14 trials of the LiDAR faults in the live
      block (yaw 5°, shift 1 m) released 2.9-3.1 s after the fault ended (one 0.4 s). Still held
      to the end: 4 small LiDAR faults (shift 0.3 m, yaw 0.5° / 2°, delay 5 ms) and 2 gyro trials
      ending in a monitored episode. 35 trials are not judgeable (recorded without v3, NDT lost
      lock before the fault ended).
    - **Live pilot 2 (2026-12-09, release code):**
      - Gyro bias 0.08, 3 bias periods: each detected 0.1-0.2 s after onset, hold applied 0.02 s
        after the side decision (was 2.3 s), released 2.95-3.0 s after each bias-off, re-armed 1 s
        later and re-detected at the next onset. EKF within 0.06 m / 1.2° all trial; goal reached.
      - LiDAR yaw 5°: hold 0.4 s after onset; NDT within 0.4°, EKF within 0.15 m / 0.4° during the
        fault; released 3.1 s after it ended; goal reached. **Cost of the release delay:** for those
        3 s the correction rotated clean clouds by 5°, so NDT read +5° and the EKF reached +3.4° /
        0.44 m before recovering within 2 s.
      - A 1 s re-arm after the NDT release alarmed on NDT's own jump back (still in the 1 s
        window) and held a spurious correction (+1.7° tapering to 0) for 8 s, then monitor and
        release. Every release now re-arms after 2 s (one rule for all faults: the release's own
        effects leave the residual window and the fault is confirmed gone).
      - The release delay's cost is kept as a stated limitation, not engineered away in this paper:
        until the fault is confirmed gone the correction stays, and on a fault that has ended it
        is itself the error.
    - **engage_failed from a leftover route (2026-12-09, IMU block):** every trial that evening
      started with the previous trial's route still active (the runner cleared it only when
      Autoware said DRIVING / PLANNING; the near-start reset path never clears it). The new goal
      was set on top, planning went silent; most trials recovered at the 60 s re-set, one never
      did. The runner now always clears the route and waits for UNSET before setting a goal.
    - **v3 armed between trials (2026-12-09, IMU block):** after a goal was reached the trial's core
      stayed armed through the runner's reset. It alarmed (NDT side) on the parked / resetting car,
      shifted the clouds 0.25 m and called the emergency stop just before the teleport; the next
      trial's localization re-initialised 4.1 m / 8.6° off, planning gave a 2-point zero-speed
      trajectory and the car never moved (invalid, the runner stopped). The runner now pauses the
      supervisor (active_goal_id none: no core, all pass, stop cleared) as soon as a trial ends.
    - **Monitor-hold + twin-failed rule (2026-12-10, IMU block, 30 trials).** 28 trials: every
      decision correct, every fault period released after it ended. The 2 stuck trials are the
      only monitor verdicts; both released the gyro hold mid-drive with the fault still on
      (kept in `<campaign>/_superseded/`):
      - imu_scale goal_012 t3: no turn since onset, so no scale fit existed (not dropped by BIC:
        not fitted); every bias-type rollout was harmless → monitor → released mid-turn with
        the 1.8x scale still on; EKF yaw error 0.4 → 21.6° in 4 s, NDT lost lock, stuck.
        Testing every single-term model would not have helped (tested: same verdict).
      - imu_stuck goal_007 t3 (3rd period): every monitor rollout was 'empty' = harmless; the
        twin, started 15 s before the window from the live EKF history, left the road with the
        0.08 m guard before the fault window began and stopped. The empty rule was meant for an
        episode at the route's end (140 m remained). On nominal ground truth the twin drives
        this stretch fine.
      - Fix 1, monitor-hold: a monitor verdict while a hold is in place keeps the hold, as a
        correction from the best model, until the release rule says the fault has gone. The
        rule is now: fault detected → correct; fault gone (residuals) → release; the twin
        decides whether correcting is enough (else stop). 'Monitor' stays logged and is the
        consequence prediction reported; live it no longer changes the action.
      - Fix 2, twin-failed: a rollout that departs before the fault window returns
        consequential None: unsafe for monitor, no evidence against correct (no stop).
        Replayed, stuck t3's 3rd period → correct (correct rollouts 0.26 m peak).
      - Offline release check with both (87 fault trials, 13 nominal): 84 releases, 0 premature,
        median delay 2.95 s, 0 alarms on nominal drives; 16 monitor-holds, 13 released after
        the fault ended, 3 held to the end (a stuck gyro on a straight, the last period of one
        bias trial, one 2° yaw trial).
      - The other 28 IMU trials had no monitor verdict, so their actions are unchanged: kept;
        only the 2 are re-run.
      - Re-runs: imu_stuck goal_007 t3: 3 periods, each correct, released 3.0 s after it ended;
        imu_scale goal_012 t3: correct, held to the end (as t1 / t2: a scale fault shows only
        in turns, so its end is not confirmed), goal reached.
    - **First live LiDAR trial with monitor-hold (2026-12-10, yaw_all_50 goal_012 t1).** Alarm
      0.1 s after onset; decision correct (ndt_yaw:a+d; twin: monitor → 1.04 m peak deviation,
      10.5 m on the 'down' future; corrected → 0.22 m); released 3.0 s after the fault ended;
      goal reached, lateral RMSE 0.19 m. Its stock control arm: 3/3 stuck, lateral RMSE
      0.36-0.38 m. The twin's monitor prediction agrees with the stock outcome (evidence that
      the prediction is right, not that it changed the action: monitor-hold corrects either way).
      - **CMD_GUARD timed from the decision's data time (fixed):** the decision took 3.3 s, so the
        guard (t + 2 s) had expired when the correction went out; the switch to corrected clouds
        read as an error change, was ignored, and froze tracking 3 s after the start (frozen at
        5.16° against the 5° fault: harmless for a step, wrong for a ramp). The guard now runs
        from the data time at which the command is issued (live, data keep arriving during the
        rollouts; serial replay unchanged).
    - **False stop from a future; stop needs evidence; stop and recover (2026-12-10, LiDAR block,
      yaw_all_50 goal_012 t1).** Decision stop 3.3 s after a 5° step (MRM, goal not reached);
      goal_007 t1/t2 corrected and released normally. Reproduced at the live decision time
      (452.67 s): best model a spline; its end slope (the tail of the step) 1.9 deg/s; the
      futures extend the best model at its recent rate for the 60 s horizon: trend +21°, up
      +108°, down -118° at 60 s. The first correct rollout to finish was fut:up, tracked
      correction 1.22 m (0.6 m offline), and one unsafe correct rollout means stop; every fitted
      model's correction stayed within 0.2 m.
      - Stop rule: a future can reject monitor but never escalate to stop; only a BIC-plausible
        model can (`_unsafe`). Same principle as monitor-hold: an action-changing decision rests
        on evidence.
      - Stop and recover: a stop is held while the hold stays in force and released by the same
        release rule (NDT correction frozen at the stop; gyro model held); the release clears the
        emergency stop (`clear_stop`, live node → clear service) and the vehicle drives on. The
        runner no longer ends an active-supervisor trial on MRM after 30 s (only the stuck
        timeout) and re-engages once MRM returns to NORMAL. Forced-stop replays: LiDAR yaw stop
        cleared 3.0 s after the fault ended, gyro bias 2.9 s. A fault whose end is invisible at
        a standstill (stuck / scale gyro) keeps the vehicle stopped to the stuck timeout.
      - Offline release check after both: 86 releases, 0 premature, 0 alarms on 13 nominal drives;
        stops 2, both on fitted models (lidar_extr_yaw_top_50 goal_007: ndt_yaw:a+d;
        lidar_range_all_08: ndt_lost); their stock trials reached the goal (watch for false stops).
      - goal_012 t1 (stop) and t2 (goal reached) moved to `_superseded` (old stop rule).
      - Pilot A (yaw_all_50 goal_012, new rules): correct (ndt_yaw:a+d), released 3.0 s after the
        fault ended, goal reached. A mid-fault `supervisor_change_ignored` froze tracking at
        35 s (also on goal_007): harmless for a constant fault, watch on ramps.
      - Pilot B (yaw_top_50 goal_007) never left the start (invalid twice, not the supervisor:
        it never armed, no command, the fault never armed). Localization fine (0.04 m); the
        behavior path planner held the car ~3 m after the start (factor 6 at 0.1 m), as in the
        good goal_007 starts, but an AWSIM pedestrian (~1 m/s) paced 4-24 m from the ego for the
        whole 100 s and the car never got its gap. The good trial had it at 11-19 m. Restart
        AWSIM (resets its pedestrians) before re-running a goal_007 start that sits there.
      - First LiDAR batch (11 trials: yaw_all_50 ×2, dy_all_10 ×6, yaw_all_20 ×3): 9 correct →
        released → goal reached. dy_all_10 goal_007 t2 and t3 decided **stop** (on fitted models,
        not futures) and ended `mrm_mrm_succeeded`, both exactly 52 s after the stop, before the
        60 s fault ended. Cause: a runner bug, not Autoware: the supervised MRM wait shared the
        `still` counter with the velocity check, so each stopped second counted twice and the
        trial ended at half the 100 s timeout. In t2 the supervisor released 3.0 s after the fault
        ended and `clear_external_emergency_stop` succeeded, 5 s after the runner had stopped
        recording. Fixed (own counter for supervised runs; stock runs unchanged). Both to move to
        `_superseded` for re-run; the live resume after a clear is still unverified.
      - Possible false stops: the stock arm reached the goal on all 4 dy_all_10 goal_007 trials
        (lateral RMSE 0.15-0.20 m). t2: corrected rollout consequential only at 58.9 s of the
        60 s horizon (peak 0.32 m). t3: corrected peak 0.85 m > monitor 0.71 m for ndt_lat:a+d,
        i.e. the twin says correcting is worse than doing nothing; likely the drift term
        extrapolated over 60 s against a frozen correction. To review offline (rep_at at te
        1827.28 / 2415.98) together with the 2 offline stops above.
    - **Live phase 1 results (2026-12-10, `paper_results.py`, logs only; dropout_all_20 not yet
      collected).** 54 live fault trials + 6 nominal, all valid.
      - Goal reached, live vs stock: imu_bias_008 6/6 vs 0/6, imu_scale 6/6 vs 0/6, imu_stuck
        6/6 vs 0/6, imu_bias_003 6/6 vs 5/6, yaw_all_50 6/6 vs 4/7, yaw_all_20 6/6 vs 6/7,
        dy_all_10 6/6 vs 7/7, yaw_top_50 6/6 vs 2/2, range_all_08 6/6 vs 1/1 (stock arms of
        yaw_top_50 and range_all_08 still incomplete). Live lateral RMSE 0.14-0.19 m everywhere
        (stock imu_stuck 0.69, imu_bias_008 0.39, yaw_all_50 0.29).
      - Nominal: 6 drives, 6.25 km, 0 alarms, 0 stops.
      - Detection: every IMU bias / stuck and LiDAR episode detected; imu_scale 12/18 (the
        undetected ones are to check against turns: a scale fault is invisible when straight).
        Median delay 0.01-0.4 s (LiDAR, IMU bias), 2-3 s (scale, stuck). Side right in every
        detected episode; model family right in every final decision.
      - Release after the fault ended: median 2.7-2.9 s (IMU), 2.9-3.0 s (LiDAR extrinsic).
        1 premature release (yaw_top_50 goal_012 t3, rule (b) at 16.6 s into the fault: an NDT
        error change "cancels the held error"); re-alarm 2.1 s later, corrected, final release
        3.0 s after the end. 3 imu_scale episodes held to the end of the trial.
      - **Live stop and recover works:** yaw_top_50 goal_007 t4/t5 stopped on ndt_yaw:a ~14 s
        into the fault, held ~49 s, released 3.0 s after the fault ended, clear succeeded, goal
        reached. Their stock arm reached the goal 2/2 (stock goal_007 t1 still left the margin
        3.9 s after onset, peak 0.66 m), so whether stop was needed over correct is open.
      - **Supervisor stalls in a total NDT outage (range_all_08):** the lost channel detects at
        0.4 s, but the alarm and decision are issued only when NDT returns, at the fault end
        (60 s later) in all 6 trials; 3 then stop for 4 s (released 4.0 s after the end), 3
        monitor. The supervisor is clocked by NDT data, so with no NDT it does not step.
        Autoware drove through on the EKF (goal 6/6, stock 1/1). range_all_08 is therefore not
        a test of the decision, only of detection; needs the supervisor stepped on the gyro /
        a timer and a re-run before it goes in the paper.
      - **Harm table (`paper_table.py`; harm = recorded road-edge departure / lane exit within
        onset + 60 s; stock from the offline v3 replay of the stock recordings, live from
        `live_eval`):** stock -> live harmful: bias_003 0/6 -> 0/6, bias_008 2/6 -> 0/6, scale 6/6 ->
        0/6, stuck 6/6 -> 0/6, yaw_all_20 0/7 -> 0/6, yaw_all_50 7/7 -> 0/6, yaw_top_50 2/2 -> 3/6,
        dy_all_10 7/7 -> 1/6, range_all_08 0/1 -> 0/6; nominal 0/6. Twin on stock (any hypothesis
        harmful under monitor, 0.08 m guard, vs recorded outcome): TP 28, FN 2 (yaw_top_50), FP 11,
        TN 7. Scoring "none" (no guard) instead gives FN 5 on yaw_all_50: the guard matters.
      - **yaw_top_50 goal_007 harmful 3/3 = the NDT-lost re-arm gap:** NDT lost at ~1.6 s ->
        ndt_lost decision with no action -> REARM_S 10 s -> heading alarm at ~11.7 s; departure at
        5.7-6.2 s. REARM_RELEASE_S (2 s) applied only after a release with the fault gone; the
        no-action lost outcome fell into REARM_S. Fixed (supervisor_core `_lost_wait`): re-arm
        REARM_RELEASE_S after NDT returns. `replay_core.py` on the 3 live recordings (faithful up to
        the live first command): hold at 4.3 / 3.9 / 3.7 s, decision correct (not stop) at 4.8 /
        4.3 / 4.2 s, 1.4-2.3 s before the live departure. Prevention needs a live re-run.
      - **NDT-lost detected while the gap is open** (supervisor_core `_open_ndt_gap`): E.lost_alarms
        (frozen) finds a gap between two NDT stamps, so live a total outage was seen only when NDT
        returned. Same rule and alarm time (last stamp + lost_s, moving). Stock range_all_08
        replay: alarm at detection (was +60 s live), stop, released when NDT returned.
      - dy_all_10 goal_012 t1 harmful live: road-edge departure 53.5 s into a tracked correction
        (ndt_lat:a+d), peak 0.65 m: the drift term over a long correction.
      - Twin at the decision (best model): monitor predicted consequential in 78/106, correction
        predicted safe in 99/106. Goal reached / lateral RMSE hide harm: stock dy_all_10 reached
        the goal 7/7 (RMSE 0.15-0.20) yet every trial left the road-edge margin 2.0-3.4 s after
        onset (peak 0.78-1.03 m; offline v3 recorded outcome, onset + 60 s), so the twin's
        "monitor is consequential" 6/6 was right. Score harm by the recorded 60 s outcome, never
        by goal / RMSE.
    - These replays show the code is safe to run (no crash, nothing released early); they are not
      evidence of release timing: recorded without v3, a trial's state after a consequence differs
      from a corrected one. The live trials are.
  - **Latency before / after (2026-12-07, `analysis/latency_profile/{before,after}.md`, 29 trials,
    one process, idle machine).**
    - Fit: mean 70 → 30 ms per call, including the long tracking refits.
    - Per rollout: 1.3 s on fault trials (a fault-free rollout is 0.56 s).
    - Decision with 6 workers: median 2.64 s (staged) vs 2.66 s (concurrent), max 5.1 → 4.0 s.
      Concurrency only trims the tail.
    - Budget (Autoware onset → consequence) against protection and decision times:

      | fault | budget | protection starts | twin decision |
      |---|---|---|---|
      | lidar_extr_dy_all_10 | 2.2–2.8 s | 0.3–0.4 s | 2.7–4.1 s |
      | lidar_extr_yaw_all_50 | 4.0 s | 0.6 s | 4.2 s |
      | imu_stuck | 5.9 s | 2.8 s | 6.0 s |

    - With the decision as the protective step, the fastest faults are lost. Act-first
      protection is within budget on every consequential trial.
  - **One vehicle model (revision notes 1 and 11, `vehicle_model_forms.py`, `analysis/vehicle_model/forms.md`).**
    - The K witness now uses the twin's model and constants (`configs/twin_plant_v3.json`):
      K = ∫ v tanδ / (L(1 + A + B v²)) dt − ∫ g dt. It replaces the separate subtraction
      correction (A 0.0180, B 0.00193). The steering signature columns carry the same 1/D(v).
    - σ_K: 0.210° → 0.109° on the 6 fit drives and 0.213° → 0.112° on the 7 held-out drives
      (the old subtraction form gave 0.111°). The K alarm floor is 1.22°.
    - Forms against AWSIM truth, held-out rms in turns (deg/s):

      | form | rms in turns |
      |---|---|
      | kinematic | 0.480 |
      | textbook 1 + B v² | 0.286 |
      | slip-velocity 1 + C v | 0.262 |
      | constant 1 + A | 0.259 |
      | 1 + A + B v² | 0.258 |

    - Sideslip prefers the textbook linear-tyre form β = s·a_lat over β ∝ r. So the slip-velocity
      tyre hypothesis is not confirmed.
    - Turn speeds span only 2.5–4.5 m/s, too narrow to separate v from v².
    - AWSIM (Vehicle Physics Pro) exposes no cornering stiffness, so C_f and C_r cannot be taken
      from parameters.
    - Written model: the textbook understeer form, B = K_us / (g L), so K_us ≈ 3.0°/g from
      B = 0.00191. A (1.7 %, constant) stays in code with a comment: AWSIM sets both front wheels
      to the commanded angle (`AutowareVPPAdapter.SetWheelSteerAngleDirectly`), with no Ackermann
      geometry.
  - **Literature check of alternatives (independent research agent, `docs/references/fdi_alternatives/REPORT.md`).**
    - Nothing obviously better: v3 is the textbook multi-hypothesis sliding-window GLR test
      (Willsky & Jones 1976; Törnqvist et al. 2005).
    - IMM, parity space, observers and Bayesian changepoint methods either reduce to it or
      identify less.
    - Two cheap improvements: a margin-based sequential stopping rule (MSPRT/Nikiforov), and
      recursive sufficient statistics.
    - Multiple faults: add pairwise hypotheses and report non-isolability.

- **Step 2 (perception scenarios) infrastructure, built and checked offline** (2026-12-07; full
  status in `docs/step2_perception_scenarios.md` §E). No AWSIM run yet.
  - **Built:**
    - scripted actors for H3 stalled car, H2 lead hard brake and H1 cut-in
      (`hazard_scenarios.py`, `hazard_director.py`);
    - scenario spots for all 26 goals;
    - eight object-level faults on objects_filtered (`object_faults.py`,
      `object_fault_injector.py`);
    - a consequence labeller (`hazard_metrics.py`);
    - 14 `s2_*` campaigns;
    - runner guards that mark a trial invalid if the actor never spawned or was never tracked, or
      an object fault never hit it.
  - **Checks:**
    - 19 unit tests;
    - 10 fault tests on recorded PredictedObjects;
    - a ROS integration test of both nodes on an isolated domain (4 cases, all pass);
    - a dry run of every campaign on the recorded nominal drives (all spawn and reach the actor;
      the ego is within 0.13 m of the actor's lane reference);
    - a proxy check of the labeller on real nominal traffic: 34 vehicles, 0 collisions, 33
      injected, front gaps ≥ 6.0 m.
  - **AWSIM constraint found in its source:** every spawned NPC is destroyed after 30 s. The
    stalled car is therefore spawned at ≤ 15 s time-to-arrival and re-spawned early while the ego
    is still > 50 m away (a red light between spawn and spot broke it on goal_012). Blocked time
    beyond ~30 s near the actor is censored.

- **Risk loop: risk-to-response, fault-free, offline** (2026-12-07; `experiments/lib/risk_loop.py`,
  `risk_loop_offline.py`, `risk_bench.py`; 20 tests in `test_risk_loop.py`).
  - **Design.**
    - **Autoware stays the planner.** Every 0.5 s the loop predicts 8 s ahead (Autoware's own
      trajectory covers ~35 m + 5 s × speed).
    - **Minimal intervention.** Only when following Autoware is predicted unsafe does it hand
      Autoware's controller the least disruptive safe *edit of Autoware's own trajectory*. Ranked
      by disruption cost:
      - speed caps;
      - lateral shifts within the drivable area (entered at ≤ 1.5 m/s²), with or without a cap;
      - a comfortable stop;
      - emergency swerves (≤ 4 m/s²);
      - the gate emergency stop.

      Every edit starts from the car's current offset and lateral rate, and blends back to
      Autoware's path.
    - **Keep going.** When Autoware is safe but blocked behind a stationary obstacle for 3 s
      (Autoware's own ambiguous-vehicle threshold) and no stop factor is ahead, a pass edit is
      offered.
    - **Let Autoware react first.** Deferral: wait while a response of no higher cost will still be
      available one cycle later.
    - **Commitment and stability.** Keep the response in progress while it stays safe, and continue
      an issued trajectory instead of restarting it.
    - **Hysteresis**, and an override only if it actually reduces the risk.
    - **Terminal check:** every future must end able to stop comfortably.
    - **Scene prediction is ground truth.** The recorded track's actual future, or the scripted
      actor. Never Autoware's predictions, which would be circular. No follower case.
    - **Mechanism:** the trajectory relay (`docs/autoware_trajectory_override.md`).
  - **Further rules (later 2026-12-07):**
    - **Proportionality.** A marginal side-by-side conflict justifies only mild responses: follow's
      gap better than −0.5 m, with a parallel vehicle alongside, which is tracked-box noise for a
      car in the next lane.
    - **Deferral margin.** Defer only while the later response keeps 0.25 m beyond the minimum gap.
      Waiting into thin margins ended in a collision.
    - **No mid-manoeuvre handback.** An override never drops to an unsafe Autoware plan.
    - **Re-anchoring.** A committed plan is re-anchored to the ego's actual position. Live cycles
      are not exactly 0.5 s of sim time apart.
    - **Pedestrian time cap.** A crossing pedestrian crosses at the latest 8 s after appearing (not
      waiting forever for a car that stopped).
  - **Honest scene oracle and loop fixes (2026-12-08).** Read this before any number below.
    - **The bench oracle was clairvoyant.** The scripted actor's "ground-truth future" was a copy of
      the scenario run forward, so it also foresaw *when* the lead would brake, the car cut in or the
      pedestrian step out, before anything visible happened. Now `Scenario.freeze_intent()`: a
      manoeuvre appears in the future only once it has started (`--oracle onset`, the default; the
      live hazard director publishes the same). `--oracle full` reproduces the old bench, `--oracle cv`
      is constant velocity from the actor's state (no oracle).
    - **Urgent engage** (`urgent_s` 3.0): a conflict predicted within 3 s engages on the first
      unsafe cycle. With the 2-cycle confirmation, the helpful swerve was gone by the second cycle.
      Off: 5 bench collisions instead of 3 (two pedestrians).
    - **Committed-edit off-by-one** (`Loop._commit`): the remainder started at the point the ego was
      already at, so every cycle repeated one 0.1 s step. A committed edit ran at 80 % of its speed
      at 0.5 s cycles (this had acted as a hidden brake in cut-ins) and froze a stopped car at
      0.1 s cycles. Also, once engaged, a re-issued edit now starts at once (no 0.1 s on
      Autoware's plan).
    - **A pass is not pre-empted** by an override while some pass is safe (following Autoware is
      unsafe mid-pass by construction); a pass that ends with Autoware's plan unsafe hands over to
      an override in the same cycle. Committed-trajectory anchor ties (a car at standstill) go to
      the last tied point, where the motion starts.
    - **Live timing** (found by `test_risk_live_ros.py`): the supervisor slept 0.5 s *after* each
      70–85 ms step, and the relay's stale guard was 0.5 s, so it fired on most cycles and stopped
      a pass. Now the supervisor runs at a fixed rate and the relay's `STALE_S` is 1.0 s (two
      cycles). Both ROS tests (pass + handback; MRM mid-pass) pass again.
    - **Cut-in scenario**: a latest trigger (`latest_s` = straight end − 5 m), so the cut-in
      completes inside the straight. At 0.8 × speed from 30 m the TTC trigger came only past the
      straight, and the actor drove on at the lane offset into the turn, off the road (the film C
      "map frame bug"). Sweep and `s2_h1_cutin` / `rs_h1_*` now use gap 20 m at 0.8 ×.
  - **Closed-loop scenario bench** (`risk_bench.py`, `analysis/risk_bench/default*.md`; films
    `analysis/risk_bench/films/`, `plot_risk_bench_film.py`, map render cache
    `build_map_render_cache.py`).
    - **Setup.** 156 runs on goal_007/012: 26 scenario settings × 3 arms. The car executes the chosen
      trajectory perfectly. "Stock" is an Autoware **stand-in** from the source reading:
      - stop 5 m behind, at ≤ 2.5 m/s²;
      - RSS cruise, braking at ≤ 2 m/s²;
      - avoid a parked car (≥ 1.0 m off centre) automatically;
      - wait behind an ambiguous one;
      - react to a cut-in only once it is predicted in the corridor within 1 s;
      - stop for pedestrians using constant-velocity prediction;
      - 0.3 s perception latency;
      - no occlusion.

    | Scenario (runs) | Stock | Levers | Edits | Edits: time lost (median), stops |
    |---|---|---|---|---|
    | Stalled car, 0 / 0.3 / 0.5 / 1.2 m (8) | 0, waits 48.2 s | 0, 48.2 s | 0 | **6.5 s, 0 stops** (passes) |
    | Lead brakes 3 / 6 / 8 m/s², gap 15 / 25 m (12) | 2 | 2 (+2 near) | **0** | 1.2 s, 1 stop (stock 7.2 s, 12) |
    | Cut-in, 30 m at 0.6 × / 20 m at 0.8 ×, TTC 2 / 3.5 s (8) | 3 | 3 | 3 | 1.9 s |
    | Pedestrian, left / right, 1.4 / 3 m/s, TTA 2 / 3 / 4 s (24) | 4 | 4 | **0** | −0.9 s |
    | **All (52)** | **9** | **9** | **3** | |

    Collisions, onset oracle. The 3 edits collisions are cut-ins at TTC 2 s: once the cut-in is
    visible, every response including the emergency stop is predicted to touch (film C).
    - **What the scene predictor is worth** (collisions; stock 9 in every row):

      | Scene future | Levers | Edits |
      |---|---|---|
      | full (foresees the trigger; the bench before 2026-12-08) | 0 | 0 |
      | **onset** (known once it starts) | 9 | 3 |
      | cv (constant velocity) | 9 | 4 |
    - **How edits avoided** (52 runs). It steered around the hazard in **28**:
      - stalled car: 6 passes, 2 shifts;
      - lead brake: 6 shifts, 3 passes, 1 pass + shift, 1 pass + swerve, 1 swerve;
      - cut-in: 1 shift, 1 swerve, 1 shift + swerve;
      - pedestrian: 4 swerves, 1 shift.

      Emergency swerves in 8 runs. 6 runs used speed only; in 18 it did nothing (the stand-in
      handled them).
    - **What it took to get edits safe** (2026-12-07). The first edits arm collided *more* than
      levers (9 vs 2): re-planning a lateral edit every cycle restarted its flat entry; responses
      flip-flopped and lost their lateral rate; comfort-rate dodges are too slow for late hazards;
      deferring into thin margins; dropping to Autoware mid-manoeuvre. Fixed by commitment and
      stability, Hermite blends from the current lateral rate, emergency swerves, the deferral
      margin, and no mid-manoeuvre handback.
  - **Fault-free driving** (78 nominal drives, 3.5 h, recorded futures). Edits: **6.0 override
    episodes per hour**, 0.5 % of the time, mostly shifts of 0.5–2.5 m; levers 3.4 per hour. No pass
    fired. Ego prediction along the track at 2 / 4 / 8 s: p90 1.4 / 4.7 / 13.4 m.
    - **Were they needed?** (`risk_episode_audit.py`, `analysis/risk_loop/episode_audit_*.md`.) Each
      episode against what Autoware actually did next: the realised gap between the recorded ego
      and the triggering agent over 8 s.

      | Class | Edits (/ h) | Levers (/ h) |
      |---|---|---|
      | needed: the recorded car came within 0.3 m | 2 (0.6) | 2 (0.6) |
      | pre-empted: contact on the plan of the moment, Autoware's replanning kept clear | 13 (3.7) | 6 (1.7) |
      | precautionary: predicted gap 0–0.3 m restored | 4 (1.1) | 3 (0.9) |
      | untracked: the agent's track ends | 2 (0.6) | 1 (0.3) |

      Pre-empted is redundancy with Autoware, not a wrong prediction (the futures are recorded).
      Next: model Autoware's replanning, or defer longer when the conflict is far. The 2 needed
      episodes have realised gaps of −0.05 and −1.05 m between perceived boxes (partly box noise).
    - **Margin.** Proposed (not built): tie the safety margin to the scene predictor's calibrated
      error per agent class and look-ahead, not to drive quality. A comfort-driven margin is a
      separate "comfort mode" claim.
  - **Settings swept** (`risk_sweep.py`, `analysis/risk_sweep/*.md`, `sweep.png`). Each on the 52
    bench hazards (onset oracle, averaged over 5 phase offsets of the decision clock) and the 78
    fault-free drives; confirmation held at ~0.5 s of time.
    - **Decision period** 0.1 / 0.2 / 0.3 / 0.4 / 0.5 / 0.6 / 0.8 / 1.0 s: edits collisions
      1.0 / 2.3 / 2.7 / 3.3 / 3.2 / 3.6 / 3.4 / 4.6. Levers ~9–10, except 5 at 0.1 s. Fault-free
      overrides 5–7 per hour throughout. Step 17 ms mean, 30 ms p95, flat in the period; live ROS
      cycles 25–85 ms, preflight two-agent scene ~100 ms. **0.2 s is affordable and safer than the
      0.5 s default; 0.1 s is not reliably within budget.**
    - **Horizon** 1–8 s: collisions 3.0–3.2 throughout (the can-stop tail, ~11 s at 11 m/s,
      carries the safety). Below 4 s the keep-going pass never fires: time lost ~330 s vs ~70 s.
      Compute 12.6 → 16.5 ms. **4 s is the knee.**
    - **Deferral margin** 0 / 0.25 / 0.5 m: collisions 3.2 at all three; fault-free overrides
      2.6 / 6.0 / 7.7 per hour. The 0.25 m default came from one collision at 0 m under the
      clairvoyant oracle; with the onset oracle it buys nothing. **0 m, or an uncertainty-based
      margin.**
    - **Joint Pareto grid** (`--param pareto`, 8 s horizon, cycle × margin × candidate set): the
      0.5 s / 0.25 m default was dominated. Defaults changed 2026-12-08 to 0.2 s / 0 m (confirmation
      4 cycles ≈ 0.6 s), templates kept (the lattice costs 98 ms p95 per step). Bench at the new
      defaults (phase 0): stock 9, levers 10, edits 3 collisions (`risk_bench/default.md`; the 0.5 s
      run is kept as `default_c05.md`).
    - **Live ROS test at 0.2 s** first failed: the pass handed back while the car was still beside
      the stalled vehicle, and the test's vehicle stand-in placed itself onto Autoware's path (a
      2.5 m sideways jump). The stand-in now steers by pure pursuit; 0.2 s and 0.5 s both pass
      (0.61–0.69 m clearance, 3 runs).
    - **MRM mid-pass (fixed 2026-12-08).** With realistic steering, an MRM mid-pass put the relay in
      PASS and Autoware's path steered back into the stalled car (collision at 0.2 s and 0.5 s; the
      old teleporting stand-in hid it). Not rare live: the MRM state flaps NORMAL/OPERATING in
      ~100 ms blips (38 in one trial). Now an MRM during OVERRIDE keeps the supervisor's path and
      brakes along it at 2.5 m/s^2 (held 1 s after the MRM clears); PASS / HANDBACK are unchanged,
      and the supervisor's commands are still obeyed. ROS test, MRM at 1 s and 2.5 s into the pass:
      no collision (stopped 5.2 m short / alongside at 0.67 m), relay never steps aside.
  - **Scene predictor data** (2026-12-08). The 78 nominal drives hold 2.8 track-hours (1.5 h of
    moving vehicles), median perceived track 1.1 s, ~1 min of a leader and ~4 min of an adjacent
    car; no NPC ground truth in the bags. Not enough for a learned predictor (public sets:
    ~570–760 h). The rule model `lane_ego` (`scene_baselines.py`: ADE@8 s vehicles 5.5 m vs cv 8.6,
    Autoware 7.4) is the honest oracle replacement now.
  - **Live chain** (`risk_supervisor.py`, `trajectory_relay.py`, `risk_traj.py`; the Autoware launch
    switch is README modification 12; `test_risk_live_ros.py`; runbook `docs/risk_loop_live_plan.md`).
    Closed-loop ROS test on an isolated domain, no AWSIM, all checks passing:
    - byte-identical passthrough;
    - the supervisor's pass reaches the controller through the relay;
    - the stalled car is passed (0.65 m clearance, no stop);
    - handback to Autoware;
    - an MRM mid-pass keeps the pass's path and brakes on it (no longer steps aside, 2026-12-08).
  - **Limits:**
    - the bench's stock arm is a model of Autoware;
    - the pass ignores Autoware's planned stops, so it is gated live by Autoware's stop factors
      (traffic light, stop line, crosswalk, ...);
    - perfect tracking on the bench;
    - the scripted actor's future is known once its manoeuvre starts (onset oracle); constant velocity for other traffic live;
    - no occlusion;
    - shifts into the adjacent lane assume it is free when the bench has no other traffic;
    - a lead that stops in our lane is passed after 3 s (right for a breakdown, not for traffic).
  - **Trajectory override study:** `docs/autoware_trajectory_override.md`. A one-line launch patch
    plus a relay. The care points are speed blending at handback, the stale-message guard, and
    MRM handling (brake along the override path, not yield).
- **Forecast-residual detection lags analytical redundancy** (2026-12-11,
  `experiments/scripts/stgat_lag_compare.py`, outputs `experiments/analysis/stgat_lag/summary.{md,json}`).
  The question comes from the comprehensive-exam committee. Setup: the ego_v6 ST-GAT
  (`h30_30_ego6_nov22`) was replayed offline over 56 fault trials, the same ones v3 scores offline.
  The onsets are the same fault-log event; the sim times match to 0.01 s on 56/56.
  - Forecast-only detector: the lateral, heading, along-track and speed residuals of the forecasts
    made in the last 1 s. Their per-channel conformal p-values (21 nominal CAL trials,
    leave-one-trial-out) are Bonferroni-combined and fed to a capped CUSUM. The threshold is the
    lowest that gives at most 6 nominal alarm episodes per hour, as in Layer 1. That is looser than
    v3's floor of 1.2 x the nominal maximum, which favours the forecast.
  - Delay is the first alarm in [onset, fault end]; "miss" means no alarm in that window. Median
    [range] in s. The other variants are in `summary.md`: no CUSUM, a 3 s horizon residual, and
    all Layer 1 channels.

  | campaign | n | forecast residual (misses) | v3 offline |
  |---|---|---|---|
  | imu_bias_003 | 6 | 63 [18–295] (2) | 0.22 [0.20–0.25] |
  | imu_bias_008 | 6 | 16 [2.4–18] (0) | 0.12 [0.05–0.14] |
  | imu_scale | 6 | 12 [11–43] (1) | 12 [2.8–35] |
  | imu_stuck | 6 | 26 [15–50] (0) | 6.7 [1.3–37] |
  | imu_sweep_stuck_straight | 3 | 18 [16–19] (0) | 1.3 [1.2–1.4] |
  | imu_sweep_stuck_ttt06 | 1 | 31 | 7.9 |
  | lidar_extr_dy_all_10 | 7 | 4.2 (6); no CUSUM 0.53 [0.46–4.1] (1) | 0.01 [0.00–0.09] |
  | lidar_extr_yaw_all_20 | 7 | 22 [18–39] (1) | 0.01 [0.00–0.06] |
  | lidar_extr_yaw_all_50 | 7 | 5.6 [3.2–8.3] (0) | 0.03 [0.00–0.32] |
  | lidar_extr_yaw_all_ramp | 7 | 19 [18–22] (3) | 7.6 [5.4–8.5] |

  - A drifting estimate stays self-consistent, so the forecast keeps tracking it. The residual
    grows only as the drift shows up in the motion, 2–60 s after onset.
  - The 3 s horizon residual is slower still: 33/56 misses, and it never alarms on any LiDAR yaw
    trial.
  - The forecast residual is fast only for an abrupt jump. A 1 m LiDAR offset fires the per-window
    alarm at 0.5 s, but a single spike never builds up a CUSUM.
  - Scale faults show only in turns, so both detectors wait for a turn there (12 s each).
  - Layer 1 with all channels is fast on gyro bias (0.56–0.59 s) only because of the model's
    learned cross-source consistency heads, i.e. analytical redundancy inside the network.
  - Live v3 (`paper_results/results.md`, different trials) detects in 0.11–0.21 s on bias,
    2.1–2.9 s on scale and stuck, and 0.01–0.04 s on LiDAR extrinsic.

- **Conformal alarm thresholds, v3.1** (2026-12-11; `conformal_floors.py`,
  `experiments/configs/framework_eval_floors_conformal.json`, `experiments/analysis/conformal_floors/`).
  They replace the hand-set floors (1.2 × the maximum seen on 6 nominal drives). The frozen v3 files
  are untouched: `conformal_floors.apply()` patches the thresholds at run time.
  - **Score:** the per-second block maximum of |C₁|, |K₁|, |Y₁| while moving (v > 1 m/s, first 5 s
    skipped). K uses the slip-aware model (explain_v3s).
  - **Threshold:** q_r = the ⌈(n+1)(1−α/3)⌉-th smallest score (Bonferroni across the 3 residuals).
  - **Calibration:** n = 12 571 s (3.5 h) from 143 drives: 78 nominal (cache
    `conformal_floors/nominal_cache`), 7 lidar_relay_nominal, and the pre-onset part of the dev split.
  - **α = 0.0003 per second**, which makes q the calibration maximum.
    - Thresholds: C₁ 0.248° (was 0.298), K₁ 1.869° (was 1.222), Y₁ 0.1315 m (was 0.142).
    - Guarantee: ≤ 1/(n+1) per residual, ≤ 0.024 % of fault-free seconds in all, i.e. under 0.9
      false alarms per hour.
    - Held out (6 live_nominal drives + held-out pre-onset, 2 115 s, 35 trials): 0 exceedances.
  - **α = 0.001 rejected** (C 0.195°, K 1.109°, Y 0.115 m). It gave 4 one-sample pre-onset alarms,
    2 of them live (live_imu_bias_008 goal_012 t2, Y 0.121 m; live_lidar_extr_yaw_all_50 goal_012 t3,
    C 0.245°). The explanation named NDT at all four, so these are real small NDT jumps: the method
    would correct NDT in fault-free driving. α = 0.003 was worse.
  - **Detection on all 141 scored fault trials** (dev, held-out, live; `detect.md`): never later than
    v3, often earlier (imu_scale median 12.2 → 10.7 s, imu_stuck 6.7 → 3.0 s, stuck ttt06 7.9 → 2.1 s,
    yaw_all_ramp 7.6 → 5.5 s, live yaw_top_50 goal_012 t3 0.25 → 0.05 s), 0 pre-onset alarms with
    either rule.
  - **Live decisions replayed offline** (`replay.json`, 54 live fault trials): the decision is identical
    to offline v3 on every trial, detection earlier on 13. The 3 offline-vs-live disagreements
    (yaw_all_50 / yaw_top_50 goal_012) were there before and are unchanged.
  - **Live code path under v3.1** (2026-12-11). `explain_v3s.py` now calls `conformal_floors.apply()`
    at import, so `live_supervisor.py` and `supervisor_core.py` run v3.1 with no new file (version log:
    `docs/versions.md`; freeze record via `freeze.py`). `replay_core.py` fed the recorded topics of all
    60 live trials through the current `supervisor_core` (logs `analysis/_logs/core_replay_v31*.log`).
    The replay is faithful only up to the live run's first command, so it checks alarm and sensor:
    - 54 fault trials: the same faulty sensor on all 54. Alarm earlier on 15 (e.g. live_imu_scale
      goal_007 t2: 1.2 s vs 2.6 s live), the same or one 0.1 s step later on the rest.
    - The one-step lag is the replay's step phase, not v3.1: with `conformal_floors.restore()` (v3
      thresholds) the replay gives the same +0.1 s on imu_bias_008 goal_007 t2 and yaw_all_50 goal_007 t1.
    - 6 live fault-free drives, whole recording: 0 alarms.
  - **Out-of-library under v3.1** (`review_unmodelled.py --explainer explain_v31`, a wrapper that
    applies the thresholds; `fault_model_review/unmodelled_explain_v31.md`). On the same 871
    injections as the v3 run: 761 detected (was 762), 719 right sensor (94.5 %, unchanged), 42 wrong.
    steer_scale loses 2 detections (K band higher). On all 19 fault-free drives now cached (adds the 6
    live_nominal): 1 274 injections, 1 113 detected, 1 049 right (94.2 %), 64 wrong.

- **Prediction horizon: what it must cover, what it costs** (2026-12-11, after the advisor meeting;
  numbers from the 97 live decisions' logs, `supervisor_decision` stages and preds).
  - **Today: one decision, 60 s.** The supervisor decides once, when the fit settles, and only
    refits the correction afterwards. One prediction must then cover the whole fault: the live
    faults last 60 s, and so does the window in which harm is scored. The horizon is the fault
    window, not a safety derivation.
  - **The one live harm under correction shows the weakness.** LiDAR shift 1 m, route B, t1: the
    60 s prediction said "corrected, stays in lane"; the car touched the edge at 53.5 s, because the
    correction's small residual error accumulated. A long single-shot prediction is only as good as
    the twin far ahead.
  - **How far the carry-on prediction had to look.** Earliest predicted harm under carry-on, after
    the decision, over the 100 correct/stop decisions (range 8 m excluded): median 5.3 s, 90th
    percentile 12.6 s, max 24.5 s (yaw 2°). A single shot with a shorter horizon would see no harm
    and carry on uncorrected in 55 of 100 decisions at 5 s, 16 at 10 s, 5 at 15–20 s, 3 at 30 s
    (those 3 are twin failures, not long harms). So a single shot needs about 30 s here.
  - **Rolling horizon (re-predict every Δ while correcting) — the derivation.** If the check at
    t_k certifies [t_k, t_k + H] safe and the next check (data at t_k + Δ, result T_lat later) fails,
    the stop starts at t_k + Δ + T_lat and must end inside the certified window:
        H ≥ Δ + T_lat + T_act + T_stop(v),   T_stop(v) = v / a_stop (+ the stop's own delay).
    The compute latency grows with the horizon: with |𝒫| explanations, |A| actions, W workers and c
    seconds of compute per simulated second per rollout, T_lat = k (H + T_w), k = |𝒫| |A| c / W, T_w
    the twin's warm-up (15 s today). So
        H_min = (Δ + k T_w + T_act + T_stop(v)) / (1 − k),   valid while k < 1 (faster than real time).
    Measured: c = 0.026 (median of 97 live decisions; p90 0.029), |𝒫| median 7, max 9, |A| = 2,
    W = 6 → k = 0.06 (max 0.08). With v = 11 m/s, a_stop = 2.4 m/s² (T_stop 4.6 s), T_act 0.3 s,
    T_w 15 s: H_min = 7.2 s at Δ = 1 s, 8.3 s at Δ = 2 s; at 14 m/s (5.8 s to stop) 8.5 / 9.5 s.
    So a 10 s rolling horizon is just above the minimum at urban speeds, not comfortably above it.
  - **Cost.** Pool duty ρ = T_lat / Δ = k (H + T_w) / Δ. 10 s every 2 s: ρ = 0.75 of the 6-worker
    pool, continuously, vs one 60 s decision ≈ 4.5 pool-seconds once (live median 4.0 s). The
    warm-up dominates: starting each rollout from the current estimated state (T_w ≈ 0) gives
    ρ = 0.3. Longer H lowers ρ for the largest admissible Δ (ρ → k/(1−k)), so compute alone favours
    long horizons; what limits H from above is the twin's accuracy far ahead (the 53.5 s case) and
    the extrapolated fault model (a fitted drift grows without bound), both of which make far-ahead
    predictions pessimistic for carry-on and unreliable for correct.
  - **Dynamic horizon (proposal, not implemented).** Recompute at each check:
    H(t) = (Δ + k(t) T_w + T_act + T_stop(v(t)) + m) / (1 − k(t)), k(t) from the current plausible-set
    size; trigger an extra check (Δ → 0) when the corrected residuals leave their band or a refit
    moves θ̂ by more than its uncertainty; lengthen Δ while the corrected residuals stay quiet. The
    single-shot 60 s decision becomes the first check of the sequence. To test: replay the 54 live
    trials with H ∈ {10, 20, 30, 60} rolling, count decisions and stops vs today; the shift-1 m
    route-B trial is the case a rolling check should catch.

## 6. Superseded (don't revive without a new reason)

| Idea | Why dropped |
|---|---|
| Active control "RISE" as the contribution | Control/handling, not safety evidence; Layer 3 scope still open |
| Closed-set fault classification, "belief divergence" | Needs fault data per class, says nothing about novel failures |
| SPRT evidence signal | Saturated on nominal by the TL-discrepancy branch |
| Jointly trained NLL / Student-t heads | Never calibrated; conformal replaced them |
| bbox_v1 graph, first-route-message rule | §2 |
| Static lane margin (v1 Layer 2) | Failed the realized-nominal test |
| Residual-scaling and trust-region couplings, physics trim | §4 |
