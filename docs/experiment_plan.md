# Experiment plan

As of 2026-11-26. It follows Kalpit's next-steps doc ("Thesis Next Steps –
Residual Envelope Framework", Google Drive) and his decisions of 2026-11-26.
The headline claim is in `architecture.md` ("The question"). Everything here
exists to test it.

## Validation gates (in order; closed loop waits for all of them)

1. **Forecast ablation.** Does the learned predictor earn its place in the
   consequence estimate? Swap the ST-GAT forecast for Autoware's planned
   trajectory and for constant-velocity / constant-turn-rate extrapolation.
   Everything else stays fixed (`layer2_forecast_ablation.py`). If a simple
   forecast does as well, the claim changes before anything else is
   collected.
2. **Baselines from the vehicle's own uncertainty**, at the same 1% nominal
   false-alarm rate (`layer2_uncertainty_baselines.py`, existing data):
   - EKF NIS / χ² on the pose innovation
   - EKF covariance ellipse
   - Autoware's localization diagnostics as shipped
   - MRM state
   - an envelope sized by the EKF covariance
   - NEES of the true error against that covariance ("confident but
     drifting")
   - the dead-reckoning baseline
   - Layer 1 alone
3. **Severity sweep** (the money plot, below).
4. **LiDAR faults** (below): first an offline peek, then a live campaign.
5. Then the closed-loop comparison (Autoware / +L1 / +L2 / +L3 correction,
   `presentation/STORY.md`). Not dropped, out of scope until 1–4 pass.

## Scoring every trial on three tiers (fixes "harmless vs unobservable")

A fault that is injected but has no effect on the vehicle in that situation
is not a miss. Counting it as one makes every table confusing. Each window
gets labels from AWSIM truth, not from the injection log:

| Tier | Definition | Who should fire |
|---|---|---|
| injected | fault active (`fault_log.jsonl`) | nobody, by itself |
| manifested | true belief error outside its nominal p99 band (heading, lateral), from AWSIM truth | detectors (Layer 1, NIS, Autoware monitors) |
| consequential | true violation within the horizon (road departure, object overlap) | the consequence alarm, with lead time |

- Detection is scored against "manifested", the consequence alarm against
  "consequential".
- "Manifested but not consequential" is the harmless-fault result: detectors
  fire, the consequence alarm stays quiet.
- "Injected but not manifested" is reported as its own count and excluded
  from both rates.
- The nominal p99 bands already exist (`ndt_filter_check.py`: 0.07° /
  0.06 m for the estimate). For the raw error they need one pass over the
  nominal set.

## Fault designs that produce each tier on purpose

Same fault, same route, same magnitude; only the situation changes. Each
pair isolates the claim "the same anomaly can be harmless or dangerous".

| Design | Harmless arm | Dangerous arm | Why it works |
|---|---|---|---|
| Gyro scale, onset placement | scale applied on a straight (yaw rate ≈ 0 → unmanifested by physics) | same scale applied through a turn | the effect is proportional to the true yaw rate |
| Gyro stuck-at, onset vs next turn | stuck on a long straight, released before the turn | stuck 3–6 s before a turn | stuck ≈ 0 is harmless until the road curves |
| Fixed gyro bias, dose | low bias: NDT keeps correcting, error bounded below the lock limit | high bias: heading passes the lock limit (~5°) | the sweep crosses the regime boundary |
| Pulse and recovery | 5–10 s fault, then off: error manifests, then is corrected | — | the alarm must rise *and clear* (release behaviour) |

Onsets are gated by **time to the next turn** (e.g. 3 / 6 / 12 s, and "none
within 20 s"), from `turn_zones.json`. Geometry becomes a continuous
covariate, which removes the need for a "tight turn" cell (decided
2026-11-26: too niche).

## Routes

- Use routes with ordinary intersection turns and long straights, not
  special geometry.
- Add 2–3 goals beyond 007 / 012, chosen from the 26 by count of ordinary
  turns and straight length. Keep them out of training (calibration split, as
  007 / 012 / 026 are now), so the test routes stay unseen by the model.
- goal_026 stays out of the IMU campaigns until its failures are
  root-caused.

## Severity sweep (the money plot)

- **Fixed bias** (decided 2026-11-26), one onset per trial, on for a fixed
  period (e.g. 30 s) then off: gyro bias 0.01, 0.02, 0.03, 0.05, 0.08,
  0.12 rad/s.
- **Scale**: × 1.1, 1.3, 1.5, 1.8, 2.2 through turns, plus one straight-only
  arm.
- **Stuck**: no magnitude, so the sweep variable is onset time-to-turn.
- **Slow drift**: bias ramping from 0 to 0.05 rad/s over 60 s, one row,
  cheap to add.
- **Trials**: 3 per cell per goal, about 90–120 trials. Kalpit collects; the
  campaign entries go in `campaigns.yaml` after the gates above.
- **Plot**: x = magnitude. Curves are the share of trials that manifested,
  were detected (each detector), got the consequence alarm, and had a real
  violation, with lead-time bands where violations occur.
- **Message**: detection follows magnitude, while the consequence alarm
  follows the violations. Lead time is the time budget for an action, which
  is what the current detectors cannot give.
- **Also report** the minimum fault that manifests and the minimum that
  becomes consequential, per fault type and route.

## LiDAR faults

- **Offline peek** (`lidar_fault_offline.py` + `lidar_fault_replay.sh`,
  built 2026-11-26).
  - Faults are injected into the three raw per-sensor clouds (top / left /
    right, recorded on every 2026-11-21/22 nominal trial):
    - dropout
    - decimation
    - range cut
    - sector occlusion
    - range noise
    - extrinsic offset
    - time delay
    - ramps for slow drift
  - Replayed through Autoware's own sensing + localization (logging
    simulator; Kalpit runs it).
  - It shows what localization would have believed, and so it tells us which
    fault models and magnitudes matter. There is **no real consequence**:
    the car drove nominally. It is used only to choose the live campaign.
- **Scope**: localization only. Perception is kept as recorded (object
  detection is LiDAR-only). Perception faults come in only once a safe set
  and labeller for them can be built and tested reliably (decided
  2026-11-26).
- **Method extension needed first**: a LiDAR fault corrupts the reference
  itself.
  - Primary check: the reference's own motion vs the rate sensors, i.e. the
    step gap with the roles swapped.
  - Redundant references: one NDT per raw sensor (three extra
    `ndt_scan_matcher` instances on replay, launch-only). A miscalibrated or
    degraded sensor then disagrees with the other two.
  - Common-mode limit: all three share the map and the environment.
- **Live campaign**: the fault models and magnitudes the peek shows to
  matter, injected on the raw clouds in AWSIM (needs an injector relay,
  like the IMU one).

## Generality: faults by role, not by sensor

The formulation is defined by roles: forecast, rate sensor, reference,
reference health, safe set. Generality is shown by a fault in each role, not
by more sensor types:

| Role faulted | Fault | Status |
|---|---|---|
| rate sensor feeding the estimator | IMU bias / scale / stuck | done (24 trials), sweep next |
| the reference | LiDAR offset / degradation / dropout | offline peek built |
| the "independent" sensor the gaps rely on | wheel-speed scale on `/vehicle/status/velocity_status` (needs an injector relay) | proposed |
| reference and rate sensor together | IMU bias during a LiDAR degradation (dead-reckoning regime) | proposed |
| a source with no redundancy | traffic-light state | done: flagged, unsized (the stated limit) |

## Open decisions (Kalpit / advisor)

- Which extra goals: candidates once the gate results are in.
- `tl_false_green` and the red-light safe set: still parked.
- AWSIM rebuild for traffic density, and the Arm B batch: still parked.

## Standing checklist for any new data

1. `analyse_experiments.py --campaign X`
2. `analyze_mrm_diagnostics.py --batch`
3. `plot_routes.py`
4. For fault campaigns, also `compare_fault_vs_nominal.py` and
   `verify_{imu,tl}_zone_arming.py`.
5. Delete leftover trial directories that `./collect.sh --status` lists
   (crashed mid-trial).
6. Regenerate `turn_zones.json` / `tl_zones.json` when the goals change.
