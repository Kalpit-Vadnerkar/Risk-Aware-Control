# Experiment plan

As of 2026-11-26. It follows Kalpit's next-steps doc ("Thesis Next Steps –
Residual Envelope Framework", Google Drive) and his decisions of 2026-11-26.
The headline claim is in `architecture.md` ("The question"). Everything here
exists to test it.

## Live queue from 2026-12-09 (priority order)

Decided 2026-12-08: finish the PHM 2027 paper first ("Knowing a Fault Exists versus Knowing It
Needs Action"; full paper due 18 Apr 2027) on live AWSIM results, then decide the next paper. The
working extension of the title: *whether a fault needs action depends on the scene*. Hours assume
~5.5 min of AWSIM per trial.

| # | Block | Launch | Campaigns (trials) | Hours | Ready? | Serves |
|---|---|---|---|---|---|---|
| 1 | Preflights | stock | `live_preflight.py --ros --expect shadow`; `risk_preflight.py --ros --expect stock` | 0.1 | yes (offline: 8/8, 4/4 pass) | all |
| 2 | v3 phase 0, shadow. Go/no-go: no alarm on fault-free drives, decisions match an offline run of the same bags, rollout time under AWSIM load, no `supervisor_error` | stock | `live_shadow_nominal` (4), `live_shadow_imu_bias_008` (2) | 0.6 | yes | PHM |
| 3 | Hazard pilot | stock | `hazard_pilot.py`, `s2_pilot_stalled`, `s2_pilot_lead_brake` | 0.4 | yes | dissertation |
| 4 | v3 phase 1, IMU, active (incl. the harmless arm) | `--supervisor --lidar-relay` | `live_nominal`, `live_imu_bias_008`, `live_imu_scale`, `live_imu_stuck`, `live_imu_bias_003` (6 each) | 2.7 | yes | PHM |
| 5 | v3 phase 1, LiDAR mount faults, NDT corrected on the point clouds (the method). First trial: check `lidar_correction` events in the trial log and `verify_lidar_fault_delivery.py` | `--supervisor --lidar-relay` | `live_lidar_extr_yaw_all_50`, `live_lidar_extr_dy_all_10`, `live_lidar_extr_yaw_all_20`, `live_lidar_dropout_all_20` (6 each) | 2.2 | yes (cloud correction ROS-tested without AWSIM) | PHM |
| 6 | Freeze v3, then the held-out sweep in shadow on stock Autoware (consequences real) | stock | `freeze.py freeze --version v3.1` (after commit); 16 `live_shadow_sweep_*` (4 each) | 5.8 | yes | PHM |
| 7 | Risk loop: control arms, relay passthrough, active | stock, then `--traj-relay` | `s2_h*` controls; `rs_shadow_nominal`; `rs_nominal`, `rs_h*` (runbook `risk_loop_live_plan.md`) | ~11 | yes; defaults 0.2 s / 0 m since 2026-12-08 (Pareto front) | dissertation |
| 8 | Frame physics, fault x hazard, both supervisors in shadow, cv scene: {stalled o12, pedestrian} x {none, gyro 0.03, gyro 0.08, dy 0.3, dy 1.0, yaw 5 deg} x 2 | stock + `--lidar-relay` | to be defined | 2.2 | **no**: needs an onset gate keyed to the hazard spot and fault+scenario campaigns | decision gate for the join |
| 9 | Phase 2, shapes outside v2's library | `--supervisor --lidar-relay` | `live_imu_sweep_drift`, `live_lidar_extr_yaw_all_ramp`, `live_imu_sweep_pulse`, `live_h2_bias005_curve` | 2.2 | yes | PHM (optional), dissertation |
| 10 | Targeted fault x hazard arms (only if block 8 shows a decision-changing error > 0.3 m): 3 cells x {stock, v3 alone, loop alone, v3 then loop, v3 then loop with cloud correction, joint} x 4 | mixed | to be defined | 6.5 | **no** (join not built) | big paper |

Not ready, deferred: steering-report fault injector; same-session stock controls (existing control
campaigns are complete, so this needs copies under new names); multiple simultaneous faults;
learned scene predictor (not enough data: `findings.md`); AWSIM density rebuild.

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

## Runs still owed (2026-12-10, after live phase 1)

The paper's picture is built now from the 54 live fault trials + offline replays; these runs
validate what the replays fill in. Live campaigns: 3 trials per goal (goal_007, goal_012).

| run | why | stands in for it now |
|---|---|---|
| live_lidar_dropout_all_20 (6) | never collected (disk) | offline v3 on its 1 stock trial |
| stock lidar_dropout_all_20 (+5), lidar_extr_yaw_top_50 (+4), lidar_range_all_08 (+5) | control arms with 1-2 trials: "harmful without a response" rests on 1-2 recordings | those 1-2 recordings |
| live_lidar_range_all_08 (6, re-run) | supervisor saw a total NDT outage only when NDT returned (alarm 60 s late, fixed 2026-12-10 in supervisor_core `_open_ndt_gap`) | offline replay through the fixed core (decision at detection); live outcome = the uncorrected drive |
| live_lidar_extr_dy_all_10 goal_007 (stop trials, 2) | ended by the runner's MRM counter bug before the release | logs up to the stop; the re-runs corrected |
| stop vs correct on yaw_top_50 / dy_all_10 | 4 live stops on fitted models; was stop needed over correct? | twin's corrected rollout vs the stock recording |
| live_lidar_extr_yaw_top_50 goal_007 (3, re-run) | 3/3 harmful live: NDT-lost outcome then the 10 s re-arm (fixed 2026-12-10, re-arm 2 s after NDT returns); 2 of them ended in stops | replay through the fixed core: correct (not stop) at 4.2-4.8 s, before the live departure |
| "false stop" backlog (decided 2026-12-11) | the live stops traced to logic bugs (yaw_top_50 late re-arm) are set aside as bugs, not results; re-run in the lab to back the claim. range_all_08 stops are the rule, not a bug (NDT silent, nothing to verify a correction against): keep them as a stated cost | replays above |
| range_all_08 goal_012 t2 bag | fails compression verification twice (copy has fewer messages): check readability | - |
| live out-of-library faults (backlog, 2026-12-11) | the 94 % right-sensor result on 13 unmodelled shapes is offline, open loop (`findings.md` §5, v3.1). A live campaign of 2-3 shapes (gyro drift, NDT heading drift, steering offset) would validate it | offline injection |

**Notes for the write-up (2026-12-11):**
- **range_all_08 runs.** A case where the method fails is worth keeping as a stated limitation. It can
  also be a finding about localization today: when NDT goes silent there is nothing to check a
  correction against, so the supervisor can only stop. That is a gap in current localization methods,
  not only in ours.
- **"What if an immediate stop was right?"** The stack's own emergency functions (AEB, obstacle stop)
  stay on and are never overridden. The supervisor handles the case they don't cover: a faulty belief
  steering the car off the road with nothing in the way. Deck backup slide, 2026-12-11.
- **Lateral shift with unchanged heading.** Y catches a step at once (1 m and 0.3 m LiDAR shifts detected
  in 0.01 s). A slow lateral drift below about q_Y per second (0.13 m/s) builds up in Y but the 1 s
  statistic misses it. An along-track shift is also weak (Y can't see it). Option: add a longer-window Y
  statistic, calibrated the same conformal way.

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
