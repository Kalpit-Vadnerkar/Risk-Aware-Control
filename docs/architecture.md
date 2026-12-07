# Pipeline architecture

## Current architecture (2026-12-07): risk to response

Shareable page with the diagram, bench results and films:
https://claude.ai/artifact/PthVcao94m9MV3o8zdsEKx. Measured results: `docs/findings.md` §5 (risk
loop). Live runbook: `docs/risk_loop_live_plan.md`. Everything below the line is the 2026-11-23
layered design, kept as history; its fault-to-response chain survives as the sensor-fault part of
the loop.

**Claim.** Every 0.5 s, predict the next 8 s of the car and the road users around it. When following
Autoware's own plan is predicted unsafe, or Autoware is blocked behind a stationary obstacle, hand
its controller the least disruptive safe edit of Autoware's trajectory. Autoware stays the planner.

| Stage | What | Code |
|---|---|---|
| Inputs | Autoware's validated trajectory; ego estimate and sensors; perceived road users (positions only); drivable area; Autoware's stop factors | `risk_supervisor.py` |
| State | Sensor-fault hypotheses: v3 per-sensor error models (`explain_v3.py`, `supervisor_core.py`). Scene prediction: road users' futures, external to Autoware. Now ground truth on the bench; the scripted actor's oracle plus constant velocity live; a learned predictor later, its delay emulated | `hazard_director.py` `/rac/hazard/future` |
| Predict | One future per candidate edit, built from Autoware's plan and started from the car's current offset and lateral rate, with latency, acceleration limits and a terminal can-still-stop tail. Under a sensor fault, the twin acting on the belief (`twin_v3.py`) | `risk_loop.ego_futures` |
| Risk | Smallest footprint gap to every road user over the horizon (≥ 0.3 m safe); inside the drivable area; road edge for sensor faults | `risk_loop.evaluate` |
| Choose | Cheapest safe response: follow → speed caps → lane-keeping shifts (≤ 1.5 m/s²) → stop → swerves (≤ 4 m/s²) → gate emergency stop; keep-going pass when blocked | `risk_loop.Loop` |
| Act | Trajectory relay between Autoware's planning validator and its controller: byte-identical passthrough while safe, the edit while overriding, speed-blended handback, steps aside for MRM. One launch switch (README modification 12) | `trajectory_relay.py`, `risk_traj.py` |

**Choice rules:**
- Override only when it helps.
- Let Autoware react first: defer while an equally cheap edit stays safe next cycle, with 0.25 m to
  spare.
- Proportionality: a marginal conflict with a vehicle alongside in a parallel lane justifies only
  mild responses.
- Commit to a manoeuvre while it stays safe; never drop to an unsafe plan mid-manoeuvre.
- Hand back once Autoware's plan is safe.

**Status:**
- Offline: bench and fault-free replay, results in findings.
- Live chain: built and tested on ROS without AWSIM.
- AWSIM runs: next.

---

# Earlier layered design (2026-11-23, history)

Shareable version with diagram:
https://claude.ai/code/artifact/1cc568ab-f9b5-4945-afe4-9cf1c9f55a65. What is measured so far lives
in `docs/findings.md`; what to collect next in `docs/experiment_plan.md`.

## The question

**Headline claim.** Faults can largely be detected today, and small ones are
often absorbed by the stack. What no current monitor provides is the
*consequence* of a detected fault: whether, and how soon, it will make the
vehicle's true motion unsafe. Without that, choosing an action for a
detected fault is guesswork. The monitor's output is that consequence: a
calibrated P(violation) over the next 3 s, with lead time, at a fixed
nominal false-alarm rate. Estimating the belief error is an input to it, not
the result. "Anomaly ≠ consequence" is the claim the results must show:
detectors fire on every manifested fault, the consequence alarm only on the
ones that become unsafe.

Not "which fault is this", but: how far off-nominal is the vehicle right
now, and what does that imply about whether this behavior is unsafe? Every
anomaly is described by three quantities, and all three change the safety
envelope:

| Quantity | Question | Source |
|---|---|---|
| When | Since when can the state / forecast not be trusted? | Behavioral residuals of the learned predictor (any channel) |
| How much | How large is the error (heading, position, speed)? | Cross-source consistency residuals, physical units |
| Which way | Which direction is the true state off? | Sign of the same consistency residuals |

Behavioral residuals compare a forecast with one, possibly corrupted,
source: they show something is abnormal, not by how much (measured:
`findings.md` §3.4). Size and direction need two independent measurements of
the same quantity.

## Background: how Autoware localizes (what the approach rides on)

Condensed four-stage view of the current framework (compare, explain, predict
with the twin, respond), with five plotted trials:
https://claude.ai/artifact/VytzfgMUAm9A6yDRhK6Raj

- **NDT scan matching** (`ndt_scan_matcher`, 10 Hz): aligns each LiDAR scan to
  the prebuilt point-cloud map, starting from the EKF's current pose, and
  outputs an absolute pose (x, y, yaw) with a fixed covariance. It publishes only
  if the match converges (NVTL > 2.3 within 30 iterations); otherwise it is
  silent. Lock fails for heading guesses more than about 6–7° off (fitted lock
  curve: 95 % at 5.5°, 44 % at 7°). A LiDAR extrinsic error shifts the matched
  pose by the same offset and NDT still reports full confidence.
- **EKF** (`ekf_localizer`, 50 Hz): state x, y, yaw, yaw-bias (a heading
  offset, not a rate bias), vx, wz. Predicts with wheel speed and the gyro (via
  `gyro_odometer`) and corrects with NDT poses. The Mahalanobis gate is 49.5, so a
  steady pose offset passes. The yaw-bias state slowly absorbs a constant
  heading-versus-travel disagreement. With no NDT pose it dead-reckons, giving a
  WARN after 1 s and an ERROR after 2 s of no update.
- **How a fault reaches the road:** planning and the MPC lateral controller see
  only the EKF output (the belief) and steer the believed pose onto the path, so
  the true car is off by the belief error.
  - A gyro fault bends the belief between NDT corrections.
  - A frozen gyro outruns NDT: once past about 6°, NDT stops matching and the car
    spins out.
  - A LiDAR offset corrupts NDT itself, and the EKF follows it.
- **The framework** treats the gyro integral and the NDT heading change as two
  independent witnesses of the same quantity (stage 1). It explains their
  disagreement with a fault model (stage 2). It replays this EKF–NDT–MPC loop
  in the twin (`predict_imu_sweep.simulate`) to get the true path (stages 3–4).

## Layer 1 — multi-source predictor and calibrated scores

One ST-GAT, trained on nominal driving only, predicts 3 s at 10 Hz from the
last 3 s (`st_gat/`, schema selected by `STGAT_GRAPH_FRAME`, see CLAUDE.md).

- Inputs: ego history in the ego's own frame; map graph centred on the
  current position (150 m, past-only), metres + lane direction; route ahead
  (20 points, 3 m apart); tracked objects; perceived traffic-light state;
  redundant ego-state sources (ego_v4: vehicle-reported yaw rate and wheel
  speed, EKF gate Mahalanobis, LiDAR-to-map match probability).
- Outputs: behavior heads (position, velocity, steering, acceleration,
  traffic-light channels) + consistency heads (ego_v6: EKF − vehicle yaw rate,
  EKF − wheel speed; pose yaw rate − vehicle yaw rate; pose along-track and
  lateral speed − vehicle speed, in the estimate's heading frame).
- Scores: every head's residual is a conformal nonconformity score,
  calibrated per horizon step, leave-one-trial-out on nominal trials. With 30
  overlapping forecasts in flight, every instant has ~435 observed (lag, step)
  residual points.
  - When: onset statistic over all channels' recent points.
  - How much / which way: the consistency heads' calibrated, signed residuals.

## Layer 2 — consequence

**2a, nominal envelope.** K = 200 whole-trajectory counterfactuals: forecast
+ one recorded error trajectory each (rotated into the current heading), drawn
only from similar calibration windows (embedding k-NN, or Mondrian zone
group). Tightened by a lane-keeping prior — valid only while the state is
trusted (planned; removes the nominal open-loop tail). No physics trim: it
judges counterfactuals against the measured state, which a fault corrupts.

**2b, evidence-driven uncertainty.** The pose error δ = (ψ, x, y) is
estimated by a filter (equations in the next section): predicted from the
per-step consistency gaps, updated with estimate − NDT pose while NDT holds
lock. Each counterfactual is then moved to a sampled true path: shifted by
(x, y) while NDT holds the position, rotated step by step by ψ(τ) once the
heading error is large enough to break lock. Mean = which way, spread = how
much (calibrated band), start = when. An
unmitigated fault drives P(violation) up continuously; slowing down halts the
position growth, so mitigation shows as P levelling off. While distrusted the
2a tightening is relaxed. No redundant source (e.g. traffic-light state):
Layer 1 still gives when, the envelope cannot be sized — a flagged, unsized
anomaly, stated as a limit.

**2c, safe sets.** P(violation) = share of counterfactuals that violate, per
type. Acceptance test for every safe set: realized nominal futures must
(almost) never violate.

| Type | Safe set | Status |
|---|---|---|
| Road departure | Footprint (half-width 0.948 m) inside union of road lanelets (signed distance field) | Built |
| Object conflict | No overlap with tracked objects' constant-velocity footprints | Built |
| Red-light running | Do not cross the governing stop line while the true light is red | Planned |
| Speed | Below lanelet limit + margin | Planned |

Alarm thresholds: per variant, firing on 1% of nominal windows (matched
false-alarm rate). Lead time: onset of the alarm episode still active at the
real violation (gaps ≤ 1 s merged).

## Problem formulation (general, sensor-independent)

The monitor is general. Nothing in this section assumes an IMU, a LiDAR, or
NDT. Those enter only in the ground-vehicle instance below.

**Belief and error.** The true state is x(t). The vehicle's estimator turns
its sensors into a belief x̂(t), and the vehicle plans and acts on x̂. The
belief error

```math
\delta(t) = \hat x(t) \ominus x(t)
```

is the difference on the state space (for a pose: expressed in the
estimate's own frame). A fault in any sensor the estimator uses shows up,
if at all, as δ ≠ 0.

**What counts as unsafe.** A safe set S_t holds the true motions that are
acceptable over the horizon H (road footprint, no overlap with objects; more
types plug in). The event to predict is

```math
V_t = \mathbf 1\big[\exists\, \tau \in (0, H]:\ x(t+\tau) \notin \mathcal S_t\big].
```

**The quantity the monitor reports.** I_t = everything observed up to t. The
monitor reports

```math
P_t = \Pr(V_t = 1 \mid I_t), \qquad
x(t+\tau) = \hat x(t+\tau) \ominus^{-1} \delta(t+\tau).
```

The true future is the believed future corrected by the error, so P_t splits
into two factors from two different sources:

```math
P_t = \iint \mathbf 1\big[\hat x_{t:t+H} \ominus^{-1} \delta_{t:t+H} \notin \mathcal S_t\big]\;
\underbrace{p(\hat x_{t:t+H} \mid I_t)}_{\text{(A) future of the belief: predictor}}\;
\underbrace{p(\delta_{t:t+H} \mid I_t)}_{\text{(B) error trajectory: evidence}}\; d\hat x\, d\delta
```

- (A) is what the vehicle will believe and do next: a learned forecast plus
  recorded forecast errors from similar scenes (2a).
- (B) is how wrong that belief is now and how the error will evolve (2b).

Neither factor alone gives P_t. Redundant sensors and a map reference give
(B) but say nothing about the future path. The predictor gives (A) but
cannot tell how wrong the belief is.

**Evidence, by what it observes.** Three kinds, from the weakest to the
strongest observation of δ:

| Kind | Definition | Observes | Gives |
|---|---|---|---|
| Behavioural residual | r(t) = y(t) − ŷ(t \| t−τ): an observed channel minus the predictor's forecast of it | that something is off-nominal, through one (possibly corrupted) source | when (onset) |
| Consistency gap | g(t) = ẋ̂(t) − m(t): a rate of the belief minus an independent sensor's measurement of the same rate | the error's rate, δ̇ | which way, how fast |
| Reference measurement | z(t) = h(δ(t)) + ε, valid while a health score q(t) ≥ q_min | the error itself | how much |

"Residual" always means the predictor's residual (Layer 1, when).
Comparisons between two sources are "gaps". Envelopes are never sized from
residuals alone (`findings.md` §3.4).

**Error dynamics: what the gaps integrate to.** Kinematics links the
belief's rates to the true rates, so the error obeys

```math
\dot\delta = f(\delta, g, u) + w, \qquad
\delta(t) = \delta(t_0) + \int_{t_0}^{t} f\big(\delta(s), g(s), u(s)\big)\, ds + \int_{t_0}^{t} w(s)\, ds
```

Here u is the vehicle's own input (speed) and w the independent sensor's
noise and bias. The last integral is why a gap-only estimate drifts. Its
spread after τ seconds is the nominal drift band b(τ), measured on nominal
trials and not assumed.

**Combining the evidence.** The error is estimated recursively as a
posterior. The gaps predict it; the reference, when healthy, corrects it:

```math
p(\delta_t \mid I_t) \;\propto\;
\underbrace{p(z_t \mid \delta_t)^{\mathbf 1[q_t \ge q_{\min}]}}_{\text{reference, gated on health}}
\int p(\delta_t \mid \delta_{t-\Delta}, g_t)\; p(\delta_{t-\Delta} \mid I_{t-\Delta})\; d\delta_{t-\Delta}
```

With Gaussian noise and linearised f this is a Kalman filter (process noise
from b(τ), measurement noise R from the reference's nominal error). If the
reference is lost, the posterior keeps integrating the gaps and its
covariance grows at the measured drift rate. That is the honest uncertainty
of dead reckoning.

**Projecting over the horizon.** For each counterfactual k, the error at
t + τ continues the same dynamics from a posterior draw. The true path
integrates the believed path's velocity corrected by the drawn error:

```math
\delta_k(t) \sim p(\delta_t \mid I_t), \qquad
\delta_k(t+\tau) = \delta_k(t) + \int_t^{t+\tau} f\big(\delta_k(s), \bar g_k, u(s)\big)\, ds, \qquad
x_k(t+\tau) = \hat x_k(t+\tau) \ominus^{-1} \delta_k(t+\tau)
```

where ḡ_k is a draw of the current gap (rate). The estimator's own
behaviour sets which part of δ reaches the true motion. While the vehicle's
estimator still fuses a healthy reference, it keeps re-anchoring the belief,
so the believed path is already right and only the current offset applies.
Once it loses the reference, the vehicle follows the believed path off by
the growing δ(τ). This regime switch ℓ is a property of the vehicle, so it
is measured, not tuned (for NDT: the lock limit, 5° of heading error).

**Estimate, alarm, lead time.** With K counterfactuals,

```math
\hat P_t = \frac{1}{K} \sum_{k=1}^{K} \mathbf 1\big[x_k(t : t+H) \notin \mathcal S_t\big], \qquad
\mathrm{se}(\hat P_t) \le \tfrac{1}{2\sqrt K} = 0.035 \;(K = 200),
```

```math
A_t = \mathbf 1[\hat P_t > c_\alpha], \qquad
c_\alpha = \text{the } (1-\alpha) \text{ quantile of } \hat P \text{ on nominal windows (leave-one-trial-out)}, \quad \alpha = 1\%,
```

```math
L = T_v - \inf\{\, t \le T_v : A \text{ on over } [t, T_v] \text{ with gaps} \le 1\,\mathrm s \,\}
```

T_v is the first true violation (AWSIM truth). A detection without a
violation is not a miss and not a hit: an alarm on a fault that never
becomes unsafe is a false alarm of the consequence monitor, however real the
fault is.

**What comes from where.**

| Quantity | Symbol | Source (general) | This instance |
|---|---|---|---|
| Future of the belief | p(x̂_{t:t+H} \| I_t) | learned predictor + scene-matched forecast errors | ST-GAT, embedding k-NN (2a) |
| When to distrust | onset D_t | predictor residuals, conformal p-values | Layer 1 |
| Error rate, direction | g, δ̇ | belief rates vs independent rate sensors | pose rates vs wheel speed, vehicle yaw rate |
| Error size | z | absolute reference with a health score | NDT pose, NVTL ≥ 2.79 |
| Regime ℓ | reference held / lost | the vehicle estimator's own behaviour | NDT lock limit 5° |
| Unsafe | S_t | map + tracked objects | road lanelets, object footprints |
| Threshold | c_α | nominal false-alarm rate | 1% of nominal windows |

**Limits of the general form.**
- Without a reference or a rate sensor for some state component, (B) has no
  information about that component. The anomaly is then flagged (when) but
  cannot be sized; that is stated, not hidden.
- If the reference is itself the faulted source, its health score must catch
  it. Otherwise z is confidently wrong, and the check must come from gaps
  between the reference's own motion and the rate sensors (the LiDAR-fault
  test in `experiment_plan.md`).

## Formal model: the ground-vehicle instance

Every mechanism that moves the envelope has to follow from the equations
below. A change that cannot be stated as one of them is a patch.

**Pose error.** True pose (p, θ); the vehicle's own estimate (p̂, θ̂). The
error, expressed in the estimate's heading frame R(θ̂):

```math
\psi = \hat\theta - \theta, \qquad
\begin{bmatrix} x \\ y \end{bmatrix} = R(\hat\theta)^\top (\hat p - p)
```

**Measurements.** The estimate's own rates (differenced pose: yaw rate
r̂, velocity (â, l̂) along and across its heading) and the vehicle's own
report (yaw rate r_v, wheel speed v; lateral speed v_l ≈ 0). The pose
estimate includes every LiDAR scan-match correction, so its rates do too.
Consistency gaps:

```math
g_\psi = \hat r - r_v, \qquad g_a = \hat a - v, \qquad g_l = \hat l - v_l
```

The filter takes them per step (one 0.1 s pose increment minus the report
averaged over that step), with the speed report moved from the centre of
mass to base_link (v_l += 1.18 m × r) and their nominal mean subtracted
(`pose_gaps.py`, `--gap-source step`, default since 2026-10-23). The ego_v6
consistency heads predict the same gaps over the horizon; their residuals
feed Layer 1 (WHEN), not the filter (`--gap-source head` = the old baseline).

**Error dynamics** (exact kinematics, no tuning; the true velocity is
(v, v_l) in the true heading frame, hence R(−ψ) in the estimate's frame):

```math
\dot\psi = g_\psi - b_\psi + n_\psi, \qquad
\dot x = g_a + v(1-\cos\psi) + \hat r\, y, \qquad
\dot y = g_l + v \sin\psi - \hat r\, x
```

b_ψ and n are the redundant sensor's bias and noise. Their effect on an
integral over τ seconds is what the nominal drift bands b(τ) measure; for
the step input at 3 s: heading 0.11°, lateral 0.08 m (head input: 1.09° /
0.17 m). The r̂·x, r̂·y terms come from the rotating frame (r̂ = the
estimate's own per-step yaw rate, midpoint step); they cut the lateral error
of a spinning heading estimate 4x (findings.md §4). Checked at the
derivative level against AWSIM truth: predicted vs true error rate ~0.01 m/s.

**Absolute reference (fix A, default since 2026-11-22).** NDT's LiDAR-to-map
pose is the one source that observes δ directly:

```math
z = (\hat\theta - \theta_{\text{NDT}},\; R(\hat\theta)^\top(\hat p - p_{\text{NDT}})) = \delta + \text{NDT's own error}
```

at the NDT scan time, causal on the window clock (`pose_gaps.ndt_meas_at`).
It is used only while NVTL ≥ its nominal minimum (2.79): every sample with
NDT error > 0.5° / 0.3 m is below it, and z follows δ (slope 1.00) until the
heading error reaches ~5–7°, where NDT loses lock and returns ≈ the EKF
prior. Measurement noise R_NDT = NDT's error variance on nominal calibration
trials (p99 0.08° / 0.06 m). Without the gate the update fails (77–133° left
on goal_012). `--reference pseudo` keeps the earlier update δ = 0 with noise
R0 / w(h), w graded on EKF gate distance and scan-match probability.

**One estimator for all three behaviours.** A filter on δ: predict with the
dynamics above (process noise Q from the drift bands), update with z:

```math
\hat\delta_{k+1}^- = \hat\delta_k + f(\hat\delta_k, g_k, v_k)\,\Delta t, \quad
P^-_{k+1} = F P_k F^\top + Q, \quad
K = P^- (P^- + R_{\text{NDT}})^{-1}, \quad
\hat\delta_{k+1} = \hat\delta_{k+1}^- + K\,(z_{k+1} - \hat\delta_{k+1}^-)
```

with no update while NVTL < its nominal minimum or no NDT pose arrived.
Implemented as `pose_error_filter` in `layer2_envelope.py`. It replaced three
hand-made mechanisms: heading integrated from onset, a 3 s sliding window for
position, and a binary release after 2 s of healthy LiDAR. Model-free, error
left in the fault window (heading / lateral RMS): ≤ 0.3° / ≤ 0.1 m on every
IMU trial except imu_stuck (0.1–0.3° / 0.5–1.0 m); δ = 0 update 0.7–3.5° /
0.04–1.15 m; Autoware 1.2–145° / 0.02–8.4 m. The envelope moves while Layer 1
distrusts the state or |δ̂| exceeds the nominal p99.9 of the estimate.

**Envelope and risk.** Counterfactual k at window t: forecast μ_t plus a
recorded error trajectory ε_k from the scene neighbours (2a), relative path
s_k(τ) = μ_t(τ) + ε_k(τ) − p̂_t with per-step increments Δs_k(τ). A draw of
the current error and its rate,

```math
(\Psi_k, x_k, y_k) \sim \mathcal N(\hat\delta_t, P_t), \quad
\dot\psi_k \sim \mathcal N(\bar g_\psi, \sigma_\psi^2), \quad
\psi_k(\tau) = \Psi_k + \dot\psi_k\,\tau
```

(rate = 0.5 s mean of the de-biased gaps; the along-track rate ȧ_k likewise
from g_a), moves it to a true path (hybrid projection, `evidence_bundle`):

```math
\tau_k(\tau) = \hat p_t - R(\hat\theta_t)\begin{bmatrix} x_k \\ y_k \end{bmatrix}
 + \sum_{s \le \tau} \Big( \mathbb 1[\ell_k(s)]\,\big(R(-\psi_k(s))\,\Delta s_k(s) - \dot a_k\,\Delta t\,u\big) + (1 - \mathbb 1[\ell_k(s)])\,\Delta s_k(s) \Big)
```

```math
\ell_k(s) = \text{lock lost at } t \;\lor\; \exists s' \le s:\ |\psi_k(s')| \ge 5^\circ,
\qquad P_t(\text{violation}) = \frac{1}{K}\sum_k \mathbf 1[\tau_k \notin \mathcal S_t]
```

u = the estimate's heading unit vector. While NDT holds lock, Autoware's EKF
keeps fusing its pose, so the path is right and only the current offset is
removed; once the predicted heading error passes 5° (every IMU-trial NDT
sample below 5° was locked; 5–6°: 95%, > 12°: 0%) the vehicle follows the
estimate's path along a heading off by ψ(τ). Model-free +3 s endpoint error
vs truth: stuck ~2 m, scale 0.2 m, bias 0.03–0.3 m (old rigid rotation of
the whole path: 5.2–5.9 / 0.8–1.1 / 0.4–1.0 m; `--projection rigid`). Known
limit: the rate is held constant over 3 s, so the spread over-rotates when a
scale fault's error stops growing at the end of a turn.

**Invariants (the flow check).** Every change is checked against these:

| # | Invariant | Check | Now |
|---|---|---|---|
| I1 | Every score is calibrated leave-one-trial-out on nominal trials | conformal coverage per horizon step | 0.90 at 0.90 |
| I2 | Null preservation: inside the nominal band, 2b does not move the envelope | P_evidence − P_nominal on nominal windows | p99 0.00 on 7209 windows; thresholds equal (0.75 at 1%) |
| I3 | δ follows the error dynamics above, nothing tuned | derivation + derivative-level check vs AWSIM | ~0.01 m/s; Q, R_NDT and the NVTL gate from nominal data |
| I4 | Onset and release use the same evidence | one source of truth for distrust | the estimate is set by NDT (NVTL-gated) alone; Layer 1 decides when the envelope moves |
| I5 | Every safe set passes the realized-nominal test | `--mode check-safe-set` | 0–0.1% |
| I6 | δ̂ tracks AWSIM truth | `ndt_filter_check.py`, `plot_ndt_reference.py` | ≤ 0.3° / ≤ 0.1 m RMS in the fault window; imu_stuck lateral 0.5–1.0 m |

Final run (2026-11-22, ego_v6 retrained on the new data, fix A, hybrid
projection; `h30_30_ego6/layer2_envelope_nov22_final/`): all 14 road
departures in 24 IMU trials caught, 2.3–4.5 s lead (12 real, plus two 5 cm
grazes on bias_003/007); dead-reckoning baseline 12/14; no-departure trials in alarm ≤ 0.06 of fault time except
bias_003/007/t2 (0.11). Layer 1 NDT channels (`--ndt-channel`) tried, off:
0–0.4 s shorter leads on IMU faults.

## Layer 3 — response hook

Consumes P(violation) per type, its level and its growth rate; graded
responses (slow down, increase gaps, hand over, stop). A working response
shows up in the signal (lower speed flattens 2b's position-error growth).
Closed-loop response (Autoware / +L1 / +L2 / +L3 correction,
`presentation/STORY.md`) is kept, but out of scope until the validation
gates in `experiment_plan.md` are met: the forecast ablation, the baselines,
the severity sweep, and the LiDAR faults.

## Code map

| Piece | Where |
|---|---|
| Extraction, schemas | `st_gat/pipeline/` (`config.py` GRAPH_FRAME, `bag_reader.py`, `sequence_builder.py`) |
| Model, training | `st_gat/model/`, `python3 -m st_gat.train --warmup-only --zone-weighted-sampling --selection kinematic` |
| Model gate / ablation table | `experiments/scripts/model_safety_benchmark.py` |
| Layer 1 calibration | `conformal_horizon_calibration.py`, `conformal_mondrian_calibration.py`, `conformal_scene_conditioning.py`, `audit_minority_scenarios.py` |
| Residual triangle | `experiments/scripts/residual_triangle_check.py` |
| Layer 2 (method) | `experiments/scripts/layer2_envelope.py`; helpers and safe-set check in `layer2_consequence_estimation.py`; safe sets in `experiments/lib/margin.py` |
| Highlight figures | `experiments/scripts/plot_highlights.py` |
