# Pipeline architecture

Current design, 2026-11-23. Shareable version with diagram:
https://claude.ai/code/artifact/1cc568ab-f9b5-4945-afe4-9cf1c9f55a65 — this file
is the repo copy agents read. What is measured so far lives in
`docs/findings.md`; what to collect next in `docs/experiment_plan.md`.

## The question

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

## Formal model and consistency checks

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
Scope (signal definition only vs. closed-loop control) is an open decision.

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
