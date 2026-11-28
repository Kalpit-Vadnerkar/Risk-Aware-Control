# Does the ST-GAT forecaster matter? Critical review of Gate 1

2026-11-28. Reviewer pass on the forecast ablation
(`layer2_forecast_ablation/ablation_summary.md`) and the own-uncertainty
baselines. In this document, **[measured]** marks numbers computed here or
read from saved outputs. **[reasoning]** marks argument that no run here
supports. New measurements came from two scripts. Both only read the saved
ablation outputs and change no existing code:

- `experiments/scripts/forecast_ablation_regime_strata.py`
  writes `layer2_forecast_ablation/regime_strata.{md,json}`
- `experiments/scripts/forecast_ablation_operating_curve.py`
  writes `layer2_forecast_ablation/operating_curve.{md,json}`

Together they took about 4 min of CPU. Peak RAM was under 12 GB, under a
systemd memory cap.

---

## Verdict

The concern is half right. **(a)** For the claim as tested (an IMU fault, a
road-departure safe set, a 3 s horizon, 2 routes), the learned forecast
*mean* is not needed. The math predicts this: once 2b is active, the
belief-error factor (B) dominates or saturates P_t, and the forecast factor
(A) mostly cancels. **(b)** The current test cannot show where (A) matters,
for three reasons:

- The implementation drops the one channel through which (A) should enter
  (B): the error is propagated at a constant rate, so the future motion never
  drives δ.
- The safe set is blind to along-track and intent errors.
- The 14 departures are about 5 correlated situations on 2 routes.

Two measured facts change the picture:

1. ST-GAT's lead advantage disappears when configurations are compared at
   matched harmless-fault alarm rates, instead of matched nominal FAR.
2. The learned model's real contribution to 2a is its embedding, used as the
   retrieval key, not its forecast. Swapping the kinematic key for the
   embedding improves CV's envelope energy score from 0.90 to 0.54 m.

Autoware's own plan gives the best nominal envelope of all (0.45 m).

The defensible thesis does not say "the GNN is needed for consequence". It
says:

- The consequence monitor is agnostic to the forecaster.
- The learned model earns its place as the calibrated *when* detector
  (Paper 1) and as the scene representation.
- The forecaster's quality matters only in regimes that must be named and
  tested in advance. Those regimes are listed in the scenario table below.

---

## 1. Reasoning

### 1.1 Where (A) enters P_t in the math, and when it cancels

In the general form, P_t = ∫∫ 1[x̂ ⊖⁻¹ δ ∉ S] p(x̂|I) p(δ|I). In the
instance (`evidence_bundle`), the counterfactual k is built from:

- the increments Δs_k of μ + ε_k, which is (A);
- an offset (x_k, y_k) and a rotation ψ_k(τ) = Ψ_k + ψ̇_k τ, which are (B),
  with ψ̇_k = the *current* gap.

(A) reaches the safe-set test only through Δs_k. That gives five regimes:

| Regime | What P_t depends on | Does a better (A) change P_t? |
|---|---|---|
| 2b inactive (nominal driving, unmanifested faults) | P_t = P^A_t entirely | **Yes, completely.** (A) sets every false alarm and the threshold c_α. |
| Locked (\|ψ(τ)\| < 5°): true path = believed path − constant (x, y) | whether the believed path, offset by y, clips the road edge | Only where the road margin varies along the horizon (turns, narrowings). On a lane-following belief the margin is ~constant, so (A) **cancels to first order**. |
| Lost, moderate ψ | deviation Σ(R(−ψ(s)) − I)Δs(s), magnitude ≈ ∫\|ψ(s)\| v(s) ds | Mainly through the **speed profile** \|Δs\| (how far the car travels while misheaded), and second-order through path shape. Braking prediction matters here; turn shape barely does. |
| Lost, large ψ (stuck gyro, tens of degrees) | every counterfactual leaves the road | **No. P saturates at 1** whatever (A) is. |
| δ propagation over the horizon | the formulation has δ̇ = f(δ, g(s), u(s)), with the gap and speed *over the horizon* | **Would yes, but the instance drops it.** ψ̇ and ȧ are held at their current values, so a turn that begins inside the horizon never reaches δ. For motion-proportional faults (scale: g ∝ r; stuck: g = −r; wheel-speed scale: g ∝ v), the future yaw rate and speed are exactly what (A) knows. |

The ablation measured the consequence of a heading-error fault, where (B) is
large and fast. In that setting (A) can matter only through c_α and the speed
profile. A null result was the *expected* outcome. It does not show that (A)
is useless in general. [reasoning, from the equations in `architecture.md`]

### 1.2 Why a more accurate mean does not give a better envelope

The 2a counterfactual endpoint minus the truth is ε_j − e_now: a neighbour's
recorded residual minus this window's residual. The envelope is sharp when
**residuals can be predicted from the key**, not when they are small. For
CV in a turn, the residual is large but nearly fixed by the route curvature.
Curvature-matched neighbours therefore replay the turn, and CV + kNN acts as
a *nonparametric conditional forecaster*. For ST-GAT, the residuals are small
but idiosyncratic, so the error terms add (≈ √2 σ). [reasoning]

**[measured]** Energy score (proper scoring rule) of the 2a envelope at
+3 s, on the 7209 nominal ablation windows, in metres (lower is better):

| config | all | straight | in_turn | turn_onset | braking | slow |
|---|---|---|---|---|---|---|
| stgat/h | 0.56 | 0.76 | 0.42 | **0.28** | 1.04 | 0.25 |
| cv/h | 0.54 | 0.72 | 0.41 | 0.70 | 1.06 | 0.23 |
| ctrv/h | 0.53 | 0.71 | 0.40 | 0.66 | 1.06 | 0.23 |
| plan/h | **0.45** | 0.71 | **0.28** | **0.15** | **0.54** | 0.23 |
| cv/kin | 0.90 | 0.97 | 0.45 | 0.72 | 2.27 | 0.47 |
| ctrv/kin | 0.90 | 0.96 | 0.44 | 0.70 | 2.27 | 0.47 |

What the table shows:

- With the embedding key, the ST-GAT mean adds nothing overall (0.56 vs
  0.53–0.54).
- The mean helps only at turn onset: 0.28 vs 0.66–0.70.
- **The embedding key is where the learned model pays:** CV improves from
  0.90 to 0.54, and braking from 2.27 to 1.06. The kinematic key has no
  traffic-light or lead-vehicle information.
- Autoware's plan is better than ST-GAT everywhere.

None of this shows up in the road-departure metrics, because the safe set
ignores along-track error. This is also why the ablation table reads
"embedding gives no consistent gain": that is true of P(violation) on these
trials, and false of the envelope.

### 1.3 The lead-time advantage is mostly an artifact of the comparison point

**[measured]** `operating_curve.md`, evidence variant. Each cell is
departures caught, median lead, and in-fault alarm share on no-departure
trials (max / mean):

| config | FAR 0.5% | FAR 1% | FAR 2% | FAR 5% |
|---|---|---|---|---|
| stgat/h | 14/14, 3.0 s, 0.10/0.019 | 14/14, 3.5 s, 0.11/0.023 | 14/14, 3.8 s, 0.13/0.030 | 14/14, 4.2 s, 0.16/0.060 |
| ctrv/h | 14/14, 3.0 s, 0.06/0.018 | 14/14, 3.3 s, 0.10/0.032 | 14/14, 3.7 s, 0.17/0.058 | 14/14, 4.0 s, 0.24/0.111 |
| cv/kin | 12/14, 2.2 s, 0.04/0.011 | 14/14, 2.2 s, 0.04/0.011 | 14/14, 2.6 s, 0.06/0.017 | 14/14, 2.9 s, 0.09/0.030 |
| ctrv/kin | 12/14, 2.2 s, 0.05/0.011 | 14/14, 2.6 s, 0.06/0.015 | 14/14, 2.7 s, 0.07/0.025 | 14/14, 3.1 s, 0.11/0.037 |
| plan/kin | 11/14, 2.7 s, 0.09/0.016 | 11/14, 2.8 s, 0.10/0.019 | 11/14, 2.8 s, 0.14/0.025 | 12/14, 3.2 s, 0.39/0.125 |

At a harmless-alarm maximum of about 0.10, the leads are close:

- stgat/h: 3.0 s
- cv/h: 3.0 s
- ctrv/kin: 3.1 s
- cv/kin: 2.9 s

At FAR 0.25%, every configuration catches 0/14, because the threshold
reaches P = 1.

With about 5 independent situations, differences of 0.2–0.5 s cannot be
resolved. A 1% nominal FAR is the correct operational anchor. But the
nominal tails differ by forecaster (thresholds run from 0.25 to 0.85), so
equal FAR does not mean equal harmless-fault alarms.

**[measured]** The source of ST-GAT's longest leads (goal_012 stuck,
4.1–4.5 s): in all three trials, the *2a-only* ST-GAT alarm starts about
4 s before the departure. That is 0.4–0.8 s before Layer 1 distrust or 2b
switches on (D first at 3.5–4.1 s before). The 2a-only alarm switches off
about 0.6 s before the departure, and the 1 s merge rule joins it to the 2b
episode.

The same 2a-only reaction gives **0.54–0.55 in-alarm on the harmless
bias_008/goal_012 trials**, against 0.03–0.19 for plan and CV
(`ablation_summary.md`, nominal variant). So the extra lead is the ego_v6
forecast **reacting to corrupted multi-source inputs**: a *when* signal
leaking into (A). It is not forecasting skill.

This is also a design problem. The redundant sources (gaps, NDT score)
enter the predictor that supplies (A) *and* the filter that supplies (B).
That double-counts evidence the factorization treats as separate.
[reasoning; measured trace in this review's session]

### 1.4 What the existing data contains (regime stratification)

**[measured]** `regime_strata.md`. The regimes were fixed before computing
anything:

- slow: < 3 m/s
- braking: minimum future speed < 0.75 × current speed
- turn_onset: future 3 s course change ≥ 15° and past 1 s change < 5°
- in_turn: past 1 s change ≥ 5°
- straight: the rest, which also includes acceleration away from stops

Assigned in that order of priority.

- **"Constant 11.11 m/s" is wrong as a description of the data.** Across
  36k calibration windows: 41.7% are slow, 14.0% braking, 6.9% in a turn,
  only **1.0% turn onset**, and 36.4% straight. The car stops at lights and
  slows into intersection turns, so a 3 s horizon at turn speed covers only
  10–20 m.
- **Departures happen when slow, braking, or in a turn.** In the 3 s before
  each of the 14 departures, the truth-path regimes are braking (stuck on
  goal_007, the bias_003 grazes), in_turn / slow (bias_008, scale), or slow
  (stuck on goal_012). Only stuck/goal_012 t2 and t3 have any turn_onset
  windows, 2–3 each.
- Forecast accuracy, median +3 s endpoint error:

  | regime | ST-GAT | CV | CTRV | plan |
  |---|---|---|---|---|
  | turn_onset | 0.58 m | 2.90 m | 2.22 m | 0.85 m |
  | braking | 0.88 m | 4.46 m | 4.44 m | 1.04 m |

  So the forecaster's advantage is real, and it is concentrated exactly where
  the road-departure test cannot see it.
- Nominal false-alarm budget: **ST-GAT spends 7% of its 1% FAR budget on the
  1% of windows that are turn onsets.** 6.4% of those windows are above
  threshold, against 0–1.3% for CV and CTRV. Its forecast is most accurate
  there, yet P is high there most often.
- Fault windows at turn onset: 213 windows, 5 positive. ST-GAT's Brier is
  0.13–0.16, against 0.006–0.05 for plan, CTRV and CV/kin. That is far too
  few positives to conclude anything; it is reported for completeness.
- **The regime stratification of the existing ablation cannot settle the
  question.** Only 1% of windows sit in the regime where the forecaster
  should matter, and no departure starts from it.

### 1.5 Layer 1: is the learned model needed for *when*?

- **[measured]** 85.5% of the 2b-active fault windows have Layer 1 distrust
  D = 1. In the other 14.5%, the |δ̂| > p99.9 gate alone moves the
  envelope.
- At each caught departure's alarm onset, D = 1 in 11 of 14 trials for
  stgat/h, and 14 of 14 for cv/kin.
- Layer 1 is therefore in the loop, but nobody has tested whether it is
  *necessary*. If the δ̂ gate alone gives the same catches and leads, the
  consequence result needs no learned model at all for IMU faults.
- On the consistency heads: they predict gaps whose nominal value is about
  0, so their residual is roughly the raw gap. A CV position residual plus
  raw-gap conformal scores might match Layer 1 as a detector. [reasoning;
  untested]
- None of this touches the Paper 1 result. Leave-one-trial-out conformal
  coverage of 0.90 at 0.90, the Mondrian fix for turns, and the "when, not
  how much" finding are properties of a calibrated learned predictor, and
  they stand on their own.

### 1.6 Planned trajectory as (A)

[reasoning] Under a fault, the belief path is Autoware tracking *its own
plan* in the belief frame. So the plan is, by construction, the right model
of the belief future, and it gave the best nominal envelope (§1.2).

Its 11/14 misses are:

- bias_003/007 t1 and t3: both 5 cm grazes, which arguably should not count
  as departures;
- bias_008/007/t3.

The plan also falls back to CV on 13.8% of fault windows. ST-GAT's
principled role in (A) is therefore a **plan surrogate when the plan is not
available**: a black-box stack, a human driver, other agents (whose plans
are never observable), and horizons beyond the published plan. That claim
is honest. It is not tested here.

---

## 2. Where a learned forecaster *should* matter

| Condition | Why (A) matters, per §1.1 | Plausible in AWSIM/Autoware? | Testable without heroics? |
|---|---|---|---|
| Turn beginning inside the horizon | path-shape term in the lost regime; **δ propagation for motion-proportional faults** (stuck: δ̇ = −r(τ); scale: ∝ r(τ)) | Yes. Ordinary intersection turns; goal_007 has 3 reachable turn zones, goal_012 has 3. | Yes: the severity sweep already gates onsets on time to turn. The δ-propagation coupling needs a method change (S2). |
| Braking for lights / lead vehicles | speed profile in the lost regime; stop-line safe set | Yes. 14% of windows brake, many at lights. | The road-departure part, yes. A stop-line safe set needs a new safe set; there is no lead-vehicle traffic (NPC rebuild parked). |
| Object-overlap safe set needing others' futures | others' futures | ST-GAT forecasts ego heads only; objects use CV footprints; NPC density 10 | **No.** Needs an AWSIM rebuild and others' forecasts. Perception faults are parked. Don't pursue. |
| Longer horizon (5–6 s) | CV/CTRV degrade with the square of time in turns; lead is capped by H (measured leads are all ≤ 4.7 s at H = 3 s, except the 2a blips) | Yes. A comfortable stop from 11.11 m/s at 2 m/s² takes about 5.5 s, so a 3 s budget is short anyway. | Moderate: re-extract with a 60-step future and retrain (GPU hours, no collection). Plan and CV at 6 s can be checked first without retraining. |
| No-redundancy role (traffic-light state) | (B) cannot be sized, so P_t rests on (A) under a hypothesis | Yes | The red-light safe set and tl_false_green are parked. Caution: "unsized" stays unsized whatever the forecaster. |
| Dead reckoning, reference degraded (IMU bias during LiDAR degradation) | more time in the lost regime, so the speed profile and turn shape matter longer | Yes (a planned role test) | Only on the live LiDAR campaign; the offline peek has no real consequence. |
| Nominal-tail calibration | (A) alone sets c_α | Yes: measured thresholds 0.25–0.85 | Yes, on existing data. But the lane-keeping prior (planned) narrows the tail for every forecaster, so re-run the ablation after it. |
| Wheel-speed scale (the "independent sensor" role) | along-track error; braking speed profile; stop overshoot | Yes, with an injector relay | Needs the relay plus collection; becomes meaningful only with NDT degraded (otherwise NDT absorbs it). |

---

## 3. Scenarios (to pre-register before any new data is seen)

These are the primary metrics. Every scenario reports all of them, under the
three-tier scoring:

1. Catch and lead on *consequential* windows.
2. In-alarm share on *manifested but not consequential* windows (the
   harmless-fault rate), at 1% nominal FAR, **and** lead at matched
   harmless-alarm share.
3. Brier score and a reliability diagram of P_road against the realized
   departure within H.

The baselines are always cv/kin and ctrv/kin (free of any learned model),
plan/kin, and stgat/h. The cv/h and ctrv/h rows are labelled "learned key".
Uncertainty comes from a bootstrap over trial cells (goal × fault × onset),
not over windows.

| # | Scenario and fault | If the forecaster matters | If it doesn't | Metric | Data |
|---|---|---|---|---|---|
| S1 | **Stuck gyro and gyro scale, onset by time to next turn** (3 / 6 / 12 s, none within 20 s) on 2–3 new unseen goals: the sweep's existing design | For onsets ≤ 6 s before a turn, stgat/plan lead ≥ cv/kin + 0.5 s at matched harmless alarm, CI excluding 0. No difference for "no turn within 20 s". | Curves overlap within the CI in every stratum. | lead at matched tier-2 alarm, stratified by time to turn; Brier per stratum | **Already-planned collection.** Add it as a pre-registered secondary analysis of the sweep. Zero extra cost. |
| S2 | **Forecast-driven error propagation** (method change): replace ψ̇ = const with an online affine gap model g = a + b·r(τ), fitted on the recent window, where r(τ) is the forecast's own yaw rate. This identifies bias (b = 0), scale (b = s − 1) and stuck (b = −1) without fault labels. Derived from f(δ, g, u) in `architecture.md`, not tuned. | On scale and stuck trials through turns, stgat/plan gain lead over CV (whose r(τ) is constant). The known over-rotation at turn exit shrinks, giving fewer harmless alarms on scale/goal_012. CTRV = the "constant rate" control. | Same leads across forecasters, or the affine fit is too noisy to identify b before the departure. | catch, lead, harmless alarm, I2 null preservation | Develop on existing data. **Evaluate on the sweep** (held out), since development data cannot test it. |
| S3 | **Horizon 6 s.** Step 1: plan, CV and CTRV at 6 s on existing data. Step 2: ST-GAT retrained at a 60-step horizon. | CV/CTRV nominal tails push c_α towards 1, or the energy score degrades much faster than ST-GAT/plan; ST-GAT/plan keep 14/14 with lead > 4 s at matched harmless alarm. | CV + kNN replay keeps pace, as it does at 3 s (§1.2). | energy score per regime; c_α; catch/lead; harmless alarm | Existing bags. Step 1 is CPU only; step 2 means re-extraction and training (GPU hours). No AWSIM. |
| S4 | **Stop-line safe set acceptance test** (red light: do not cross the governing stop line while red), nominal data only | cv/kin fails the realized-nominal test (high P on nominal red-light approaches; c_α near 1). ST-GAT and plan pass. cv/h is partly rescued by the embedding. | cv/kin passes, because the kNN replay brings the stop. | realized-nominal violation share (I5), c_α, nominal energy score on approaches | Existing nominal data plus a new safe set (lanelet stop lines + recorded TL state). **Caveat: it shows (A) is *necessary for the safe set to be usable*. It is not a consequence result: no current fault causes stop-line overshoot.** |
| S5 | **Dead-reckoning regime**: gyro bias during a LiDAR degradation (planned role test) | Longer lost-regime episodes through braking and turns: stgat/plan Brier and lead better than CV by more than the trial-cell CI. | No difference, because (B) still dominates. | as S1 | Live LiDAR campaign (after the peek). Add as a secondary analysis there. |
| S6 | **Layer 1 necessity** (not a forecaster scenario, but the same question for the *when* role): 2b gated by the δ̂ band only (D ≡ 0), and Layer 1 rebuilt from CV residuals plus raw gaps | Without the learned Layer 1, leads drop or harmless alarms rise. | Same result, so the IMU consequence result needs no learned model. | catch, lead, harmless alarm; manifested-tier detection rate and delay | **Existing 24 trials.** A new wrapper script re-runs the fault stage (graph build plus inference per trial: hours of CPU/GPU, no AWSIM). |
| S0 | Regime stratification of the existing ablation (**done**, §1.4) | — | turn_onset is 1% of windows; no departure starts there; underpowered | — | done |

Do **not** pre-register object-overlap scenarios with NPC futures or
perception faults. They are not reliably testable now (no traffic, and the
experience with the fake stopped vehicle).

---

## 4. Recommended next steps (in order)

1. **Rewrite the Gate 1 conclusion now, before collecting anything.**
   - Under IMU faults with a road-departure safe set, the consequence result
     does not depend on the forecaster. The math predicts this (§1.1).
   - Record the matched-harmless-alarm curve (§1.3) next to the 1% FAR
     table.
   - Correct "the embedding gives no consistent gain": it gives none in
     P(violation), and a large gain in envelope quality (§1.2).
   - Update `architecture.md` so (A) reads "any calibrated belief-future
     model (plan, ST-GAT, CV + scene-matched residuals)".
2. **Write the pre-registration file**, dated and kept in the repo, with
   S1–S6:
   - hypotheses and directions;
   - primary metric and decision rule (for example: "the forecaster matters
     if lead at matched tier-2 alarm improves by ≥ 0.5 s over the best of
     {cv/kin, ctrv/kin, plan/kin}, with the trial-cell CI excluding 0, in a
     pre-specified stratum, and is not worse elsewhere");
   - the label policy for grazes (e.g. depth > 0.1 m counts as a
     departure);
   - the held-out goals.

   Commit it **before** the sweep data arrives.
3. **S6, Layer 1 necessity, on the existing data.** It decides whether the
   learned model is in the consequence loop at all. It is cheaper than any
   collection.
4. **S2, forecast-driven propagation.** Develop on the 24 trials and freeze
   the method. It is the only place where the formulation says (A) should
   enter (B) and the instance does not, and so the most principled place
   for the forecaster to matter.
5. **Decouple (A) from the evidence.** Run 2a with a forecaster that sees
   only belief-path inputs (no redundant sources), or with the plan. Keep
   the multi-source inputs in the Layer 1 heads, so the 2a-only alarms stop
   double-counting the fault (§1.3).
6. **Run the sweep with S1 as a pre-registered secondary analysis.** S2 is
   evaluated on it as held-out data.
7. **S3 step 1** (plan/CV at 6 s, CPU) before deciding on S3 step 2
   (retrain).
8. **S4** when the red-light safe set is built. **S5** comes with the live
   LiDAR campaign.
9. Re-run the ablation after the lane-keeping prior lands, because the
   nominal-tail differences between forecasters may shrink.

---

## 5. Fallback narrative, if the forecaster truly doesn't matter

**Is it goofy?** No, not unless the dissertation keeps claiming the GNN is
central to consequence. A committee reads a modular estimator, an ablation
showing which module carries the result, and a derivation of why, as rigor.
What reads badly is an architecture whose motivation section promises
something the ablation contradicts, with the ablation then buried.

The lineage (T-ITS ST-GAT, then this work) makes the temptation real. It
also makes the honest version stronger.

**The defensible story:**

1. **The method is agnostic to the forecaster by construction.** P_t
   factors into (A), the belief future, and (B), the belief error, each from
   its own source. The contribution is the factorization, the error
   dynamics, the gated reference, and the calibrated consequence alarm.
2. **For estimator faults, the evidence carries the consequence.**
   - Measured: 14/14 departures for every forecaster with 2b. Without 2b,
     8/14 at most.
   - The math says why: (A) cancels in the locked regime and saturates in
     the lost regime.
   - This is itself a finding: "for the consequence of a localization fault,
     invest in redundancy and references, not forecasting".
   - It sharpens the headline: detection (Layer 1, NIS, Autoware monitors)
     fires on everything; consequence comes from evidence plus a calibrated
     envelope.
3. **What (A) must satisfy is a calibration property, not accuracy.** It
   needs:
   - a low nominal tail, because it alone sets c_α;
   - the right speed profile;
   - intent where the safe set depends on it (stop lines).

   Ranked by envelope energy score: plan, then any forecaster with the
   learned scene key, then kinematic keys.
4. **What the learned model contributes:**
   - **(i)** the calibrated *when* detector and its conformal reliability
     result (Paper 1, unaffected);
   - **(ii)** the scene embedding, which nearly halves the 2a envelope's
     energy score for simple forecasters (measured: 0.90 to 0.54);
   - **(iii)** the belief-future model for when the stack's plan is not
     available: other agents, black-box stacks, longer horizons.

   Show (iii) through S3 or S4, or state it as a limit.
5. **The scope of the null is stated:** IMU faults, road departure, H = 3 s,
   2 routes, about 5 independent situations. The pre-registered scenarios
   are where the null is expected to break, along with what was found.

### P-hacking risks to watch, and how pre-registration stops each one

| Risk | How to block it |
|---|---|
| **Picking the scenario after the fact.** The stratification shows ST-GAT's mean wins at turn onset (§1.4). Building the sweep around turn onsets *because* of that, and calling it validation, is circular. | Turn-onset gating is already in the plan. Freeze S1 before the data arrives. |
| **Picking the metric.** 1% FAR lead favours ST-GAT; matched harmless alarm and Brier do not. | Pre-register one primary metric and report all of them. The same rule applies against the predictor: matched harmless alarm was chosen here *after* seeing the curve. That is why both comparisons are reported above. |
| **Hiding the learned key.** cv/h and ctrv/h use the ST-GAT embedding. | Never present them as "learning-free". cv/kin and ctrv/kin are the clean baselines. |
| **Tuning on the test set.** S2 developed on the 24 trials. | Evaluate S2 only on held-out sweep goals. |
| **Episode merge and graze labels.** The 1 s merge credits ST-GAT's 2a blips; the 5 cm grazes decide plan's misses. | Fix the label policy and the merge rule before re-scoring. |
| **Reseeding or retraining until it wins.** | Fix seeds and checkpoints in the pre-registration. Report every run. |
