# Forecasting literature: synthesis for the forecaster question

2026-11-28. This synthesises the 40 papers indexed in `docs/papers/forecasting/INDEX.md`
(the PDFs are local and gitignored). Every number below comes from a results table that
was read. Items marked **[abs]** are taken from an abstract, intro or conclusion only.
Context: `preregistration_forecaster.md` (H1–H4) and
`experiments/analysis/h30_30_ego6/forecaster_relevance_review.md`.

## 1. When do learned forecasters beat kinematic ones?

The gap is not a property of the model. It depends on **what the test set contains, the
horizon, and the metric.**

| Setting (horizon) | Kinematic | Learned | Source |
|---|---|---|---|
| Pedestrians, ETH/UCY, single sample (4.8 s), FDE | CVM 0.83 m | SR-LSTM 0.94, RED 0.91 | Schöller 2020 |
| same, ST-GAT ancestor, single sample | — | STGAT-1V-1 1.11 m (best-of-20: 0.83) | Huang 2019 (different protocol, so indicative only) |
| Pedestrians, *interacting subset* (4.8 s), FDE / collisions | EKF 1.69 m / 16.2% | ≈1.19 m / 5.4–6.8% | Kothari 2021 |
| Highway, NGSIM, single-agent (3 s), RMSE | CV 3.16 m | LSTM-Kalman 2.72 (−14%) | Mercat 2020 |
| Highway, NGSIM, interaction-aware (1 / 3 / 5 s), RMSE | CV 0.73 / 3.13 / 6.68 | GRIP++ 0.38 / 1.45 / 2.94 | Li (GRIP++) |
| Urban, nuScenes, unfiltered (1 / 3 / 4 s), FDE | CV 0.32 / 1.70 / 2.73 | Trajectron++ 0.07 / 1.14 / 2.20; S-LSTM 1.61 at 3 s | Salzmann 2020 |
| Urban, Argoverse, **mined for "interesting" tracks** (3 s), FDE | CV 7.89 m | LSTM 4.97; +social 4.95 | Chang 2019 |

What the evidence supports:

1. **On the common case, CV is near the ceiling.** Without interaction or map context,
   trajectory-only networks gain little or nothing over CV:
   - Schöller: CV beats them;
   - Becker: linear 0.894 vs Social-LSTM 1.563 on TrajNet;
   - Mercat: −14% at 3 s on highways.

   The dataset papers say outright that the common case is straight, constant-velocity
   driving. Argoverse and WOMD *mine* their test sets to remove it (WOMD: agents "that do
   not follow a constant velocity model or straight paths"). Headline gaps on those
   benchmarks are therefore conditional on the selection.
2. **The gap grows with horizon.** On NGSIM the learned-vs-CV gap is 0.35 m at 1 s and
   3.7 m at 5 s. On nuScenes the absolute gap is 0.25 m at 1 s and 0.53–0.56 m at 3–4 s.
   Lefèvre et al. place physics-based models' validity at "less than a second".
3. **Where learning wins, the source is mostly map and intent, not agent-agent
   interaction:**
   - LaneGCN: actor-actor interaction adds 3% minFDE once the map is in;
   - HiVT: removing agent-agent interaction moves minFDE from 1.04 to 1.07 m, removing the map moves it to 1.25 m;
   - Argoverse baseline: social context adds 0%.

   Interaction pays when the test set is **filtered to interactions** (Kothari: −30% FDE,
   collisions 16% → 6%) or the metric is joint (Scene Transformer: lower inter-prediction
   overlap **[abs]**).
4. **Single-sample vs best-of-K.** Most ETH/UCY "wins" (Social GAN, STGAT) appear only
   under best-of-20 scoring. Single-sample SGAN is worse than a plain LSTM (0.49 vs 0.43 m
   ADE at 3.2 s).
5. **Learned forecasters fail under geometry shift, where kinematic/rule models do not.**
   - Bahari: LaneGCN's off-road scenario rate goes from 1% to 66% on realistic edited roads; a lane-following MPC stays at 0%.
   - Trajectron++'s own road-boundary violations rise from 0.2% at 1 s to 2.8% at 3 s and 6.9–8.1% at 4 s.
6. **Accuracy metrics do not predict downstream safety:**
   - Tran 2023: static ADE vs closed-loop driving score, R² = 0.00 (p = 0.93).
   - McAllister 2022: the safest predictor (1 collision, 99% success) has a *worse* ADE (2.14 m) than a 4-collision one (1.98 m).
   - Ivanovic & Pavone: equal-ADE predictions differ 4× in planning sensitivity.

## 2. What this implies for our scenarios (H1–H4)

Our own measurements match the literature closely:
- ST-GAT's advantage is confined to turn onset (0.58 vs 2.90 m at +3 s) and braking (0.88 vs 4.46 m);
- those regimes are 1% and 14% of windows;
- on straight driving and slow driving it ties CV.

The null on the 24 IMU trials is therefore the *expected* result for unmined data at
H = 3 s (Schöller, Mercat, WOMD/Argoverse selection statements). It is not evidence
against learned forecasting.

- **H1 (forecast-driven error growth).** The literature's case for learning is exactly
  that kinematic models cannot anticipate a manoeuvre change (Lefèvre). For a scale or
  stuck gyro, δ̇ depends on the future yaw rate, so H1 tests the one channel where this
  matters.
  - Expect the gain only in strata where a turn begins inside H. GRIP++/nuScenes suggest
    it grows with horizon.
  - Power is the risk: turn onset is 1% of windows. Report it stratified, the way WOMD
    buckets its mAP by trajectory shape.
- **H2 (turns, braking, curves, density).**
  - The predicted stratum interaction (gain at time-to-turn < H, none on straight cruise)
    is what the horizon and selection evidence predicts.
  - Two cautions from the literature:
    - (a) learned forecasts themselves go off-road more as the horizon grows and under
      unfamiliar geometry (Trajectron++, Bahari). This shows up as nominal-tail false
      alarms; we already see it: ST-GAT spends 7% of its FAR budget on turn-onset windows.
    - (b) a lane-following prior is the documented fix (Bahari's MPC baseline; plan
      conditioning in Trajectron++ cuts 3 s boundary violations from 2.8% to 1.6%).
  - Braking for lights is an *intent* problem (goal-based TNT/DenseTNT **[abs]**,
    traffic-light inputs in Wayformer **[abs]**). It is not an extrapolation problem.
- **H3 (LiDAR / reference faults).** None of the 40 papers tests a forecaster as a
  consistency source when the localisation reference is corrupted. This is a gap we can
  claim, not a result we can cite.
  - The shift literature cuts against an easy win. Learned predictors are least reliable
    on shifted inputs (Filos **[abs]**, Ivanovic 2023 **[abs]**), and a forecaster fed
    the corrupted state is itself shifted.
  - H3 therefore needs our own evidence. Decoupling (A) from the redundant sources
    (review §1.3) matters here.
- **H4 (object overlap).** This is where the literature most clearly predicts a learned
  advantage, but only under three conditions:
  - the evaluation is stratified to interacting situations (Kothari);
  - the others' futures are predicted *jointly*, so that independent per-agent forecasts
    do not overlap inconsistently (Scene Transformer **[abs]**, MTR++ **[abs]**);
  - the sets are calibrated (Muthali: uncalibrated network uncertainty violated the
    miscoverage target).

  Our ST-GAT forecasts the ego only, and the objects use CV footprints. As built, H4
  tests CV-for-others against nothing learned. It needs an others-forecaster before it
  can test the forecaster at all.

## 3. How others justify a forecaster inside a safety monitor

1. **Validity comes from calibration, and the forecaster buys sharpness.** Lindemann
   (planning; STL runtime verification), Dixit **[abs]** and Muthali all wrap *any*
   predictor (LSTMs in the experiments) with conformal regions. The guarantee is
   predictor-agnostic, so a better forecaster only shrinks the regions. This is the same
   logic as our "monitor is agnostic to (A); (A) sets the nominal tail".
2. **The forecaster reduces worst-case conservatism.** Prediction-conditioned
   reachability (Li 2021 **[abs]**, Muthali) replaces adversarial assumptions. In Farid,
   HJ reachability has FPR 23.7% against 8.4% for the forecast-based detector.
3. **The monitor targets consequence, not anomaly.** Farid's task-relevant detector
   (AUROC 0.946) beats a likelihood/anomaly detector (0.693) at predicting *harmful*
   events. Lefèvre's two risk families (colliding futures vs deviation from nominal)
   separate the two notions. This is the closest published support for our headline
   "anomaly ≠ consequence".
4. **The stated limits.** Every conformal safety result assumes exchangeability with the
   calibration data, and that the ego does not shift the distribution (Lindemann,
   Assumption 1). Distribution shift is deferred to robust or adaptive CP (Dixit) or to
   decision-level calibration (Lekeufack **[abs]**).
   - A sensor fault is exactly such a shift. Our design response is to size (B) from
     evidence rather than from nominal calibration.
   - The closest prior to (B) is Kibalov & Shipitko: localisation particles rolled along
     the plan give P(collision). They take pose uncertainty from the filter, not from
     fault evidence, and they do not forecast others.

## 4. Our claims that need citations

| Claim (where) | Supporting papers |
|---|---|
| CV / kinematic baselines are strong on ordinary data; easy scenarios should give a null | Schöller 2020; Becker 2018; Mercat 2020; Argoverse & WOMD selection statements |
| A learned forecaster's advantage grows with horizon and concentrates in manoeuvres | GRIP++ Table I; Trajectron++ Table 4; Lefèvre 2014; Kothari 2021 (interaction subset) |
| Interaction modules add little on average; map/intent dominate | LaneGCN and HiVT ablations; Argoverse Table 4; Social GAN Table 1 |
| ADE/FDE (and our energy score) are not the consequence metric; report task metrics separately | Ivanovic & Pavone 2021/2022; McAllister 2022; Tran 2023 |
| Anomaly detectors ≠ predictors of harmful outcomes (headline) | Farid 2022; Lefèvre 2014 (risk families) |
| Learned forecaster + conformal gives a valid probabilistic safety monitor | Lindemann et al. 2023 (both); Muthali 2023; Dixit 2023 |
| Validity assumes no shift; faults break it | Lindemann 2023 (Assumption 1, Remark 4); Filos 2020; Ivanovic 2023; Bahari 2022 |
| A lane-keeping prior / plan conditioning limits learned off-road tails | Bahari 2022 (MPC baseline); Trajectron++ (plan conditioning, boundary violations) |
| P(violation) from belief-error samples rolled along the plan has precedent | Kibalov & Shipitko 2020 |
| Joint, calibrated forecasts of others are needed for object-overlap sets | Scene Transformer [abs]; Kothari 2021; Muthali 2023 |

Gaps (none of the 40 papers addresses them, so they are claimable as novelty, not
citable as support):
- the forecaster's value when the *ego's own* belief is the corrupted quantity;
- consequence lead time under estimator faults.

Not retrieved, so nothing is claimed from them: GRIP (ITSC 2019), Althoff & Dolan
(T-RO 2014), SPOT (IV 2017).
