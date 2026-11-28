# Risk-Aware Control — Task List

**Last updated:** 2026-11-26.
- Design: `docs/architecture.md`
- Measured state: `docs/findings.md`
- Collection plan and validation gates: `docs/experiment_plan.md`

This file is only the actionable list; completed items move to
`findings.md`.

## 1. Validation gates (CURRENT; closed loop waits on these)

- [ ] **Forecast ablation**: ST-GAT vs Autoware planned trajectory vs CV /
      CTRV in the consequence estimate (`layer2_forecast_ablation.py`, run
      2026-11-26). If the claim breaks, fix it before collecting more.
- [ ] **Own-uncertainty baselines** at 1% FAR on the existing 24 IMU trials
      (`layer2_uncertainty_baselines.py --part detect`, then
      `--part consequence` for the EKF-covariance envelope).
- [ ] **Three-tier scoring** (injected / manifested / consequential) in the
      Layer 2 summaries; nominal p99 bands of the raw true error.
- [ ] Severity-sweep campaigns in `campaigns.yaml`: fixed bias, scale,
      stuck by time-to-turn, slow drift, pulse and recovery; onset gating by
      time to the next turn (needs a gate mode in `fault_injector.py`). Pick
      2–3 extra goals. Kalpit collects.
- [ ] LiDAR offline peek: inject (`lidar_fault_offline.py`), replay
      (`lidar_fault_replay.sh`, Kalpit), then evaluate (eval script to write
      after the first replay).
- [ ] LiDAR method extension: reference-motion vs rate-sensor gap; three
      per-sensor NDT references on replay.
- [ ] Live LiDAR injector relay on the raw clouds (after the peek).
- [ ] Wheel-speed fault relay (the "independent sensor" role), proposed.

## 2. Writing

- [x] General problem formulation with the integrals (`architecture.md`,
      2026-11-26).
- [ ] Mirror the formulation and headline claim into the Claude Doc (after
      the ablation result).
- [ ] Conformal claim: "calibrated on nominal, with the measured coverage
      loss under faults". Never "coverage under faults".
- [ ] Broader literature review (reachability, conformal-for-planning, AV
      runtime assurance) before claiming novelty.
- Deck for the advisor meeting: not yet. The story, not an info dump; built
  when there are results to show.

## 3. Model / Layer 1 (lower priority now)

- [ ] Promote a model (`promote_model.py` with the benchmark gate):
      canonical is still bbox_v1, Layer 2 uses ego_v6.
- [ ] Layer 2a lane-keeping prior under trust (nominal tail).
- [ ] Revisit embedding k (k = 150 under-covers at 0.857).

## 4. Parked

- Closed-loop response (Layer 3 correction): after the gates.
- Red-light safe set and `tl_false_green`; speed-limit safe set.
- Object conflicts with real cross traffic (AWSIM rebuild); Arm B batch.
- Perception faults: only once a safe set and labeller can be built and
  tested reliably (the fake stopped vehicle experience).
- Ablation backlog: graph re-pooling cadence, capacity sweep, object-set
  pooling, sparse-adjacency GCN, `MAX_GRAPH_NODES`.

## Out of scope

- Obstacle / staged-avoidance experiments (`obs_*`).
- Multiple speed levels (all runs at 11.11 m/s).
- Reviving the closed-set / belief-divergence framing (`findings.md` §6).

## Key parameters

| Parameter | Value | Notes |
|---|---|---|
| Speed | 11.11 m/s (map limit) | single condition |
| NPC density | 10 | override plumbed, needs AWSIM rebuild |
| Conformal target | 90% | reliability diagram is the headline for Paper 1 |
| Fault goals | goal_007, goal_012 (IMU); + 2–3 to pick | goal_026 out of IMU campaigns |
| Layer 2 model | `h30_30_ego6` (`STGAT_GRAPH_FRAME=ego_v6`) | canonical still bbox_v1 |
| Alarm | 1% nominal FAR, 1 s merge gap | lead = onset of the episode live at the violation |
