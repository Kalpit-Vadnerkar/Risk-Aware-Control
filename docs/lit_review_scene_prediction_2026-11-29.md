# Literature review: scene-centric learned prediction as the supervisor's world model

Date: 2026-11-29. Scope: should the ego-only ST-GAT forecaster be replaced by a scene-centric, multi-agent, possibly ego-conditioned learned predictor? The review covers 2019-2025 work, about 45 papers. arXiv IDs, titles, first authors and dates were checked against the arXiv export API. Venues come from arXiv comments, CVF, PMLR or the GitHub README. Anything I could not check is marked **UNVERIFIED**. Numbers are quoted only when I read them in the paper, its README or its abstract.

---

## Summary

1. **Representation has settled on vectorized maps with attention.** VectorNet and LaneGCN (2020) moved the field from rasters to polylines and lane graphs. HiVT, Scene Transformer, Wayformer and MTR (2021-22) moved it to transformers. QCNet (2023) added a *query-centric* frame that is cheap to roll and to reuse over time. SMART and MotionLM (2023-24) treat motion as a token sequence and generate it autoregressively and jointly.
2. **Marginal and joint prediction are different products.** Marginal models (HiVT, QCNet, MTR, SIMPL) give each agent its own set of K modes, and nothing makes agent A's mode i consistent with agent B's mode i. Joint models (Scene Transformer, M2I, JFP, GameFormer, MotionLM, QCNeXt, MTR++ in multi-agent mode) give scene-consistent futures. A collision-risk computation needs the joint product. Weng et al. (ICCV 2023) show that marginal metrics overstate performance.
3. **Ego-conditioned prediction exists and works on real data, but the gains are modest.** Tolstaya et al. (ICRA 2021) report about 10% lower wADE when the model is conditioned on the query agent's future. MotionLM's temporally causal conditioning improves soft-mAP by about 3.7% over marginal, and acausal conditioning by 8.2%. Scene Transformer, M2I, GameFormer, DTPP and PRECOG all support conditioning on an ego plan or goal.
4. **Causal confusion is the main failure mode of conditional models.** Acausal conditioning lets "the follower explain the leader". Tang et al. (2022) show that standard conditional behaviour prediction (CBP) is over-confident about how much the ego can influence others, and that a CBP model will always beat a properly interventional model on offline accuracy. CausalAgents (2022) finds a 25-38% change in minADE when agents that do not matter causally are deleted.
5. **Simple baselines are strong whenever the data is not deliberately mined for difficulty.** A constant-velocity model matched learned pedestrian predictors on ETH/UCY (Schöller 2020). On Argoverse 1 it beat a map-prior nearest-neighbour baseline (CV minFDE 7.89 vs 8.12, K=1). On highways CV is competitive in the short term. CV only falls far behind on data *selected* to be kinematically interesting: on Argoverse 2, CV minFDE(K=1) is 17.44 against 4.32 for QCNet. In nuPlan closed loop, the rule-based IDM beat every learned planner (Dauner 2023).
6. **Learned models win clearly in four regimes:** long horizons (6-8 s), multimodal maneuvers at intersections, map-constrained curvilinear motion, and interactions such as yielding, merging and following. Their headline advantage is miss rate at K=6, not the error of a single trajectory.
7. **Risk from learned predictions is an established, tractable pipeline.** Options include moment-based collision-probability bounds on Gaussian-mixture outputs (Wang 2020), conformal prediction regions fed to MPC (Lindemann 2023; Dixit 2023), multi-agent reachability calibrated with conformal prediction (Muthali 2023), and predictors treated as forward-reachable-set estimators with conformal calibration and shift detection (Chakraborty 2025). Task-relevant runtime monitors for predictor failure also exist (Farid 2022).
8. **Learned predictors are fragile under perturbed inputs.** Adversarial history perturbations raise error by more than 150% (Zhang 2022). More than 60% of benchmark scenes can be edited to push predictions off-road (Bahari 2022). Real perception inputs cause a substantial drop that fine-tuning does not reliably close (Xu 2024). Transfer between datasets also drops sharply (UniTraj 2024). This matters directly because the supervisor runs *during sensor faults*.
9. **Practicalities.** About 6 h of AWSIM data is roughly 1% of WOMD (570 h) and roughly 0.3-0.6% of AV2-scale training. Fine-tuning a pretrained AV2 model (QCNet, SIMPL, Forecast-MAE and HiVT ship checkpoints) is far more realistic than training from scratch. Models trained on WOMD usually cannot have their weights shared because of WOMD terms. No off-the-shelf Lanelet2-to-AV2 converter was found, but trajdata's INTERACTION loader already parses Lanelet2 maps, and the AV2 map schema is small.
10. **The main risk is in the analysis, not the literature.** AWSIM NPCs are rule-based: they follow lanes, obey lights and keep a distance gap. Their future is therefore almost a deterministic function of lane, lead vehicle and light. A map-based lane-following model with a car-following rule and traffic-light awareness is close to the *true generative model* of that traffic. Any advantage a learned model has over it is likely to be small and hard to measure unless scenarios are designed to create interaction and multimodality (see the Analysis section).

---

## Model families

Legend. Horizon is the main benchmark horizon (AV1 = 3 s, AV2 = 6 s, WOMD = 8 s). Representation: **agent-centric** means re-normalised per target agent; **scene-centric** means one shared frame; **query-centric** means each element in its own local frame with relative encodings. **Joint** means scene-consistent multi-agent samples. Conditional means the model can accept an ego plan or goal.

| Model | Year | Venue | Horizon | Representation | Marginal / joint | Conditional? | Code / pretrained | URL |
|---|---|---|---|---|---|---|---|---|
| PRECOG (Rhinehart) | 2019 | ICCV | ~4 s (CARLA, nuScenes) **UNVERIFIED exact** | LiDAR/BEV feature grid + agent flows | Joint (multi-agent normalising flow) | Yes, on ego goal | Code: site linked | https://arxiv.org/abs/1905.01296 |
| Trajectron++ (Salzmann) | 2020 | ECCV | up to 4 s nuScenes | Agent graph + map raster, dynamics-integrated (unicycle) | Marginal per agent (CVAE); robot-future conditioning | Yes (robot future plan) | Code + nuScenes models | https://arxiv.org/abs/2001.03093 |
| VectorNet (Gao) | 2020 | CVPR | 3 s AV1 | Vectorised polylines, hierarchical GNN | Marginal | No | No official code (community re-implementations) | https://arxiv.org/abs/2005.04259 |
| LaneGCN (Liang) | 2020 | ECCV | 3 s AV1 | Lane graph (LaneConv), actor-map fusion | Marginal, K=6 | No | Code + AV1 weights | https://arxiv.org/abs/2007.13732 |
| PiP (Song) | 2020 | ECCV | 5 s highway (NGSIM/highD) **UNVERIFIED exact** | Spatial grid, planning-coupled | Marginal per neighbour | **Yes, on ego planned trajectory** | Code (author site) | https://arxiv.org/abs/2003.11476 |
| What-If (Khandelwal) | 2020 | arXiv | 3 s AV1 | Actor-lane + actor-actor attention | Marginal | Yes, counterfactual lanes/actors | **UNVERIFIED** | https://arxiv.org/abs/2008.10587 |
| AgentFormer (Yuan) | 2021 | ICCV | 4.8 s ETH/UCY, 6 s nuScenes | Socio-temporal transformer, map raster | Joint (latent per agent, sampled jointly) | No | Code + models | https://arxiv.org/abs/2103.14023 |
| Tolstaya CBP | 2021 | ICRA | 15 s (in-house), AV1 | MultiPath-style, early fusion of query future | Marginal given query | **Yes (core idea)** | No | https://arxiv.org/abs/2104.09959 |
| Scene Transformer (Ngiam) | 2021 / 2022 | ICLR 2022 | 8 s WOMD, 3 s AV1 | Scene-centric, factorised agent×time attention, masking | **Joint** and marginal | **Yes, via masking (ego future/goal)** | No official code | https://arxiv.org/abs/2106.08417 |
| HiVT (Zhou) | 2022 | CVPR | 3 s AV1 | Local agent-centric frames + global relative attention, translation-invariant | Marginal (multi-agent in one pass) | No | Code + AV1 weights (HiVT-64/128) | https://openaccess.thecvf.com/content/CVPR2022/html/Zhou_HiVT_Hierarchical_Vector_Transformer_for_Multi-Agent_Motion_Prediction_CVPR_2022_paper.html |
| M2I (Sun) | 2022 | CVPR | 8 s WOMD interactive | Marginal + conditional predictors; influencer/reactor classifier | **Joint (pairwise)** | Yes (reactor conditioned on influencer) | Code | https://arxiv.org/abs/2202.11884 |
| Wayformer (Nayakanti) | 2022 / 2023 | ICRA 2023 **(venue from memory)** | 8 s WOMD | Agent-centric, early fusion, latent-query attention | Marginal | No | No official code | https://arxiv.org/abs/2207.05844 |
| MTR (Shi) | 2022 | NeurIPS (oral) | 8 s WOMD | Agent-centric polylines, intention queries, GMM | Marginal (+ joint by combination) | No | Code; WOMD weights not distributed | https://arxiv.org/abs/2209.13508 |
| JFP (Luo) | 2022 | CoRL | 8 s WOMD | Dynamic interaction graph, pairwise MRF decoding | **Joint** | No | No | https://arxiv.org/abs/2212.08710 |
| DIPP (Huang) | 2022 / 2023 | IEEE TNNLS **(venue from memory)** | WOMD, ~5 s planning **UNVERIFIED** | Transformer predictor + differentiable planner | Marginal modes used by planner | Planner-coupled | Code | https://arxiv.org/abs/2207.10422 |
| GameFormer (Huang) | 2023 | ICCV | 8 s WOMD interactive; nuPlan | Transformer encoder + level-k hierarchical decoder | **Joint** (level-k responses) | Yes, joint ego plan + agents | Code (prediction + nuPlan planner) | https://arxiv.org/abs/2303.05760 |
| QCNet (Zhou) | 2023 | CVPR | 6 s AV2 (also WOMD) | **Query-centric** (each element in its local frame; caches encodings over time) | Marginal (QCNeXt = joint) | No | Code + AV2 checkpoint | https://openaccess.thecvf.com/content/CVPR2023/papers/Zhou_Query-Centric_Trajectory_Prediction_CVPR_2023_paper.pdf |
| QCNeXt (Zhou) | 2023 | Tech. report (AV2 challenge, 1st) | 6 s AV2 multi-agent | Query-centric | **Joint** | No | Shares the QCNet codebase **(joint weights UNVERIFIED)** | https://arxiv.org/abs/2306.10508 |
| MTR++ (Shi) | 2023 / 2024 | TPAMI 2024 | 8 s WOMD | Symmetric scene modelling (query-centric-like), multi-agent | Multi-agent, mutually guided queries | No | Same repo as MTR **(MTR++ code UNVERIFIED)** | https://arxiv.org/abs/2306.17770 |
| Forecast-MAE (Cheng) | 2023 | ICCV | 6 s AV2 | Scene-level masked-autoencoder pre-training + simple transformer | Marginal and multi-agent heads | No | Code + AV2 checkpoints | https://arxiv.org/abs/2308.09882 |
| MotionLM (Seff) | 2023 | ICCV | 8 s WOMD, 2 Hz tokens | Discrete motion tokens, autoregressive decoder over scene encoder | **Joint** | **Yes: temporally causal conditional rollouts** | No code stated | https://arxiv.org/abs/2309.16534 |
| HPTR (Zhang) | 2023 | NeurIPS | 8 s WOMD / 6 s AV2 | Heterogeneous polylines + relative pose encoding (real-time, caching) | Marginal | No | Code; AV2 checkpoint (WOMD weights not shareable); CC-BY-NC | https://arxiv.org/abs/2310.12970 |
| DTPP (Huang) | 2023 / 2024 | ICRA 2024 | nuPlan, 8 s | Query-centric transformer, tree-structured ego queries | Conditional prediction per ego branch | **Yes (core idea)** | Code **(UNVERIFIED)** | https://arxiv.org/abs/2310.05885 |
| Trajeglish (Philion) | 2023 / 2024 | ICLR 2024 | WOSAC 8 s, closed loop | Tokenised multi-agent next-token | Joint, autoregressive (sim agents) | Can be teacher-forced on ego | **UNVERIFIED** | https://arxiv.org/abs/2312.04535 |
| SEPT (Lan) | 2023 / 2024 | ICLR 2024 **(venue from memory)** | 6 s AV2 | Self-supervised scene pre-training | Marginal | No | **UNVERIFIED** | https://arxiv.org/abs/2309.15289 |
| SIMPL (Zhang) | 2024 | RA-L | 3 s AV1 / 6 s AV2 | Instance-centric, symmetric fusion transformer, Bernstein-polynomial trajectories | Marginal for all agents in one pass | No | Code (MIT) + AV1 pretrained | https://arxiv.org/abs/2402.02519 |
| SMART (Wu) | 2024 | NeurIPS | 8 s WOSAC closed loop | Tokenised map + motion, decoder-only GPT | **Joint, autoregressive sim agents** | Can be teacher-forced on ego (closed-loop sim) | Code (Apache-2.0); weights for WOMD **UNVERIFIED** | https://arxiv.org/abs/2405.15677 |
| BeTop (Liu) | 2024 | NeurIPS **(venue from memory)** | 8 s WOMD | Behavioural topology for interactive prediction/planning | Joint / topology | Planner-integrated | **UNVERIFIED** | https://arxiv.org/abs/2409.18031 |
| DeMo (Zhang) | 2024 | NeurIPS | 6 s AV2 / WOMD | Decoupled intention + dynamic-state queries | Marginal | No | **UNVERIFIED** | https://arxiv.org/abs/2410.05982 |

**Compute notes from READMEs (verified):**
- QCNet training uses about 160 GB of GPU memory (8× RTX 3090 example), and the first run spends several hours preprocessing data.
- HiVT takes 35-40 min per epoch on one RTX 2080 Ti for AV1, with about 3.5 h of preprocessing.
- MTR is trained with 8 GPUs, batch 80, 30 epochs on WOMD. With 20% of WOMD it reaches val minFDE 1.37 vs 1.23 with 100%.
- HPTR uses 4× 2080 Ti for at least 5 days. Its WOMD weights cannot be shared "according to the terms of the Waymo Open Motion Dataset".
- MotionLM is 9M parameters, with 19.9 ms per two-agent replica at 16 rollouts.
- Forecast-MAE examples use 4 GPUs but also support training on a single card.

---

## Conditional prediction for planning and counterfactuals

**What exists.**
- **Ego-conditioned prediction of others.** Several models take the ego plan or goal as input:
  - PiP (Song 2020) conditions neighbour prediction on candidate ego plans for highway planning.
  - PRECOG (Rhinehart 2019) conditions a multi-agent flow on an ego goal.
  - Trajectron++ (Salzmann 2020) can condition on a robot future.
  - Tolstaya et al. (2021) inject a query trajectory by early fusion.
  - Scene Transformer (Ngiam 2022) unifies marginal, joint and conditioned prediction through masking.
  - M2I (Sun 2022) predicts reactors conditioned on influencers.
- **Counterfactual "what-if" prediction.** Khandelwal et al. (2020) inject hypothetical goal lanes and social contexts.
- **Planning coupled to prediction:**
  - GameFormer (Huang 2023) uses level-k joint ego/agent reasoning.
  - DIPP (Huang 2022) is a differentiable predictor-planner.
  - DTPP (Huang 2024) runs *tree-policy* planning, scoring ego branches with conditional predictions per branch. This is structurally closest to a supervisor comparing candidate responses.
  - Contingency planning with learned behaviour models: Rhinehart et al., ICRA 2021 (https://arxiv.org/abs/2104.10558), and LookOut (Cui 2021, https://arxiv.org/abs/2101.06547).
  - Review: Hagedorn et al. (2023, https://arxiv.org/abs/2308.05731) survey integrated prediction-planning and argue the two should be tightly coupled.
- **Sim-agent models as reactive world models.** The Waymo Open Sim Agents Challenge (Montali 2023) requires closed-loop 10 Hz autoregressive rollouts, 32 per scenario, 8 s. SMART, Trajeglish and MotionLM generate joint futures token by token. The ego can then be "teacher-forced" to each candidate plan while the other agents respond. This is the most direct learned analogue of "evaluate candidates in a virtual loop".

**Evidence that conditional models capture reactions.**
- **Tolstaya 2021.** On an in-house set of more than 8M agent pairs, conditional wADE was 3.14 vs 3.49 marginal (about 10%). On AV1 the effect was tiny (minADE 0.749 → 0.741). Conditioning benefits concentrate in pairs with high mutual information.
- **MotionLM (Table 4, WOMD interactive val).**

  | Setting | soft-mAP | minADE |
  |---|---|---|
  | Marginal | 0.395 | 0.607 |
  | Temporally causal conditioning | 0.410 | 0.600 |
  | Acausal conditioning | 0.427 | 0.590 |

- **No direct test of the brake reaction.** I found no paper that directly reports the "follower brakes when ego brakes" reaction as a measured capability against a non-reactive baseline. The evidence is aggregate accuracy gains on interactive subsets, plus closed-loop sim-agent realism. In WOSAC, the composite realism metric was 0.287 for constant velocity, 0.575 for Wayformer replanned at 2 Hz, and 0.722 for the logged oracle. Waymax (Gulino 2023, https://arxiv.org/abs/2310.08710) provides IDM-reactive versus log-replay agents precisely because non-reactive agents distort closed-loop evaluation. *A car-following model such as IDM already encodes the follower reaction.*

**Known failure modes.**
- **Causal confusion and acausal leakage.**
  - Conditioning on the full future of a query agent lets the model use correlation rather than influence. MotionLM gives the example of a trailing vehicle appearing to influence its leader.
  - Tolstaya et al. state that CBP "cannot distinguish correlation from causation": two cars that slow together for a red light look interactive. They recommend checking the marginal likelihood of a query before using it counterfactually.
  - Tang et al. (2022) formalise this. CBP gives *over-confident anticipation* of the ego's influence. They propose interventional behaviour prediction with a Shapley-based metric for temporal independence, and they show offline accuracy alone always favours the (wrong) CBP model.
  - Related general result: de Haan et al., "Causal confusion in imitation learning" (NeurIPS 2019, https://arxiv.org/abs/1905.11979).
- **Spurious context dependence.** CausalAgents (Roelofs 2022) found that deleting *non-causal* agents changes minADE by 25-38% across state-of-the-art models.
- **Out-of-distribution queries.** A candidate response such as an emergency stop in the middle of an intersection, or a lateral correction during a fault, may be far from the training distribution of ego behaviour. The conditional output is then extrapolation. This is especially relevant here because fault responses are by construction unusual.
- **Over-optimism about others' cooperation.** A planner that trusts conditional predictions can learn to "push" others, since the model says they will yield. This is the over-confident anticipation problem from the planning side (Tang 2022).

---

## Learned vs simple baselines: evidence

| Source | Domain | Finding |
|---|---|---|
| Schöller et al., RA-L 2020 | Pedestrians, ETH/UCY, 4.8 s | CV (last-two-step velocity, no filtering) on par with or better than state-of-the-art neural networks. Authors argue the networks learn environment priors that hurt generalisation, and that the interactions may be too complex to learn. |
| Chang et al., CVPR 2019 (Argoverse 1); quoted in Wilson et al. 2023 | Vehicles, urban, 3 s | CV minFDE(K=1) = 7.89 beat NN+map prior (8.12). |
| Wilson et al., NeurIPS D&B 2023 (Argoverse 2), Table 5 | Vehicles, 6 s, *mined for interesting scenarios* | CV minADE/minFDE/MR (K=1) = 7.75 / 17.44 / 0.89. LSTM = 3.05 / 8.28. WIMP = 3.09 / 7.71 (K=1) and 1.47 / 2.90 / MR 0.42 (K=6). The authors attribute CV's poor result to "dataset bias towards kinematically interesting trajectories". |
| QCNet README (AV2 val) | Same | minFDE K=1 = 4.32, K=6 = 1.25, MR(K=6) = 0.16. That is about 4× better than CV at K=1. |
| Ettinger et al., ICCV 2021 (WOMD) | Vehicles, 8 s | States that "in the common case, vehicles drive straight at a constant velocity" and mines interactive scenarios for that reason. |
| Mercat et al. 2019, https://arxiv.org/abs/1908.11472 | Highway, NGSIM | Kinematic baselines (CV/CA/bicycle with Kalman filtering) are a necessary sanity check and are often under-specified in papers. |
| Anderson et al. 2021, https://arxiv.org/abs/2103.16673 | Highway | A kinematic model competitive with learned predictors in general highway scenarios (from the abstract; numbers not checked). |
| Dauner et al., CoRL 2023 (nuPlan) | Closed-loop planning | Negative correlation between open-loop ego-forecasting and closed-loop quality. Rule-based IDM beat all learned planners in closed loop, and the rule-based PDM-Closed won (in its hybrid form) the 2023 nuPlan challenge. |
| Zhai et al. 2023 (AD-MLP); Li et al., CVPR 2024 ("Is ego status all you need") | Open-loop ego planning, nuScenes | An MLP on ego status alone matches perception-heavy planners on open-loop L2. Ego future is dominated by ego kinematics. **This mirrors the project's own ST-GAT result.** |
| Zhou et al. MTR README | WOMD | Training on 20% vs 100% of WOMD: minFDE 1.37 vs 1.23, mAP 0.34 vs 0.42. Gains from data are real but sub-linear. |

**Where learned models clearly win (synthesis of the above).**
1. **Long horizon (≥ 5-8 s).** CV error grows quadratically with acceleration and curvature, while lane-following models stay on the road.
2. **Map-constrained curvilinear motion and turns.** Here a lane-following rule model, which is what Autoware's map_based_prediction is, *also* wins over CV. So the right baseline is lane-following, not CV.
3. **Multimodal maneuver choice at intersections:** straight, turn or lane change. Learned models' advantage shows in miss rate at K=6 and in mAP.
4. **Interactions:** yielding, merging, unprotected turns. Shown on the WOMD interactive split and in conditional-prediction gains (above).
5. **Start/stop behaviour at lights.** Wayformer and MTR ingest traffic-light state. CV cannot anticipate a stop.

**Where they do not win:** short horizons (≤ 2-3 s), steady car-following, highway cruising, and unmined "nominal" data, which is the bulk of real driving.

---

## Prediction for runtime risk / safety

**Risk from predicted distributions.**
- **Wang et al. (RSS 2020).** Non-sampling upper bounds on collision probability using only the moments of Gaussian or non-Gaussian mixture predictions, tested on DNN predictions trained on Argoverse and CARLA. Extended to nonlinear bounds via sums-of-squares (Jasour et al., https://arxiv.org/abs/2109.09975, Autonomous Robots). This is directly usable on MTR/QCNet/SIMPL outputs, which are GMMs or Laplace mixtures.
- **RAP (Nishimura et al., CoRL 2022, https://arxiv.org/abs/2210.01368).** Learns a risk-aware predictor that biases predictions toward planner-relevant tail events.
- **Ivanovic & Pavone (2021, https://arxiv.org/abs/2110.03270).** Planning-aware prediction metrics: weight errors by their effect on the planner's cost.

**Reachability and learned-prediction hybrids.**
- Fisac et al. (RSS 2018, https://arxiv.org/abs/1806.00109) and Nakamura & Bansal (2022, https://arxiv.org/abs/2210.01199) widen predictions online when the model's confidence in its human model drops.
- Muthali et al. (CDC 2023, https://arxiv.org/abs/2304.00432) combine quantile regression, conformal prediction and reachability for multi-agent safe sets.
- Chakraborty et al. (2025, https://arxiv.org/abs/2507.22389) treat GMM trajectory predictors as forward-reachable-set estimators. They calibrate with conformal prediction and add a Bayesian filter that inflates sets when the predictor becomes unreliable under distribution shift. They call it a "practical and reliable safety monitor for learned autonomy stacks" (nuScenes). This is **the closest published analogue to the proposed supervisor's prediction layer.**
- Set-based prediction of all legal behaviours (Koschi & Althoff, SPOT / T-IV 2020 — **UNVERIFIED URL**) is the conservative alternative. Its sets grow large over long horizons.
- RSS (Shalev-Shwartz 2017, https://arxiv.org/abs/1708.06374) gives a rule-based worst-case alternative.

**Runtime monitors of the predictor.** Farid et al. (CoRL 2022) propagate prediction error into planner cost to flag only *task-relevant* prediction failures. Their detector has the highest AUROC among those compared, with calibrated false-positive and false-negative rates.

**Conformal prediction for trajectories.**
- Stankevičiūtė et al. (NeurIPS 2021, https://proceedings.neurips.cc/paper/2021/hash/312f1ba2a72318edaaa995a67835fad5-Abstract.html): multi-horizon conformal forecasting.
- Lindemann et al. (RA-L 2023): conformal regions around learned trajectory predictions inside MPC.
- Dixit et al. (L4DC 2023, https://arxiv.org/abs/2212.00278 — venue from memory): adaptive conformal prediction under distribution shift.
- Zhou, Lindemann & Sesia (2024, https://arxiv.org/abs/2402.09623): simultaneous bands for whole trajectories.
- CUQDS (AAAI 2025, https://arxiv.org/abs/2406.12100): conformal prediction under distribution shift for trajectory prediction.
- Lekeufack et al. (2023, https://arxiv.org/abs/2310.05921): conformal decision theory, which calibrates *decisions* rather than sets.
- Binny et al. (2025, https://arxiv.org/abs/2511.11567): ego-induced distribution shift in interactive settings, i.e. the conditional-prediction problem seen from the conformal side.

**Robustness to perturbed or degraded inputs.** These results directly concern a supervisor running during sensor faults.
- Zhang et al. (CVPR 2022): small adversarial perturbations of observed histories raise prediction error by more than 150% and can trigger hard braking. Smoothing and augmentation partly mitigate this.
- Cao et al. (CoRL 2022, https://arxiv.org/abs/2208.00094): adversarial training for robust prediction.
- Bahari et al. (CVPR 2022): more than 60% of benchmark scenes can be minimally edited (road shape) to make predictors go off-road. Training on the generated scenes cuts the off-road rate by 30-40%.
- CausalAgents (2022): 25-38% minADE shift from deleting irrelevant agents.
- Ivanovic et al. (ICRA 2022, https://arxiv.org/abs/2110.03267): propagating perception state uncertainty into forecasting.
- Gu et al. (CVPR 2024, https://arxiv.org/abs/2403.16439): propagating online-map uncertainty into prediction.
- Xu et al. (ICRA 2024): substantial drop when moving from curated tracks to real perception outputs, which fine-tuning does not reliably close.
- **Localization error.** A fault in ego localization shifts the ego frame. Every perceived object and the map alignment then shift coherently, and scene-centric models are not trained on that. I found no paper that specifically evaluates learned predictors under *ego-localization* corruption (**gap**).

---

## Practicalities (data, map conversion, compute)

**Data scale.**

| Dataset | Size |
|---|---|
| WOMD | >100k scenes × 20 s, >570 h |
| AV2 | 250k scenarios × 11 s, about 760 h of scenario time, mined for interestingness |
| Lyft Level 5 | 1,000 h (Houston 2020, https://arxiv.org/abs/2006.14480) |
| UniTraj combined | >2M samples in the early arXiv version; a later version reports >22M (**the larger figure is UNVERIFIED in the final paper**) |
| AWSIM nominal (this project) | about 6 h, 78 bags |

- Cutting the AWSIM data into 11 s windows at 1 s stride gives about 21k (overlapping, highly correlated) windows. That is under 10% of AV2's scenario count, and the behavioural diversity is far lower.
- *Implication:* training a large model from scratch (QCNet at about 7M parameters, MTR at about 60M (**UNVERIFIED**)) on this data will overfit to NPC rules. Recommended paths:
  - fine-tune an AV2-pretrained model (QCNet, SIMPL, Forecast-MAE, HiVT/AV1);
  - train a *small* model (SIMPL-size, or MotionLM's finding that 1-9M parameters is the sweet spot even on WOMD);
  - or use self-supervised pre-training (Forecast-MAE, SEPT).
- **Licensing:** AV2 checkpoints are distributed. WOMD-trained weights generally are not (HPTR README; MTR ships no weights).

**Domain gap.**
- UniTraj (ECCV 2024) reports a large performance drop when transferring between datasets, and gains from training on more diverse data.
- Ye et al. (ICRA 2023, https://arxiv.org/abs/2305.17965) normalise to the Frenet frame to improve cross-domain generalisation. This is relevant because the Tokyo map has a different road geometry from US AV2 cities.
- SMART reports zero-shot transfer from nuPlan to WOMD with realism 0.72 (abstract).
- Sim-to-real results are mainly in the other direction (CARLA → real) and show large gaps. Real-pretrained → AWSIM is the less-studied direction. Expect the pretrained model's *human* priors (rolling stops, aggressive merges) to be miscalibrated for rule-based NPCs. Fine-tuning will mostly *remove* behaviour, not add it.

**Lanelet2 → vectorized map.**
- No ready-made Lanelet2→AV2 converter was found.
- Building blocks:
  1. Lanelet2 Python bindings (Poggenhans et al., ITSC 2018, DOI 10.1109/ITSC.2018.8569929). These give centerlines, left/right bounds, successor/predecessor/neighbour relations, regulatory elements and traffic lights.
  2. The AV2 map schema (`av2-api`, `lane_segment.py`). Lane segments have left/right boundaries, lane type, `is_intersection`, mark types, successors/predecessors and left/right neighbours, plus pedestrian crossings and drivable areas. This maps nearly 1:1 onto Lanelet2 lanelets.
  3. trajdata (Ivanovic et al., NeurIPS D&B 2023, https://arxiv.org/abs/2307.13924). Its **INTERACTION loader already parses Lanelet2 maps** into a unified `VectorMap` and also supports AV2, WOMD and nuPlan. Its INTERACTION splits include a `test_conditional` track.
  4. ScenarioNet (Li et al. 2023, https://arxiv.org/abs/2306.12241) and UniTraj provide unified scenario formats with converters into MTR/AutoBot-style inputs.
  5. FZI's Lanelet2 ML-converter branch (Immel et al. 2024, https://arxiv.org/abs/2407.17409) generates training data from Lanelet2 maps for map-learning tasks.
- Traffic-light states must be attached to lane segments. AV2 has no dynamic traffic-light channel, while WOMD does, so AV2-pretrained models (QCNet, SIMPL) **do not consume traffic-light state** without architectural additions. This is a material limitation for a light-controlled Tokyo map.
- Estimated converter effort: a few days, given the trajdata INTERACTION code as reference (**analysis estimate**).

**Compute.**
- QCNet AV2 training needs about 160 GB of GPU memory in aggregate. Fine-tuning on 21k windows with one 24 GB GPU and a smaller batch is feasible.
- HiVT-64 runs about 35-40 min per epoch on one 2080 Ti for AV1's 200k+ sequences. On AWSIM-scale data this would be a few minutes per epoch.
- Inference: SIMPL, HiVT and QCNet are single-pass multi-agent, in the tens of milliseconds on a GPU (SIMPL/QCNet exact latencies **UNVERIFIED**). MotionLM-style autoregressive sampling costs about 20-140 ms per replica for 16-256 rollouts. Evaluating N candidate ego responses × S samples multiplies that cost. This matters under a supervisor deadline.

---

## Analysis for our supervisor (ANALYSIS, not cited fact)

### What a scene-centric learned model could offer that CV/CTRV/map_based_prediction cannot

Baseline being compared against: Autoware's `map_based_prediction` follows lanelets at constant speed, with optional lane-change paths, and does not use traffic-light state or a lead vehicle (per the Autoware docs, https://autowarefoundation.github.io/autoware.universe/pr-2609/perception/map_based_prediction — a doc build for one PR; the current main-branch page is not verified).

1. **Longitudinal anticipation from context.** A learned model can predict that an NPC will decelerate for a red or amber light, for a slowing lead car, or before a turn. Constant-speed lane following cannot. For risk this is the single biggest gap: rear-end and intersection conflicts depend on *speed profiles*, not on paths.
2. **Ego-conditioned reactions (counterfactuals).** With teacher-forcing (SMART/MotionLM style) or query-conditioning (Scene Transformer/Tolstaya/DTPP style), each candidate response gets its *own* scene future. Example: "if ego stops hard now, does the follower stop in time?" A non-reactive predictor gives the same scene future for every candidate. It therefore systematically under-rates rear-end risk for "stop" and over-rates conflict for "slow and keep lane". This is the capability that most directly serves "choose the least disruptive safe response".
3. **Joint, scene-consistent futures.** Sampling consistent multi-agent rollouts gives a proper distribution over (ego × scene) overlap. Products of marginals miscount correlated events, such as two cars both yielding.
4. **Calibrated multimodality.** At intersections, mode probabilities can be conformally calibrated (Lindemann/Muthali/Chakraborty) into risk bounds with coverage guarantees. Rule-based maneuver probabilities have no such calibration path unless one is built separately.
5. **Prediction horizon of 6-8 s.** Lane-following plus constant speed already covers the *path* well. The learned model's horizon advantage comes from the speed profile (point 1).
6. **A single learned "world model" for both ego and scene,** if the ego surrogate (EKF+MPC) and the scene model are rolled together. Evidence from the project's own ST-GAT, and from AD-MLP and "Ego status", says the ego part should stay physics/surrogate-based.

### Which advantages are measurable in AWSIM with rule-based NPCs

- **NPCs are a known, low-entropy policy.** They follow lanes, obey lights and keep a gap to the lead vehicle. Their true future is nearly a deterministic function of (lane graph, light phase, lead-vehicle state). That makes a **hand-written "lane-following + IDM-like gap keeping + traffic-light stop" predictor essentially the oracle generative model.** A learned model can at best *learn to imitate it*. Against that baseline, any learned advantage on nominal data is likely to be **small or unmeasurable**. Against raw CV or `map_based_prediction` (no lights, no lead-vehicle reaction), a learned model *will* look better. But the honest comparison is against the rule-aware baseline, and that baseline is cheap to build.
- **Reactions to the ego exist only as far as the NPC rule reacts.** AWSIM NPCs keep distance to *a lead vehicle*. If ego brakes and an NPC follows ego in-lane, the follower brakes, and a learned conditional model could capture that. But an IDM-style rule *also* captures it exactly. The learned model's marginal value would come only from imperfect knowledge of NPC parameters, which can be fitted in minutes from 6 h of bags.
- **Multimodality is limited.** Rule-based NPCs pick routes at intersections, possibly at random. That is the one place a learned model adds information beyond a rule: a calibrated route-choice prior. A rule baseline can match it with empirical turn frequencies per lanelet.
- **Domain mismatch hurts fine-tuned public models.** AV2/WOMD priors encode human behaviour (creeping, rolling stops, assertive merges) that AWSIM NPCs never show. A fine-tuned model is likely to be *less* accurate than the rule baseline near lights and stop lines until the human priors are trained out.
- **Fault-time robustness is a liability, not an asset.** During IMU or LiDAR faults the perceived objects and ego pose are corrupted coherently. The literature (Zhang 2022, Bahari 2022, Xu 2024, CausalAgents) suggests learned predictors degrade more unpredictably than simple models under input corruption. A supervisor that uses a learned scene model during a fault therefore needs a monitor of the predictor (Farid 2022; Chakraborty 2025) or must fall back to physics/rule prediction. This is measurable in the project's setup, and it is arguably a *contribution*: "how does the scene model degrade under the faults we inject, and does the risk estimate remain calibrated?"

### Scenario properties needed to make a learned-model advantage measurable

1. **Behavioural entropy in NPCs.** Randomised desired speeds, gaps, reaction times and route choices, stochastic lane changes or cut-ins, and some rule violations (amber-light runners, rolling stops). With this, a single deterministic rule is no longer the oracle and multimodality matters.
2. **Ego-induced interaction.** Scenarios where the candidate responses *change* NPC behaviour:
   - a close follower when ego stops;
   - an NPC merging behind or in front of a slowing ego;
   - an unprotected turn where an oncoming NPC yields or not depending on ego speed.

   Without these, conditional prediction is untestable.
3. **Long-horizon consequences (≥ 5 s) that depend on speed profiles,** for example a fault onset 4-6 s before a signalised intersection, so that light-aware longitudinal prediction changes the chosen response.
4. **Ground-truth counterfactuals.** The simulator can replay the same seed with different ego responses. This gives the *true* reaction of NPCs to each candidate, so one can measure, per candidate, whether risk rankings by learned-conditional, rule-reactive and non-reactive predictors agree with ground-truth outcomes. That is a response-selection metric, not minADE, and it is the metric the dissertation's "consequence is the headline" stance needs.
5. **A non-rule traffic source** (optional, strongest). This could be a replay of real-data scenarios such as INTERACTION/AV2 tracks re-anchored on an imported map, or human-driven NPCs. It is the only way to show an advantage that a rule-based oracle cannot match.

### Recommendation (analysis)

- Build the **rule-aware reactive baseline first**: lane-following + IDM gap keeping + traffic-light stopping, fitted to the AWSIM bags. Treat it as the scene model to beat.
- Then evaluate one learned joint/conditional model against it on (a) nominal accuracy, (b) counterfactual response ranking with ground-truth replays, and (c) degradation under injected faults.
- The expected outcome in unmodified AWSIM is a tie on (a) and (b) and a loss on (c). The thesis-relevant result may well be that "a rule-reactive scene model + calibration suffices when traffic is rule-based, and the learned model's value is conditional on behavioural entropy that rule-based sims lack". That is a defensible negative or bounded finding, consistent with the project's ST-GAT result.

---

## References

All arXiv entries below were checked against the arXiv export API (title, first author, date). The venue comes from the arXiv comment, the CVF/PMLR page or the GitHub README unless marked.

1. Anderson, C. et al. "A Kinematic Model for Trajectory Prediction in General Highway Scenarios." arXiv 2021. https://arxiv.org/abs/2103.16673
2. Bahari, M. et al. "Vehicle Trajectory Prediction Works, but Not Everywhere." CVPR 2022. https://arxiv.org/abs/2112.03909
3. Binny, A. E. et al. "Who Moved My Distribution? Conformal Prediction for Interactive Multi-Agent Systems." arXiv 2025. https://arxiv.org/abs/2511.11567
4. Cao, Y. et al. "Robust Trajectory Prediction against Adversarial Attacks." CoRL 2022. https://arxiv.org/abs/2208.00094
5. Chakraborty, K. et al. "Safety Evaluation of Motion Plans Using Trajectory Predictors as Forward Reachable Set Estimators." arXiv 2025. https://arxiv.org/abs/2507.22389
6. Chang, M.-F. et al. "Argoverse: 3D Tracking and Forecasting with Rich Maps." CVPR 2019. https://arxiv.org/abs/1911.02620
7. Cheng, J. et al. "Forecast-MAE: Self-supervised Pre-training for Motion Forecasting with Masked Autoencoders." ICCV 2023. https://arxiv.org/abs/2308.09882
8. Cui, A. et al. "LookOut: Diverse Multi-Future Prediction and Planning for Self-Driving." ICCV 2021 (venue from memory). https://arxiv.org/abs/2101.06547
9. Dauner, D. et al. "Parting with Misconceptions about Learning-based Vehicle Motion Planning." CoRL 2023. https://arxiv.org/abs/2306.07962
10. de Haan, P. et al. "Causal Confusion in Imitation Learning." NeurIPS 2019. https://arxiv.org/abs/1905.11979
11. Dixit, A. et al. "Adaptive Conformal Prediction for Motion Planning among Dynamic Agents." L4DC 2023 (venue from memory). https://arxiv.org/abs/2212.00278
12. Ettinger, S. et al. "Large Scale Interactive Motion Forecasting for Autonomous Driving: The Waymo Open Motion Dataset." ICCV 2021. https://arxiv.org/abs/2104.10133
13. Farid, A. et al. "Task-Relevant Failure Detection for Trajectory Predictors in Autonomous Vehicles." CoRL 2022 (PMLR 205). https://arxiv.org/abs/2207.12380
14. Feng, L. et al. "UniTraj: A Unified Framework for Scalable Vehicle Trajectory Prediction." ECCV 2024. https://arxiv.org/abs/2403.15098
15. Fisac, J. F. et al. "Probabilistically Safe Robot Planning with Confidence-Based Human Predictions." RSS 2018. https://arxiv.org/abs/1806.00109
16. Gao, J. et al. "VectorNet: Encoding HD Maps and Agent Dynamics from Vectorized Representation." CVPR 2020. https://arxiv.org/abs/2005.04259
17. Gu, X. et al. "Producing and Leveraging Online Map Uncertainty in Trajectory Prediction." CVPR 2024. https://arxiv.org/abs/2403.16439
18. Gulino, C. et al. "Waymax: An Accelerated, Data-Driven Simulator for Large-Scale Autonomous Driving Research." NeurIPS D&B 2023 (venue from memory). https://arxiv.org/abs/2310.08710
19. Hagedorn, S. et al. "The Integration of Prediction and Planning in Deep Learning Automated Driving Systems: A Review" (v1 title "Rethinking Integration..."). arXiv 2023. https://arxiv.org/abs/2308.05731
20. Houston, J. et al. "One Thousand and One Hours: Self-driving Motion Prediction Dataset." CoRL 2020. https://arxiv.org/abs/2006.14480
21. Huang, H. et al. "CUQDS: Conformal Uncertainty Quantification under Distribution Shift for Trajectory Prediction." AAAI 2025. https://arxiv.org/abs/2406.12100
22. Huang, Z. et al. "Differentiable Integrated Motion Prediction and Planning with Learnable Cost Function for Autonomous Driving (DIPP)." IEEE TNNLS (venue from memory). https://arxiv.org/abs/2207.10422
23. Huang, Z. et al. "GameFormer: Game-theoretic Modeling and Learning of Transformer-based Interactive Prediction and Planning for Autonomous Driving." ICCV 2023. https://arxiv.org/abs/2303.05760
24. Huang, Z. et al. "DTPP: Differentiable Joint Conditional Prediction and Cost Evaluation for Tree Policy Planning in Autonomous Driving." ICRA 2024. https://arxiv.org/abs/2310.05885
25. Immel, F. et al. "Generation of Training Data from HD Maps in the Lanelet2 Framework." arXiv 2024. https://arxiv.org/abs/2407.17409
26. Ivanovic, B. & Pavone, M. "Injecting Planning-Awareness into Prediction and Detection Evaluation." IV 2022 (venue from memory). https://arxiv.org/abs/2110.03270
27. Ivanovic, B. et al. "Propagating State Uncertainty Through Trajectory Forecasting." ICRA 2022. https://arxiv.org/abs/2110.03267
28. Ivanovic, B. et al. "trajdata: A Unified Interface to Multiple Human Trajectory Datasets." NeurIPS D&B 2023 (venue from memory). https://arxiv.org/abs/2307.13924 ; code https://github.com/NVlabs/trajdata
29. Jasour, A. et al. "Fast Nonlinear Risk Assessment for Autonomous Vehicles Using Learned Conditional Probabilistic Models of Agent Futures." Autonomous Robots. https://arxiv.org/abs/2109.09975
30. Khandelwal, S. et al. "What-If Motion Prediction for Autonomous Driving." arXiv 2020. https://arxiv.org/abs/2008.10587
31. Lan, Z. et al. "SEPT: Towards Efficient Scene Representation Learning for Motion Prediction." ICLR 2024 (venue from memory). https://arxiv.org/abs/2309.15289
32. Lekeufack, J. et al. "Conformal Decision Theory: Safe Autonomous Decisions from Imperfect Predictions." arXiv 2023. https://arxiv.org/abs/2310.05921
33. Li, Q. et al. "ScenarioNet: Open-Source Platform for Large-Scale Traffic Scenario Simulation and Modeling." NeurIPS D&B 2023 (venue from memory). https://arxiv.org/abs/2306.12241
34. Li, Z. et al. "Is Ego Status All You Need for Open-Loop End-to-End Autonomous Driving?" CVPR 2024. https://arxiv.org/abs/2312.03031
35. Liang, M. et al. "Learning Lane Graph Representations for Motion Forecasting (LaneGCN)." ECCV 2020. https://arxiv.org/abs/2007.13732
36. Lindemann, L. et al. "Safe Planning in Dynamic Environments using Conformal Prediction." IEEE RA-L 8(8), 2023. https://arxiv.org/abs/2210.10254
37. Liu, H. et al. "Reasoning Multi-Agent Behavioral Topology for Interactive Autonomous Driving (BeTop)." NeurIPS 2024 (venue from memory). https://arxiv.org/abs/2409.18031
38. Luo, W. et al. "JFP: Joint Future Prediction with Interactive Multi-Agent Modeling for Autonomous Driving." CoRL 2022 (PMLR 205:1457-1467). https://arxiv.org/abs/2212.08710
39. Mercat, J. et al. "Kinematic Single Vehicle Trajectory Prediction Baselines and Applications with the NGSIM Dataset." arXiv 2019. https://arxiv.org/abs/1908.11472
40. Montali, N. et al. "The Waymo Open Sim Agents Challenge." NeurIPS 2023 D&B. https://arxiv.org/abs/2305.12032
41. Muthali, A. et al. "Multi-Agent Reachability Calibration with Conformal Prediction." CDC 2023 (venue from memory). https://arxiv.org/abs/2304.00432
42. Nakamura, K. & Bansal, S. "Online Update of Safety Assurances Using Confidence-Based Predictions." ICRA 2023 (venue from memory). https://arxiv.org/abs/2210.01199
43. Nayakanti, N. et al. "Wayformer: Motion Forecasting via Simple & Efficient Attention Networks." ICRA 2023 (venue from memory). https://arxiv.org/abs/2207.05844
44. Ngiam, J. et al. "Scene Transformer: A Unified Architecture for Predicting Multiple Agent Trajectories." ICLR 2022. https://arxiv.org/abs/2106.08417
45. Nishimura, H. et al. "RAP: Risk-Aware Prediction for Robust Planning." CoRL 2022. https://arxiv.org/abs/2210.01368
46. Philion, J. et al. "Trajeglish: Traffic Modeling as Next-Token Prediction." ICLR 2024. https://arxiv.org/abs/2312.04535
47. Poggenhans, F. et al. "Lanelet2: A High-Definition Map Framework for the Future of Automated Driving." ITSC 2018. https://doi.org/10.1109/ITSC.2018.8569929
48. Rempe, D. et al. "Generating Useful Accident-Prone Driving Scenarios via a Learned Traffic Prior (STRIVE)." CVPR 2022. https://arxiv.org/abs/2112.05077
49. Rhinehart, N. et al. "PRECOG: PREdiction Conditioned On Goals in Visual Multi-Agent Settings." ICCV 2019. https://arxiv.org/abs/1905.01296
50. Rhinehart, N. et al. "Contingencies from Observations: Tractable Contingency Planning with Learned Behavior Models." ICRA 2021. https://arxiv.org/abs/2104.10558
51. Roelofs, R. et al. "CausalAgents: A Robustness Benchmark for Motion Forecasting using Causal Relationships." arXiv 2022. https://arxiv.org/abs/2207.03586
52. Salzmann, T. et al. "Trajectron++: Dynamically-Feasible Trajectory Forecasting With Heterogeneous Data." ECCV 2020. https://arxiv.org/abs/2001.03093
53. Schöller, C. et al. "What the Constant Velocity Model Can Teach Us About Pedestrian Motion Prediction." IEEE RA-L 2020. https://arxiv.org/abs/1903.07933
54. Seff, A. et al. "MotionLM: Multi-Agent Motion Forecasting as Language Modeling." ICCV 2023. https://arxiv.org/abs/2309.16534
55. Shalev-Shwartz, S. et al. "On a Formal Model of Safe and Scalable Self-driving Cars (RSS)." arXiv 2017. https://arxiv.org/abs/1708.06374
56. Shi, S. et al. "Motion Transformer with Global Intention Localization and Local Movement Refinement (MTR)." NeurIPS 2022. https://arxiv.org/abs/2209.13508 ; code https://github.com/sshaoshuai/MTR
57. Shi, S. et al. "MTR++: Multi-Agent Motion Prediction with Symmetric Scene Modeling and Guided Intention Querying." TPAMI 2024. https://arxiv.org/abs/2306.17770
58. Song, H. et al. "PiP: Planning-informed Trajectory Prediction for Autonomous Driving." ECCV 2020. https://arxiv.org/abs/2003.11476
59. Stankevičiūtė, K. et al. "Conformal Time-series Forecasting." NeurIPS 2021. https://proceedings.neurips.cc/paper/2021/hash/312f1ba2a72318edaaa995a67835fad5-Abstract.html
60. Sun, Q. et al. "M2I: From Factored Marginal Trajectory Prediction to Interactive Prediction." CVPR 2022. https://arxiv.org/abs/2202.11884
61. Tang, C. et al. "Interventional Behavior Prediction: Avoiding Overly Confident Anticipation in Interactive Prediction." arXiv 2022 (IROS 2022 per memory, **venue UNVERIFIED**). https://arxiv.org/abs/2204.08665
62. Tolstaya, E. et al. "Identifying Driver Interactions via Conditional Behavior Prediction." ICRA 2021. https://arxiv.org/abs/2104.09959
63. Wang, A. et al. "Fast Risk Assessment for Autonomous Vehicles Using Learned Models of Agent Futures." RSS 2020. https://arxiv.org/abs/2005.13458
64. Weng, E. et al. "Joint Metrics Matter: A Better Standard for Trajectory Forecasting." ICCV 2023. https://arxiv.org/abs/2305.06292
65. Wilson, B. et al. "Argoverse 2: Next Generation Datasets for Self-Driving Perception and Forecasting." NeurIPS 2021 D&B (published 2023 on arXiv). https://arxiv.org/abs/2301.00493
66. Wu, W. et al. "SMART: Scalable Multi-agent Real-time Motion Generation via Next-token Prediction." NeurIPS 2024. https://arxiv.org/abs/2405.15677 ; code https://github.com/rainmaker22/SMART
67. Xu, Y. et al. "Towards Motion Forecasting with Real-World Perception Inputs: Are End-to-End Approaches Competitive?" ICRA 2024. https://arxiv.org/abs/2306.09281
68. Ye, L. et al. "Improving the Generalizability of Trajectory Prediction Models with Frenet-Based Domain Normalization." ICRA 2023. https://arxiv.org/abs/2305.17965
69. Yuan, Y. et al. "AgentFormer: Agent-Aware Transformers for Socio-Temporal Multi-Agent Forecasting." ICCV 2021. https://arxiv.org/abs/2103.14023
70. Zhai, J.-T. et al. "Rethinking the Open-Loop Evaluation of End-to-End Autonomous Driving in nuScenes (AD-MLP)." arXiv 2023. https://arxiv.org/abs/2305.10430
71. Zhang, B. et al. "DeMo: Decoupling Motion Forecasting into Directional Intentions and Dynamic States." NeurIPS 2024. https://arxiv.org/abs/2410.05982
72. Zhang, L. et al. "SIMPL: A Simple and Efficient Multi-agent Motion Prediction Baseline for Autonomous Driving." IEEE RA-L 2024. https://arxiv.org/abs/2402.02519 ; code https://github.com/HKUST-Aerial-Robotics/SIMPL
73. Zhang, Q. et al. "On Adversarial Robustness of Trajectory Prediction for Autonomous Vehicles." CVPR 2022. https://arxiv.org/abs/2201.05057
74. Zhang, Z. et al. "Real-Time Motion Prediction via Heterogeneous Polyline Transformer with Relative Pose Encoding (HPTR)." NeurIPS 2023. https://arxiv.org/abs/2310.12970
75. Zhou, Y., Lindemann, L. & Sesia, M. "Conformalized Adaptive Forecasting of Heterogeneous Trajectories." ICML 2024 (venue from memory). https://arxiv.org/abs/2402.09623
76. Zhou, Z. et al. "HiVT: Hierarchical Vector Transformer for Multi-Agent Motion Prediction." CVPR 2022. https://openaccess.thecvf.com/content/CVPR2022/html/Zhou_HiVT_Hierarchical_Vector_Transformer_for_Multi-Agent_Motion_Prediction_CVPR_2022_paper.html ; code https://github.com/ZikangZhou/HiVT
77. Zhou, Z. et al. "Query-Centric Trajectory Prediction (QCNet)." CVPR 2023. https://openaccess.thecvf.com/content/CVPR2023/papers/Zhou_Query-Centric_Trajectory_Prediction_CVPR_2023_paper.pdf ; code https://github.com/ZikangZhou/QCNet
78. Zhou, Z. et al. "QCNeXt: A Next-Generation Framework For Joint Multi-Agent Trajectory Prediction." Tech. report 2023. https://arxiv.org/abs/2306.10508
79. Zhan, W. et al. "INTERACTION Dataset: An INTERnational, Adversarial and Cooperative moTION Dataset in Interactive Driving Scenarios with Semantic Maps." arXiv 2019. https://arxiv.org/abs/1910.03088
80. Autoware `map_based_prediction` documentation (PR doc build). https://autowarefoundation.github.io/autoware.universe/pr-2609/perception/map_based_prediction (current main-branch page **UNVERIFIED**)
81. Argoverse 2 map API (lane segment schema). https://github.com/argoverse/av2-api/blob/main/src/av2/map/lane_segment.py
82. Koschi, M. & Althoff, M. Set-based prediction of traffic participants considering occlusions and traffic rules. IEEE T-IV 2020. **UNVERIFIED (URL/DOI not checked)**
