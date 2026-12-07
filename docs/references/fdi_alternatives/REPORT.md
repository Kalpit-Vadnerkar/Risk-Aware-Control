# Alternatives to v3 fault isolation / identification / prognosis — literature check

Date: 2026-12-07. Independent research agent (requested in the revision-notes review). Every
supporting source was downloaded into this directory (PDF + `.txt`; the PDFs are git-ignored,
copyright). Sources that could not be obtained are listed in §5 and are not used as support.

## 1. Verdict

**Nothing published is obviously better than v3.** In the literature's terms v3 is a
multi-hypothesis sliding-window generalized likelihood ratio (GLR) test: additive fault profiles
from a low-order basis (bias + ramp; cf. the polynomial/Legendre fault profiles in Törnqvist et al.
2005), maximum-likelihood change-time search, and a model-order penalty (BIC ≈ the non-Bayesian
counterpart of per-segment model choice in Fearnhead & Liu 2007). The alternatives either

- reduce to the same thing under linear-Gaussian assumptions (parity space, Gustafsson 2002;
  Kalman-filter banks / IMM / MMAE with augmented fault states),
- identify less (IMM with inflated-noise modes, Judalet et al. 2018; CUSUM; unknown-input /
  sliding-mode observers: no change time, no compact parametric shape for 60 s prognosis), or
- cost more for modest gain (BOCPD / Fearnhead–Liu, particle filters).

**Latency has a data floor.** Mean detection–isolation delay is bounded below by about
log(1/α)/I, α the false-isolation rate and I the minimum per-sample KL information between the true
hypothesis and its nearest rival (Tartakovsky 2021; Xie et al. 2021, citing Nikiforov 1995, Lai
2000). Faster computing helps only where compute, or the settling heuristic, is on the critical path.

**Multiple simultaneous faults:** sparse ℓ1 estimation (Gorinevsky, Boyd & Poll 2009) is the general
tool, but with 3 channels and 3 sensors some pairs are structurally confounded (a gyro bias and an
NDT heading drift give the same ramp in C; only K separates them, and K is contaminated if the
steering is faulty too). The cheapest honest extension: add pairwise hypotheses to the BIC/GLR
comparison and report non-isolability where the signature matrix is rank-deficient.

## 2. Candidates worth considering (improvements, not replacements)

### A. Sequential multi-hypothesis stopping rule (MSPRT / Nikiforov-type detection–isolation)
Keep one GLR statistic per hypothesis; isolate hypothesis i once it beats every rival by h and the
no-fault statistic by h0. First-order asymptotically optimal (minimum delay under false-alarm and
false-isolation constraints; Tartakovsky 2021, Xie et al. 2021). Mapping: S_s(t) = max over the
sensor's models of −½·BIC; decide s* when S_s* − max_{s≠s*} S_s ≥ h, i.e. replace "stable over time"
by a margin. v3's 10-BIC side margin already is such a margin. Gain: removes the settling dwell;
size must be measured. Cost ≈ 1 day. Risk: residuals are autocorrelated (dead reckoning, EKF
coupling) so likelihood gaps are overconfident — calibrate h on held-out data, all campaigns.
Files: `tartakovsky_2021_jointChangeDetectionIdentification.pdf`, `xie_2021_sequentialChangeDetectionReview.pdf`.

### B. Recursive computation
Windowed GLR with a known fault-profile basis is a whitened-residual projection (Törnqvist et al.
2005): per τ, update XᵀWX and XᵀWy by rank-1 terms instead of refitting. After isolation, a Kalman
filter on the parameter vector (zero process noise ≡ RLS ≡ WLS; small random walk to track) — the
augmented-state approach used for automotive yaw-rate / steering offset estimation (Berntorp & Di
Cairano 2018, 2019; Friedland's two-stage filter, background in Lu et al. 2016). Identical estimates,
only cheaper; worth it only if compute is on the critical path. Cost 1–2 days. Risk: a random-walk
parameter model can absorb the drift term; keep d(t−τ) explicit for prognosis.
Files: `tornqvist_2005_GLR_slidingWindows.pdf`, `berntorp_2018_…MERL-TR2018-092.pdf`, `berntorp_2019_…MERL-TR2018-181.pdf`, `lu_2016_stateUnknownInputEstimation.pdf`.

### C. Optional, not obviously better: Fearnhead & Liu 2007 / BOCPD
Exact online posterior over changepoints and per-segment model order (Adams & MacKay 2007 is the
run-length recursion). Would give calibrated weights for the futures instead of the hard 10-BIC cut;
no evidence of faster or more accurate isolation (BIC is its large-sample approximation). 3–5 days;
needs hazard and parameter priors; same overconfidence risk as A.
Files: `fearnhead_2007_onlineInferenceMultipleChangepoint.pdf`, `adams_2007_bayesianOnlineChangepoint.pdf`.

## 3. Rejected (one line each)
- IMM with inflated-noise modes (Judalet 2018, `judalet_2018_IMM_FDI_driveByWire.pdf`): fast isolation of yaw-rate/steering faults on a real vehicle, but no bias/drift/scale estimate → no prognosis or correction; hand-tuned Markov matrix.
- IMM/MMAE with augmented bias/ramp states: GLR in filter form (Willsky–Jones growing filter bank).
- Multiple-model hybrid KF + GLR (Pourbabaee 2015, `pourbabaee_2015_multipleModelHybridKF_GLR.pdf`): heavier, gas-turbine specific.
- Parity space / structured residuals (`gustafsson_2002_…parity.pdf`): C/K/Y already are parity relations; stochastic parity tests reduce to the same projection GLR.
- Unknown-input / sliding-mode observers (`zhang_2009_modelBasedFDI_vehicleChassis_ACC.pdf`, Lu 2016): more design effort, no change time, no compact parametric shape.
- CUSUM with known post-change parameters: magnitudes unknown; GLR-CUSUM is what v3 computes.
- Plain BOCPD: mean shifts in one series, not structured cross-channel regressors.
- Particle filters for offsets (Berntorp & Di Cairano): slow offset learning, not abrupt-fault isolation; costly.
- Sparse ℓ1 (`gorinevsky_2009_sparseFaultEstimation_DCpower.pdf`): no gain over enumeration with 3 sensors.
- Industrial yaw-rate monitoring (`ding_2005_yawRateSensorMonitoring.pdf`): detection only; context for the kinematic yaw-rate witness.
- Neural / data-driven classifiers: not interpretable, no error parameters.

## 4. Bibliography

### 4a. Downloaded (this directory)
- Adams R.P., MacKay D.J.C. (2007). Bayesian Online Changepoint Detection. arXiv:0710.3742.
- Fearnhead P., Liu Z. (2007). On-line inference for multiple changepoint problems. JRSS-B 69(4):589–605.
- Törnqvist D., Gustafsson F., Klein I. (2005). GLR tests for fault detection over sliding data windows. 16th IFAC World Congress.
- Gustafsson F. (2002). Stochastic fault diagnosability in parity spaces. 15th IFAC World Congress.
- Judalet V., Glaser S., Gruyer D., Mammar S. (2018). Fault Detection and Isolation via the Interacting Multiple Model Approach Applied to Drive-By-Wire Vehicles. Sensors 18(7):2332. doi:10.3390/s18072332.
- Pourbabaee B., Meskin N., Khorasani K. (2015). Sensor FDII Using Multiple Model-based Hybrid Kalman Filter for Gas Turbine Engines. arXiv:1505.02063.
- Tartakovsky A.G. (2021). An Asymptotic Theory of Joint Sequential Changepoint Detection and Identification for General Stochastic Models. IEEE Trans. Inf. Theory. arXiv:2102.01306.
- Xie L., Zou S., Xie Y., Veeravalli V.V. (2021). Sequential (Quickest) Change Detection: Classical Results and New Directions. IEEE JSAIT. arXiv:2104.04186.
- Zhang X., Pisu P. (2009). Model-based fault diagnosis for a vehicle chassis system. ACC 2009.
- Ding E.L., Massel T. (2005). A new concept for yaw rate sensor monitoring. 16th IFAC World Congress.
- Gorinevsky D., Boyd S., Poll S. (2009). Estimation of Faults in DC Electrical Power System. ACC 2009.
- Woodman O.J. (2007). An introduction to inertial navigation. Univ. Cambridge UCAM-CL-TR-696 (gyro bias, bias instability, scale factor, §3.2 — open source for the gyro error model).
- Lu P., van Kampen E.-J., de Visser C.C., Chu Q. (2016). Framework for state and unknown input estimation of linear time-varying systems. arXiv:1606.08090.
- Berntorp K., Di Cairano S. (2018). Offset and Noise Estimation of Automotive-Grade Sensors Using Adaptive Particle Filtering. ACC (MERL TR2018-092).
- Berntorp K., Di Cairano S. (2019). Noise-Statistics Learning of Automotive-Grade Sensors Using Adaptive Marginalized Particle Filtering. J. Dyn. Sys. Meas. Control (MERL TR2018-181).

### 4b. Standard citations (not downloaded; details from the agent's knowledge — verify DOI/ISBN with the publisher before use)
- Groves P.D. (2013). Principles of GNSS, Inertial, and Multisensor Integrated Navigation Systems, 2nd ed. Artech House.
- Titterton D.H., Weston J.L. (2004). Strapdown Inertial Navigation Technology, 2nd ed. IEE/AIAA.
- IEEE Std 952-1997 (superseded by 952-2020), Single-Axis Interferometric Fiber Optic Gyros.
- IEEE Std 1431-2004, Coriolis Vibratory Gyros.
- Isermann R. (2006). Fault-Diagnosis Systems. Springer. (abrupt/incipient/intermittent; additive/multiplicative faults)
- Isermann R., Ballé P. (1997). Trends in the application of model-based fault detection and diagnosis of technical processes. Control Eng. Practice 5(5):709–719.
- Isermann R. (2005). Model-based fault-detection and diagnosis – status and applications. Annu. Rev. Control 29(1):71–85.
- Gertler J.J. (1998). Fault Detection and Diagnosis in Engineering Systems. Marcel Dekker. (fault-signature matrices)
- Chen J., Patton R.J. (1999). Robust Model-Based Fault Diagnosis for Dynamic Systems. Kluwer.
- Basseville M., Nikiforov I.V. (1993). Detection of Abrupt Changes: Theory and Application. Prentice Hall.
- Willsky A.S., Jones H.L. (1976). A generalized likelihood ratio approach to the detection and estimation of jumps in linear systems. IEEE TAC 21(1):108–112.
- Willsky A.S. (1976). A survey of design methods for failure detection in dynamic systems. Automatica 12(6):601–611.
- Nikiforov I.V. (1995). A generalized change detection problem. IEEE TIT 41(1):171–187.
- Lai T.L. (2000). Sequential multiple hypothesis testing and efficient fault detection-isolation in stochastic systems. IEEE TIT 46(2):595–608.
- Baum C.W., Veeravalli V.V. (1994). A sequential procedure for multihypothesis testing. IEEE TIT 40(6):1994–2007.
- Gustafsson F. (2007). Statistical signal processing approaches to fault detection. Annu. Rev. Control 31(1):41–54.
- Gustafsson F. (2000). Adaptive Filtering and Change Detection. Wiley.
- Friedland B. (1969). Treatment of bias in recursive filtering. IEEE TAC 14(4):359–367.
- Zhang Y., Li X.R. (1998). Detection and diagnosis of sensor and actuator failures using IMM estimator. IEEE TAES 34(4):1293–1313.

What to cite for what: gyro error model b + d(t−τ) + c·ω → IEEE 952/1431, Groves ch. 4, Titterton &
Weston (Woodman 2007 open); abrupt/incipient, additive/multiplicative faults → Isermann 2006,
Isermann & Ballé 1997, Chen & Patton 1999; signature matrices → Gertler 1998; v3 as GLR →
Willsky & Jones 1976, Basseville & Nikiforov 1993, Törnqvist et al. 2005.

## 5. Not downloaded
Paywalled: Willsky & Jones 1976, Willsky 1976, Nikiforov 1995, Lai 2000, Baum & Veeravalli 1994,
Zhang & Li 1998, Friedland 1969, Isermann & Ballé 1997, all books/standards in 4b. Basseville &
Nikiforov (IRISA 403), Gustafsson 2007 (DNS failure), Isermann 2005 (connection reset), Roumeliotis
et al. 1998 MMAE fault ID on a mobile robot (TLS failure), Carl et al. 2012 IFAC SYSID GLR for abrupt
and ramp faults with onset estimation (timeout), Kiasi thesis U. Alberta GLR for bias/ramp faults with
closed-form fault time (403). The last two are the closest published analogues of v3 — fetch from a
university network for related work.
