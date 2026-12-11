# PHM 2027 abstract draft

**Abstract deadline: Sunday, November 29, 2026** (no time zone given on the site). Drafted 2026-11-23.

## 1. Submission details

Sources: PHM Society email "One Week Left: PHM 2027 Abstract Submission Deadline is November 29" (2026-11-23), https://phm2027.phmsociety.org/submission-instructions/, https://phm2027.phmsociety.org/key-dates/, https://papers.phmsociety.org/index.php/phmconf/about/submissions.

- **Conference:** 19th Annual Conference of the PHM Society (PHM 2027), theme "Navigating the Future of PHM: Trustworthy AI for Resilient Systems".
- **Dates / place:** September 27–29, 2027, aboard the Queen Mary, Long Beach, California, USA (short courses September 25–26).
- **Key dates:** abstract Nov 29, 2026; abstract feedback Dec 13, 2026; full paper Apr 18, 2027; acceptance May 17, 2027 (authors needing visas) / Jun 13, 2027; final paper Aug 15, 2027.
- **Portal:** https://papers.phmsociety.org/index.php/phmconf (OJS). Choose "Technical Research", "Industry Experience", or "Initial Abstract" if unsure. The full paper is later uploaded as a *revision of the abstract submission*, not as a new submission.
- **Abstract rules (quoted):** "a single paragraph with a minimum of 300 words"; "self-contained; without abbreviations, footnotes, references, or mathematical equations"; "highlight the novel and critical contributions". No maximum is stated. Abstract submission is optional; abstracts get "brief constructive feedback" and are "not accepted or rejected at Abstract stage".
- **Not stated:** keyword requirement, title/author field rules, blind review. Full conference papers: 6–10 pages, PHM Society Word/LaTeX template, APA citations, CC BY 3.0 footnote.
- **Tracks:** Technical Research Papers or Industry Experience Papers. Also Special Invited Paper Sessions (one-page extended abstract) and a Doctoral Symposium (all dates "TBD").
- **Topics that fit** (from the call): *3. Trustworthy AI, Physics-Informed ML & Prognostic Methodologies*: "Probabilistic Prognostics, Bayesian Filtering, and Uncertainty Quantification"; "Multimodal Learning ... and Heterogeneous Sensor Fusion". *4. Systems Architecture, Assurance & Decision Support*: "Verification, Validation (V&V), Standards, and ... Safety Certification of AI in PHM"; "Adaptive Control, Fault-Tolerant Control, and Real-Time Fault Accommodation"; "Digital Twins". *1. Application domains*: "Autonomous Swarms, Robotics ..." is the nearest; no ground-vehicle autonomy topic is listed.

## 2. Draft (v2, 2026-11-23: less technical, fewer numbers; PDF: `phm2027_abstract.pdf`)

**Title:** Knowing a Fault Exists versus Knowing It Needs Action: Separating Detection from Safety Prognosis in Autonomous Vehicle Health Monitoring

**Authors:** Kalpit Vadnerkar and Pierluigi Pisu, Clemson University, Clemson, South Carolina, USA

**Abstract** (369 words; single paragraph, no abbreviations, equations or references):

Runtime monitors for autonomous vehicles typically answer a single question, whether something is wrong, and leave open the question that decides the response: will the fault lead to an unsafe outcome, and how soon? Many faults degrade the vehicle's internal state without ever threatening safety, while others lead to a hazard within seconds, and treating both the same way either triggers unnecessary interventions or delays necessary ones. This work presents a layered health monitoring framework that separates fault detection from safety prognosis. The first layer uses a graph neural network, trained only on nominal driving, that forecasts the vehicle's near-term motion from its map and scene context. Deviations between the forecast and the observed behavior are converted into calibrated statistical evidence through conformal prediction and accumulated over time, giving an early detector with a controlled false-alarm rate that requires no examples of faulty behavior. The second layer turns detection into a prognosis of safety. It estimates how far the vehicle's believed position and heading have drifted from reality, projects the forecast onto the estimated true state, and evaluates the probability that the vehicle will leave the drivable area within the next few seconds. The framework is evaluated in a high-fidelity simulation of an open-source autonomous driving software stack under injected inertial sensor faults of several types and severities. In preliminary results, the detection layer typically flags faults well before any hazard develops, and the safety layer anticipates every road departure several seconds in advance, while remaining largely silent on faults that corrupt the state estimate but never endanger the vehicle. Simpler alternatives that forecast without correcting for the estimated state error, or that correct it by dead reckoning alone, miss a substantial share of departures. These results suggest that detection and response should be treated as distinct outputs of a health management system: calibrated detection provides early, statistically grounded warning that the vehicle's state cannot be fully trusted, while predictive safety assessment determines whether, and how urgently, that warning requires action. Ongoing work extends the evaluation to perception faults and a broader range of driving scenarios, with the aim of providing a practical basis for graded fault responses in autonomous vehicles, from continued operation under monitoring to minimal-risk maneuvers.

**Keywords** (not required by the call; for the paper template): runtime safety monitoring; autonomous vehicles; conformal prediction; sensor fault detection; prognostics of safety; graph neural networks

### Where each claim comes from (v1 had exact numbers; v2 states them qualitatively)
- Lead times, alarm shares, baseline misses: `experiments/analysis/h30_30_ego6/layer2_envelope_nov22_final/fault_summary.json` (24 IMU trials, 2026-11-22 data) and `docs/findings.md` §4.
- 6 episodes/h, Bonferroni, 1% threshold: `docs/findings.md` §4 and `docs/architecture.md`.
- 5° switch, NDT lock gate: `docs/findings.md` §4 ("2b projection", "Fix A").
- Benchmark: `experiments/analysis/model_safety_benchmark/benchmark_table.md`, rows `ego_v6_nov22` (PASS) and `bbox_v1_nov22` (FAIL).

## 3. Choices and open questions

1. **Track:** Technical Research is the fit (new method and experiments in simulation). "Initial Abstract" is the fallback if you're unsure. The Doctoral Symposium has its own call with dates still TBD, so this abstract doesn't commit you either way.
2. **Authors:** Kalpit Vadnerkar and Pierluigi Pisu (decided 2026-11-23).
3. **"12 departures" vs 14:** `fault_summary.json` has departure times for 14 trials. The two extra ones are imu_bias_003/goal_007 t1 and t3, which are 5 cm grazes at a corner that nominal driving passes with only +5 cm of margin (findings §4). The abstract follows your count of 12 (bias_008 ×3, scale ×3, stuck ×6). The envelope also caught both grazes (3.3 s and 3.8 s). Say "12 departures plus 2 marginal grazes" if a reviewer would ask.
4. **Harmless-fault envelope alarm: 11%, not ~7%.** Of the non-departure bias trials, the envelope alarms 0–6% of the fault time on all but one: imu_bias_003/goal_007/t2, a tight corner, at 11%. Because the docs win here, the abstract says "at most 11 percent". Change it to "at most 6 percent on all but one trial" if you'd rather. Also, "Layer 1 ≈98%" holds for the bias trials only. On harmless scale/goal_012 Layer 1 is in alarm 14–22%, so the abstract limits the 98% claim to bias faults.
5. **A stronger contrast you could add:** on harmless bias_008/goal_012 the uncorrected envelope alarms 54–55% of the fault time and dead reckoning 57–60%, against 1–6% for the full envelope. Left out for length.
6. **Proper names vs the "no abbreviations" rule:** "AWSIM", "Autoware", "lidar" and "p-value" are kept as names or common words. NDT, IMU, ST-GAT, CUSUM and kNN are spelled out or paraphrased.
7. **Length:** 506 words. The call sets only a 300-word minimum. If you want something shorter, the predictor-benchmark sentence and the closing sentence are the easiest cuts.
8. **Paper split:** CLAUDE.md plans Paper 1 = Layer 1, Paper 2 = Layer 2. This abstract covers both, with the Layer 2 response as the contribution. Decide whether PHM 2027 is "Paper 2" or a combined paper.
9. **Deadline time zone** isn't stated. Assume the end of Nov 29 in US time but don't count on that, and submit by Nov 28 to be safe.
