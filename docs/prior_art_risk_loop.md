# Prior art and citations for the risk loop (2026-12-08)

An independent check (a separate agent with web search) went through every equation and rule in
the lecture "Risk to Response, Step by Step". The full reference list, with DOIs, is in the lecture's
"What is borrowed, and what is new" chapter. Check DOIs against the publisher before a paper.

| Item | Status | Cite |
|---|---|---|
| Kinematic bicycle model (rear axle), understeer factor D(v) | textbook | Rajamani 2012; Gillespie 1992; Paden et al. 2016; Kong et al. 2015 |
| Frenet path coordinates, small-offset approx., a_y ≈ v²(κ + d'') | textbook | Micaelli & Samson 1993; Werling et al. 2010 |
| Speed profile + lateral profile split | known | Kant & Zucker 1986 (path-velocity decomposition); Werling 2010 |
| Cubic Hermite blend sized by peak lateral acceleration | textbook / adapted | Nelson 1989; Papadimitriou & Tomizuka 2003. Note: cubic gives a curvature step at the ends; quintic (Werling) or Autoware's constant-jerk shift lines avoid it |
| Lattice of candidates, min-cost safe member | known | Werling 2010; Ziegler & Stiller 2009; McNaughton et al. 2011; Pivtoraiko et al. 2009; Urmson et al. 2008 |
| Separating-axis gap (lower bound on distance) | textbook | Gottschalk, Lin, Manocha 1996 |
| Terminal can-still-stop tail | known (ours is a heuristic, not a guarantee) | Fraichard & Asama 2004; Magdici & Althoff 2016; Pek & Althoff 2021; RSS 2017 |
| Minimal-intervention supervisor | known concept, adapted | Sha 2001; Bak et al. 2009; Wabersich & Zeilinger 2021; Ames et al. 2019; Leung et al. 2020; Pek et al. 2020; Hsu, Hu, Fisac 2024 |
| Defer / confirm / urgent rules | adapted; defer test looks new | Tamke et al. 2011; Brännström et al. 2010, 2014; Hillenbrand et al. 2006 |
| Disruption cost, comfort levels 1.5 / 4 m/s² | design choice; levels need a source or "chosen" | Bae et al. 2019 (comfort thresholds ~0.9-2 m/s²) |
| v3 error models, parity residuals ("witnesses"), BIC, ΔBIC = 10 | textbook / adapted | Gertler 1998; Isermann 2006; Schwarz 1978; Kass & Raftery 1995 |
| Constant-velocity baseline | known | Schöller et al. 2020 |
| Counterfactual intervention audit | known method; "pre-empted" class looks new | Schwall et al. 2020 (Waymo); Hillenbrand 2006 |

Candidate contributions (each to be positioned against the works named):
1. Always-on supervisor that only edits a production planner's own trajectory, with a graded
   least-disruptive lattice, handback and deference to the planner's MRM; auditable decisions.
   Compare Pek et al. 2020/2021, Leung et al. 2020, Simplex, Wabersich & Zeilinger 2021, RSS,
   Hsu et al. 2024.
2. Take-over logic (defer while a no-more-costly response stays safe one cycle later; urgent
   engage). Compare Tamke 2011, Brännström 2010/2014, Hillenbrand 2006.
3. Sensor-fault and scene hypotheses in one safety check: designed, not yet code. Compare
   multiple-model estimation (Magill 1965; Maybeck) and FDI (Isermann; Gertler).
4. Evaluation: the onset oracle; the "pre-empted" audit class.

Not verified: Wong; Maybeck; ISO 2631-1; Ericson 2005; IDM; Argoverse 2 / Waymo Open Motion
papers; Autoware default values. Bae et al. 2019 first author's initial differs between sources
(I. Bae vs Y. Bae): check.
