# Fault-free override episodes: needed or not (gt_levers)

12 episodes in 3.52 h (3.4 / h). gap_min 0.3 m. Realised = recorded ego vs the triggering agent's perceived track over the next 8 s.

| class | episodes | per hour | median predicted gap | median realised gap | agents |
|---|---|---|---|---|---|
| needed | 2 | 0.6 | -1.76 | -0.55 | {'car': 2} |
| pre-empted | 6 | 1.7 | -0.29 | 0.92 | {'car': 3, 'truck': 2, 'bus': 1} |
| precautionary | 3 | 0.9 | 0.27 | 0.34 | {'truck': 3} |
| untracked | 1 | 0.3 | -3.75 | nan | {'bus': 1} |

| trial | t0 | class | predicted | realised | agent | v0 | responses |
|---|---|---|---|---|---|---|---|
| goal_003__t2_20261122_001913 | 934.87 | needed | -1.9 | -0.05 | car | 6.51 | {'cap_d2': 3} |
| goal_005__t1_20261121_220825 | 909.03 | pre-empted | -0.2 | 0.85 | car | 4.49 | {'cap_d2': 3} |
| goal_005__t1_20261121_220825 | 1111.53 | precautionary | 0.28 | 0.38 | truck | 5.41 | {'cap_d2': 3} |
| goal_005__t3_20261122_022510 | 2331.43 | precautionary | 0.26 | 0.34 | truck | 5.74 | {'cap_d2': 2} |
| goal_006__t1_20261121_221328 | 1374.17 | pre-empted | -0.37 | 0.83 | car | 8.38 | {'stop': 11, 'estop': 1} |
| goal_008__t2_20261122_004142 | 2522.07 | pre-empted | -0.91 | 46.95 | truck | 10.74 | {'estop': 5} |
| goal_010__t3_20261122_024954 | 386.32 | needed | -1.62 | -1.05 | car | 3.82 | {'cap_d2': 4} |
| goal_011__t2_20261122_011100 | 159.08 | pre-empted | -0.18 | 0.99 | car | 4.01 | {'cap_d2': 7} |
| goal_019__t3_20261122_031830 | 2173.2 | pre-empted | -0.12 | 0.62 | bus | 8.83 | {'cap_d4': 6, 'estop': 5} |
| goal_022__t3_20261122_032909 | 485.95 | precautionary | 0.27 | 0.3 | truck | 8.6 | {'cap_d2': 5} |
| goal_026__t3_20261122_042948 | 822.28 | untracked | -3.75 | None | bus | 2.77 | {'cap_d2': 2} |
| goal_026__t3_20261122_042948 | 870.28 | pre-empted | -1.63 | 1.76 | truck | 5.79 | {'estop': 3} |
