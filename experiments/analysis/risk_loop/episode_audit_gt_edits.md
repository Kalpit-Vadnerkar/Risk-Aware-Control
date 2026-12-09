# Fault-free override episodes: needed or not (gt_edits)

21 episodes in 3.52 h (6.0 / h). gap_min 0.3 m. Realised = recorded ego vs the triggering agent's perceived track over the next 8 s.

| class | episodes | per hour | median predicted gap | median realised gap | agents |
|---|---|---|---|---|---|
| needed | 2 | 0.6 | -1.76 | -0.55 | {'car': 2} |
| pre-empted | 13 | 3.7 | -0.60 | 8.87 | {'car': 9, 'truck': 3, 'bus': 1} |
| precautionary | 4 | 1.1 | 0.25 | 0.36 | {'truck': 3, 'car': 1} |
| untracked | 2 | 0.6 | -2.95 | 26.82 | {'truck': 1, 'bus': 1} |

| trial | t0 | class | predicted | realised | agent | v0 | responses |
|---|---|---|---|---|---|---|---|
| goal_003__t2_20261122_001913 | 934.87 | needed | -1.9 | -0.05 | car | 6.51 | {'cap_d2': 3} |
| goal_003__t2_20261122_001913 | 1031.37 | pre-empted | -0.6 | 8.87 | car | 3.78 | {'shift-2.5': 5} |
| goal_005__t1_20261121_220825 | 909.03 | pre-empted | -0.2 | 0.85 | car | 4.49 | {'cap_d2': 3} |
| goal_005__t1_20261121_220825 | 1112.03 | precautionary | 0.26 | 0.39 | truck | 5.67 | {'shift-0.5': 5} |
| goal_005__t3_20261122_022510 | 2331.93 | precautionary | 0.24 | 0.34 | truck | 6.02 | {'shift-0.5': 5} |
| goal_006__t1_20261121_221328 | 1378.67 | pre-empted | -0.38 | 0.82 | car | 4.61 | {'shift-1.0': 7, 'swerve-0.5_stop': 1} |
| goal_007__t2_20261122_003749 | 2183.35 | untracked | -2.14 | 26.82 | truck | 5.89 | {'shift+3.0_cap_d2': 2, 'swerve+3.0_stop': 2} |
| goal_008__t2_20261122_004142 | 2522.07 | pre-empted | -0.91 | 46.95 | truck | 10.74 | {'estop': 5} |
| goal_010__t3_20261122_024954 | 386.32 | needed | -1.62 | -1.05 | car | 3.82 | {'cap_d2': 4, 'swerve-3.0_stop': 1} |
| goal_011__t2_20261122_011100 | 159.08 | pre-empted | -0.18 | 0.99 | car | 4.01 | {'shift+0.5': 1, 'shift+1.0': 9} |
| goal_012__t3_20261122_025809 | 919.92 | pre-empted | -1.8 | 32.71 | car | 6.47 | {'shift-2.5': 3} |
| goal_013__t1_20261121_232821 | 162.52 | precautionary | 0.14 | 0.93 | car | 6.1 | {'shift+0.5': 4} |
| goal_013__t3_20261122_030354 | 1208.62 | pre-empted | -1.73 | 25.44 | car | 6.08 | {'shift+2.5': 4} |
| goal_014__t2_20261122_012227 | 813.72 | pre-empted | -1.05 | 31.06 | car | 3.88 | {'shift+1.5': 5} |
| goal_014__t3_20261122_030553 | 1348.82 | precautionary | 0.27 | 0.31 | truck | 0.0 | {'shift+0.5': 6} |
| goal_016__t1_20261121_233522 | 566.75 | pre-empted | -0.12 | 17.14 | truck | 4.47 | {'shift-0.5': 2} |
| goal_018__t2_20261122_013417 | 1614.67 | pre-empted | -0.24 | 16.5 | car | 3.22 | {'shift+2.5': 5} |
| goal_019__t3_20261122_031830 | 2176.7 | pre-empted | -0.58 | 0.52 | truck | 7.71 | {'shift-1.0': 7} |
| goal_024__t1_20261122_015821 | 675.2 | pre-empted | -1.53 | 8.83 | car | 3.07 | {'shift-2.5': 4, 'shift-3.0': 3} |
| goal_026__t3_20261122_042948 | 822.28 | untracked | -3.75 | None | bus | 2.77 | {'cap_d2': 2} |
| goal_026__t3_20261122_042948 | 863.28 | pre-empted | -1.99 | 1.74 | bus | 8.42 | {'shift-2.5': 18, 'swerve-3.0_stop': 1, 'swerve-0.5': 1} |
