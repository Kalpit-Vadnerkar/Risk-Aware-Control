# Hazard labeller on nominal traffic (proxy actors)

Each vehicle the tracker followed >= 3 s and that came within 15 m of the ego, scored as if it were the scripted actor (tracked pose + size). Fault-free drives: no collision is expected; "manifested" here is ordinary car following (stopped behind a car at a light counts as blocked).

- proxy actors: 34; tiers: {'injected': 33, 'manifested': 1}
- collisions: 0
- min gap: min 0.48 m, p5 0.50, median 6.69
- min TTC (closing, in corridor): n 2, min 0.98 s, p5 1.08, median 1.98
- blocked > 10 s: 0

- min front gap (ahead in corridor): n 4, min 6.04 m
- peak ego decel while a proxy was near: max 2.9 m/s^2

| goal | trial | track s | shape | tier | min gap m | min front gap m | min TTC s | blocked s | peak decel |
|---|---|---|---|---|---|---|---|---|---|
| goal_007 | t3 | 32 | 4.1x1.9 | injected | 0.48 | None | None | 0.0 | 1.7 |
| goal_007 | t1 | 59 | 4.1x2.0 | injected | 0.50 | None | None | 0.0 | 2.2 |
| goal_007 | t1 | 5 | 9.2x2.9 | injected | 0.50 | None | None | 0.0 | 2.0 |
| goal_012 | t2 | 19 | 4.7x2.0 | injected | 0.69 | 6.036345858966696 | None | 0.0 | 0.0 |
| goal_007 | t1 | 25 | 9.4x2.8 | injected | 0.76 | 28.100695983133637 | None | 0.0 | 2.2 |
| goal_007 | t1 | 22 | 4.8x2.1 | injected | 0.86 | None | None | 0.0 | 2.9 |
| goal_012 | t3 | 184 | 4.2x2.0 | injected | 0.88 | None | None | 0.0 | 1.8 |
| goal_007 | t3 | 8 | 4.6x2.0 | injected | 0.94 | None | None | 0.0 | 0.1 |
| goal_012 | t3 | 12 | 4.3x1.9 | injected | 3.33 | None | None | 0.0 | 0.0 |
| goal_007 | t1 | 27 | 4.8x2.1 | injected | 3.40 | None | None | 0.0 | 1.2 |
| goal_012 | t1 | 12 | 4.8x2.1 | injected | 3.60 | None | None | 0.0 | 0.2 |
| goal_007 | t2 | 8 | 8.9x2.9 | manifested | 4.25 | 9.505824764855477 | 0.98 | 0.0 | 0.9 |
| goal_012 | t1 | 5 | 8.6x2.9 | injected | 4.39 | None | None | 0.0 | 0.0 |
| goal_012 | t3 | 8 | 4.2x1.9 | injected | 4.53 | None | None | 0.0 | 0.0 |
| goal_012 | t1 | 7 | 4.9x1.9 | injected | 4.98 | None | None | 0.0 | 1.0 |
| goal_007 | t1 | 7 | 5.2x2.1 | injected | 6.57 | None | None | 0.0 | 1.1 |
| goal_012 | t1 | 11 | 4.5x2.0 | injected | 6.66 | 6.678539544114852 | 2.98 | 0.0 | 1.0 |
| goal_007 | t2 | 7 | 3.9x1.8 | injected | 6.72 | None | None | 0.0 | 0.0 |
| goal_007 | t3 | 6 | 4.5x1.9 | injected | 7.40 | None | None | 0.0 | 1.0 |
| goal_007 | t2 | 7 | 4.3x1.9 | injected | 7.42 | None | None | 0.0 | 1.3 |
| goal_012 | t2 | 5 | 8.9x2.9 | injected | 7.43 | None | None | 0.0 | 0.0 |
| goal_007 | t1 | 5 | 4.3x1.9 | injected | 7.43 | None | None | 0.0 | 0.9 |
| goal_012 | t3 | 5 | 5.1x2.1 | injected | 7.67 | None | None | 0.0 | 0.0 |
| goal_012 | t3 | 8 | 4.8x2.0 | injected | 7.93 | None | None | 0.0 | 1.1 |
| goal_012 | t3 | 12 | 4.3x1.9 | injected | 8.28 | None | None | 0.0 | 1.2 |
