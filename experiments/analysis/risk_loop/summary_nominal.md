# Risk loop on nominal drives (offline, fault-free)

78 trials, cycle 0.5 s, horizon 8.0 s, gap_min 0.3 m, override after 2 unsafe cycles. Every override here is a false intervention unless the drive really had a near miss.

| config | hours | follow unsafe (cycles) | actionable | override episodes | per hour | time overriding | responses (cycles) | trigger hypotheses | median episode s |
|---|---|---|---|---|---|---|---|---|---|
| aw | 3.52 | 797 (3.1 %) | 60 | 5 | 1.4 | 0.1 % | {'cap_d2': 18, 'estop': 8, 'follow': 3} | {'aw': 797} | 2.5 |
| aw_cv | 3.52 | 945 (3.7 %) | 110 | 13 | 3.7 | 0.2 % | {'cap_d2': 29, 'estop': 13, 'follow': 5, 'stop': 2} | {'cv': 254, 'aw': 691} | 1.5 |
| aw_cv_react | 3.52 | 182 (0.7 %) | 80 | 7 | 2.0 | 0.1 % | {'cap_d2': 19, 'estop': 7, 'follow': 2, 'stop': 1} | {'cv': 92, 'aw': 69, 'react': 21} | 1.0 |
| aw_cv_react_b3 | 3.52 | 232 (0.9 %) | 130 | 17 | 4.8 | 0.3 % | {'cap_d2': 58, 'estop': 8, 'follow': 2, 'stop': 1, 'cap_d4': 7} | {'cv': 89, 'aw': 66, 'brake': 56, 'react': 21} | 1.0 |
| aw_cv_react_b6 | 3.52 | 237 (0.9 %) | 136 | 14 | 4.0 | 0.3 % | {'cap_d2': 52, 'estop': 7, 'follow': 2, 'stop': 4, 'cap_d4': 6} | {'cv': 90, 'aw': 64, 'brake': 62, 'react': 21} | 1.75 |

## "Follow Autoware" ego prediction vs the real ego

| ahead | n | along-track error p50 / p90 / max abs (m) | cross-track p50 / p90 / max abs (m) | moving (v > 2) along p90 |
|---|---|---|---|---|
| 2 s | 25023 | 0.61 / 1.39 / 6.5 | 0.04 / 0.16 / 0.4 | 1.42 |
| 4 s | 24715 | 1.50 / 4.65 / 22.9 | 0.04 / 0.17 / 4.0 | 4.70 |
| 8 s | 24099 | 2.90 / 13.42 / 62.6 | 0.04 / 0.25 / 14.2 | 13.82 |
