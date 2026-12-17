# Lazy-G4 and random views on 200 new layouts

[Protocol](protocol.md) · [Trial data](trials.json) · [Full summary](result.json)

Both methods use all 200 attempts. Each difference is Lazy-G4 minus Random-NBV.

![Task success, clean success and time](comparison.png)

| Metric | Lazy-G4 | Random-NBV | Difference | Paired 95% CI by layout | 95% CI by source cluster |
|---|---:|---:|---:|---:|---:|
| Task success (%) | 72.50 | 72.50 | +0.00 | -6.00 to +6.00 | -6.42 to +6.57 |
| Clean success (%) | 30.50 | 30.50 | +0.00 | -5.00 to +5.00 | -4.63 to +4.52 |
| Total time (s) | 19.61 | 19.66 | -0.06 | -0.88 to +0.82 | -1.00 to +0.94 |
| Camera travel (cm) | 65.16 | 61.83 | +3.33 | -3.56 to +10.21 | -3.79 to +10.74 |
| View ranking (s) | 0.39 | 0.00 | +0.39 | +0.34 to +0.45 | +0.32 to +0.47 |
| Candidate planning (s) | 0.14 | 0.15 | -0.01 | -0.02 to +0.01 | -0.03 to +0.01 |
| Camera trajectory (s) | 7.69 | 7.57 | +0.12 | -0.49 to +0.81 | -0.54 to +0.89 |
| Grasp execution (s) | 7.59 | 7.94 | -0.35 | -0.97 to +0.28 | -1.01 to +0.29 |
| Camera motion (simulated s) | 7.29 | 7.10 | +0.19 | -0.36 to +0.81 | -0.41 to +0.89 |
| Gripper motion (simulated s) | 5.57 | 5.94 | -0.37 | -0.88 to +0.16 | -0.91 to +0.17 |
| MoveIt calls per trial for view selection | 1.99 | 2.31 | -0.32 | -0.52 to -0.09 | -0.52 to -0.08 |
| Mean reposition requests | 1.85 | 2.19 | -0.34 | -0.49 to -0.19 | -0.50 to -0.19 |
| Mean frames | 22.08 | 22.55 | -0.47 | -1.86 to +0.93 | -1.91 to +0.98 |
| Off-table proxy (%) | 1.50 | 1.00 | +0.50 | -1.00 to +2.50 | -1.07 to +2.20 |

## Direction-constrained trials (53 pairs)

- lazy_g4 completed 37/53, mean time 20.88 s, camera travel 78.7 cm.
- random_nbv completed 38/53, mean time 20.75 s, camera travel 69.1 cm.

## Success with both methods (125 pairs)

- lazy_g4 completed 125/125, mean time 18.28 s, camera travel 48.5 cm.
- random_nbv completed 125/125, mean time 18.94 s, camera travel 51.1 cm.

## Successful and failed trials by method

- lazy_g4 success · 145 attempts, mean total time 18.81 s.
- lazy_g4 failure · 55 attempts, mean total time 21.70 s.
- random_nbv success · 145 attempts, mean total time 19.51 s.
- random_nbv failure · 55 attempts, mean total time 20.07 s.

Ranking and candidate planning are timed separately. Grasp wall time includes control and waiting. Motion duration uses the 60 Hz physics log. Means by outcome and on shared successes are descriptive.
