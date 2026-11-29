# VOI grasp benchmark on 30 frozen layouts

**Full VOI succeeded on 23/30 layouts and random NBV on 21/30.** Full VOI alone succeeded on 5 layouts and random NBV alone on 3. The paired success difference was +6.7 percentage points (95% CI -10.0 to +26.7). The clean-success difference was -13.3 points, and the mean task-time difference was +1.84 s (95% CI -1.36 to +5.43).

All 90 attempts are included. Each stage contains 15 layouts and 45 trials. Each arm occupied each trial position five times per stage. Across both stages, each of the six arm orders occurred five times.

Algorithm commit `85fa80b055a7be2be05410d28323a05be754eca2`.

## All-attempt outcomes and timing

Binary outcomes show count out of 30 and percentage. Other rows show means unless labeled median. The last two columns give historical observations matched on pair number, case ID, and backend seed. A dash marks a field absent from the historical trial export.

| Metric | voi_g4_full | voi_g4 | random_nbv | Historical lazy_g4 | Historical random_nbv |
|---|---:|---:|---:|---:|---:|
| Task success | 23/30 (76.7%) | 19/30 (63.3%) | 21/30 (70.0%) | 16/30 (53.3%) | 19/30 (63.3%) |
| Clean task success | 9/30 (30.0%) | 12/30 (40.0%) | 13/30 (43.3%) | 10/30 (33.3%) | 10/30 (33.3%) |
| Physical pickup | 23/30 (76.7%) | 19/30 (63.3%) | 21/30 (70.0%) | — | — |
| Part success | 23/30 (76.7%) | 19/30 (63.3%) | 21/30 (70.0%) | — | — |
| Task time (s) | 22.187 | 23.418 | 20.350 | 18.542 | 19.717 |
| Median task time (s) | 17.568 | 19.942 | 18.946 | 16.297 | 18.224 |
| Search time (s) | 14.648 | 17.255 | 12.595 | — | — |
| Grasp time (s) | 7.539 | 6.163 | 7.754 | — | — |
| Observation travel (cm) | 84.551 | 107.263 | 69.654 | 75.368 | 66.424 |
| Observation moves | 2.667 | 2.833 | 2.367 | 2.300 | 2.500 |
| View MoveIt calls | 2.733 | 2.833 | 2.533 | 2.333 | 2.700 |
| View ordering (s) | 0.200 | 0.214 | 0.000 | 0.474 | 0.000 |
| View frames | 26.900 | 32.767 | 24.833 | 25.900 | 25.700 |
| Screen drop | 2/30 (6.7%) | 0/30 (0.0%) | 1/30 (3.3%) | 0/30 (0.0%) | 0/30 (0.0%) |

Task time is search plus grasp execution. An attempt that never entered grasp execution contributes zero grasp seconds. Observation travel is the measured camera path. Moves count executed observation trajectories. View MoveIt calls count IK-solved view planning attempts. Screen drop counts layouts where any occluder center fell over 10 cm below the table during an active phase.

## Task failures

- **voi_g4_full** had 7 task failures (maximum_decisions (1), maximum_observations (4), observed_transit_unresolved (1), pregrasp_execution_failed (1)).
- **voi_g4** had 11 task failures (approach_execution_failed (1), candidate_recovery_time_limit (1), maximum_observations (6), observed_transit_unresolved (2), pregrasp_execution_failed (1)).
- **random_nbv** had 9 task failures (failed (3), maximum_observations (1), observed_transit_unresolved (5)).

## Paired differences

Each difference is the first arm minus the second. Intervals are pointwise percentile 95% intervals from 40,000 resamples of the same 30 layout pairs with replacement (seed 271202). Binary differences are percentage points. Other differences use the original units. The median row subtracts the two arm medians in each resample. Wins, losses, and ties compare individual layouts, using higher success or lower time, travel, planning effort, frame count, and drop incidence.

### voi_g4_full minus random_nbv

| Metric | Difference | Paired 95% CI | Wins / losses / ties |
|---|---:|---:|---:|
| Task success (pp) | +6.667 | -10.000 to +26.667 | 5 / 3 / 22 |
| Clean task success (pp) | -13.333 | -26.667 to -3.333 | 0 / 4 / 26 |
| Physical pickup (pp) | +6.667 | -10.000 to +26.667 | 5 / 3 / 22 |
| Part success (pp) | +6.667 | -10.000 to +26.667 | 5 / 3 / 22 |
| Task time (s) | +1.838 | -1.361 to +5.433 | 18 / 12 / 0 |
| Median task time (s) | -1.378 | -4.268 to +2.728 | 18 / 12 / 0 |
| Search time (s) | +2.053 | -1.082 to +5.562 | 19 / 11 / 0 |
| Grasp time (s) | -0.215 | -1.708 to +1.305 | 12 / 14 / 4 |
| Observation travel (cm) | +14.897 | -7.827 to +39.959 | 20 / 10 / 0 |
| Observation moves | +0.300 | -0.233 to +0.867 | 8 / 10 / 12 |
| View MoveIt calls | +0.200 | -0.367 to +0.800 | 11 / 10 / 9 |
| View ordering (s) | +0.200 | +0.108 to +0.304 | 0 / 30 / 0 |
| View frames | +2.067 | -4.833 to +9.733 | 20 / 9 / 1 |
| Screen drop (pp) | +3.333 | +0.000 to +10.000 | 0 / 1 / 29 |

### voi_g4 minus random_nbv

| Metric | Difference | Paired 95% CI | Wins / losses / ties |
|---|---:|---:|---:|
| Task success (pp) | -6.667 | -23.333 to +10.000 | 3 / 5 / 22 |
| Clean task success (pp) | -3.333 | -16.667 to +10.000 | 2 / 3 / 25 |
| Physical pickup (pp) | -6.667 | -23.333 to +10.000 | 3 / 5 / 22 |
| Part success (pp) | -6.667 | -23.333 to +10.000 | 3 / 5 / 22 |
| Task time (s) | +3.068 | +0.159 to +6.502 | 9 / 21 / 0 |
| Median task time (s) | +0.996 | -1.175 to +3.023 | 9 / 21 / 0 |
| Search time (s) | +4.660 | +1.370 to +8.308 | 9 / 21 / 0 |
| Grasp time (s) | -1.591 | -3.561 to +0.285 | 13 / 14 / 3 |
| Observation travel (cm) | +37.609 | +3.738 to +88.205 | 15 / 15 / 0 |
| Observation moves | +0.467 | -0.133 to +1.100 | 8 / 10 / 12 |
| View MoveIt calls | +0.300 | -0.300 to +0.933 | 10 / 9 / 11 |
| View ordering (s) | +0.213 | +0.125 to +0.314 | 0 / 30 / 0 |
| View frames | +7.933 | +1.533 to +15.133 | 6 / 13 / 11 |
| Screen drop (pp) | -3.333 | -10.000 to +0.000 | 1 / 0 / 29 |

### voi_g4_full minus voi_g4

| Metric | Difference | Paired 95% CI | Wins / losses / ties |
|---|---:|---:|---:|
| Task success (pp) | +13.333 | +0.000 to +30.000 | 5 / 1 / 24 |
| Clean task success (pp) | -10.000 | -23.333 to +3.333 | 1 / 4 / 25 |
| Physical pickup (pp) | +13.333 | +0.000 to +30.000 | 5 / 1 / 24 |
| Part success (pp) | +13.333 | +0.000 to +30.000 | 5 / 1 / 24 |
| Task time (s) | -1.231 | -2.558 to +0.207 | 22 / 8 / 0 |
| Median task time (s) | -2.374 | -4.995 to +0.480 | 22 / 8 / 0 |
| Search time (s) | -2.607 | -4.236 to -0.970 | 25 / 5 / 0 |
| Grasp time (s) | +1.376 | +0.036 to +2.942 | 10 / 15 / 5 |
| Observation travel (cm) | -22.712 | -62.530 to +3.558 | 22 / 8 / 0 |
| Observation moves | -0.167 | -0.567 to +0.233 | 8 / 5 / 17 |
| View MoveIt calls | -0.100 | -0.533 to +0.333 | 7 / 5 / 18 |
| View ordering (s) | -0.014 | -0.046 to +0.021 | 20 / 10 / 0 |
| View frames | -5.867 | -8.233 to -3.233 | 24 / 2 / 4 |
| Screen drop (pp) | +6.667 | +0.000 to +16.667 | 0 / 2 / 28 |

## Audit and sources

- [stage1 strict results](stage1/strict_results.json) cover 45 trials, 45 reset checks, and 0 replayed rejection snapshots.
- [stage2 strict results](stage2/strict_results.json) cover 45 trials, 45 reset checks, and 0 replayed rejection snapshots.
- [Historical trial export](/home/liizi/task-motion-aware-active-grasping/baseline/view_comparison/lazy_random_200/trials.json)
