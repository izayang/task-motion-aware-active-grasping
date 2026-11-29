# Untouched-HeldOut-50 grasp benchmark

**Full VOI succeeded on 37/50 layouts and random NBV on 35/50.** Full VOI alone succeeded on 7 layouts and random NBV alone on 5. The paired success difference was +4.0 percentage points (95% CI -10.0 to +18.0). The interval includes zero, leaving the direction of the strict-success difference uncertain. The clean-success difference was +0.0 points (95% CI -12.0 to +12.0), and the mean task-time difference was -0.13 s (95% CI -1.31 to +1.06).

All 100 attempts are included. Pairs 31–80 are the untouched held-out cohort. Stage 1 covered pairs 31–55 (12 VOI-first, 13 random-first). Stage 2 covered pairs 56–80 (13 VOI-first, 12 random-first).

Algorithm commit `19ce90ae4597e7a0df397a45e6e347c1bd5fc86f`.

## All-attempt outcomes and timing

Strict task success requires a terminal pickup, the required part contact, and the requested approach direction. Clean task success additionally requires zero recorded incidental contact in active phases. Binary outcomes show count out of 50 and percentage. Other rows show means unless labeled median. The last two columns give historical observations matched on pair number, case ID, and backend seed. A dash marks a field absent from the historical trial export.

| Metric | voi_g4_full | random_nbv | Historical lazy_g4 | Historical random_nbv |
|---|---:|---:|---:|---:|
| Task success | 37/50 (74.0%) | 35/50 (70.0%) | 36/50 (72.0%) | 38/50 (76.0%) |
| Clean task success | 12/50 (24.0%) | 12/50 (24.0%) | 12/50 (24.0%) | 13/50 (26.0%) |
| Physical pickup | 37/50 (74.0%) | 35/50 (70.0%) | — | — |
| Part success | 37/50 (74.0%) | 35/50 (70.0%) | — | — |
| Task time (s) | 18.717 | 18.846 | 18.944 | 19.429 |
| Median task time (s) | 16.437 | 17.877 | 18.057 | 19.315 |
| Search time (s) | 10.500 | 11.023 | — | — |
| Grasp time (s) | 8.217 | 7.824 | — | — |
| Observation travel (cm) | 55.118 | 57.315 | 56.351 | 59.888 |
| Observation moves | 1.740 | 2.080 | 1.760 | 2.200 |
| View MoveIt calls | 1.800 | 2.200 | 1.920 | 2.380 |
| View ordering (s) | 0.104 | 0.000 | 0.344 | 0.000 |
| View frames | 18.820 | 21.420 | 20.700 | 22.700 |
| Screen drop | 3/50 (6.0%) | 3/50 (6.0%) | 1/50 (2.0%) | 0/50 (0.0%) |

Task time is search plus grasp execution. An attempt that never entered grasp execution contributes zero grasp seconds. Observation travel is the measured camera path. Moves count executed observation trajectories. View MoveIt calls count IK-solved view planning attempts. Screen drop counts layouts where any occluder center fell over 10 cm below the table during an active phase.

## Task failures

- **voi_g4_full** had 13 task failures (approach_execution_failed (3), candidate_recovery_time_limit (3), failed (3), maximum_observations (1), observed_transit_unresolved (1), pregrasp_execution_failed (2)).
- **random_nbv** had 15 task failures (approach_execution_failed (2), failed (4), maximum_observations (1), observed_transit_unresolved (6), pregrasp_execution_failed (2)).

## View revisits and long trials

| Arm | Repeated destinations | Destinations within tabu thresholds | Trials reaching 80 frames | 90th percentile task time (s) | Longest task (s) |
|---|---:|---:|---:|---:|---:|
| voi_g4_full | 0 | 0 | 1 | 26.79 | 31.99 |
| random_nbv | 0 | 1 | 1 | 23.95 | 30.21 |

Revisit counts compare consecutive commanded destination poses in each trial. The proximity thresholds are 7.5 cm and 22°. Task-time percentiles include all attempts.

## Paired differences

Each difference is the first arm minus the second. Intervals are pointwise percentile 95% intervals from 40,000 resamples of the same 50 layout pairs with replacement (seed 271202). Binary differences are percentage points. Other differences use the original units. The median row subtracts the two arm medians in each resample. Wins, losses, and ties compare individual layouts, using higher success or lower time, travel, planning effort, frame count, and drop incidence.

### voi_g4_full minus random_nbv

| Metric | Difference | Paired 95% CI | Wins / losses / ties |
|---|---:|---:|---:|
| Task success (pp) | +4.000 | -10.000 to +18.000 | 7 / 5 / 38 |
| Clean task success (pp) | +0.000 | -12.000 to +12.000 | 5 / 5 / 40 |
| Physical pickup (pp) | +4.000 | -10.000 to +18.000 | 7 / 5 / 38 |
| Part success (pp) | +4.000 | -10.000 to +18.000 | 7 / 5 / 38 |
| Task time (s) | -0.129 | -1.310 to +1.058 | 34 / 16 / 0 |
| Median task time (s) | -1.440 | -2.756 to +0.663 | 34 / 16 / 0 |
| Search time (s) | -0.523 | -1.748 to +0.727 | 34 / 16 / 0 |
| Grasp time (s) | +0.393 | -0.821 to +1.690 | 21 / 26 / 3 |
| Observation travel (cm) | -2.197 | -11.857 to +8.044 | 33 / 17 / 0 |
| Observation moves | -0.340 | -0.640 to -0.020 | 25 / 7 / 18 |
| View MoveIt calls | -0.400 | -0.740 to -0.060 | 24 / 8 / 18 |
| View ordering (s) | +0.104 | +0.067 to +0.149 | 0 / 50 / 0 |
| View frames | -2.600 | -5.100 to -0.180 | 34 / 15 / 1 |
| Screen drop (pp) | +0.000 | -8.000 to +8.000 | 2 / 2 / 46 |

### voi_g4_full minus historical lazy_g4

| Metric | Difference | Paired 95% CI | Wins / losses / ties |
|---|---:|---:|---:|
| Task success (pp) | +2.000 | -12.000 to +16.000 | 6 / 5 / 39 |
| Clean task success (pp) | +0.000 | -12.000 to +12.000 | 5 / 5 / 40 |
| Task time (s) | -0.227 | -1.377 to +0.948 | 32 / 18 / 0 |
| Median task time (s) | -1.620 | -2.793 to +0.481 | 32 / 18 / 0 |
| Observation travel (cm) | -1.232 | -8.477 to +7.209 | 32 / 18 / 0 |
| Observation moves | -0.020 | -0.240 to +0.220 | 10 / 6 / 34 |
| View MoveIt calls | -0.120 | -0.400 to +0.160 | 12 / 6 / 32 |
| View ordering (s) | -0.240 | -0.311 to -0.178 | 48 / 2 / 0 |
| View frames | -1.880 | -3.420 to -0.260 | 35 / 13 / 2 |
| Screen drop (pp) | +4.000 | -4.000 to +12.000 | 1 / 3 / 46 |

### voi_g4_full minus historical random_nbv

| Metric | Difference | Paired 95% CI | Wins / losses / ties |
|---|---:|---:|---:|
| Task success (pp) | -2.000 | -14.000 to +10.000 | 4 / 5 / 41 |
| Clean task success (pp) | -2.000 | -12.000 to +8.000 | 3 / 4 / 43 |
| Task time (s) | -0.711 | -1.883 to +0.454 | 34 / 16 / 0 |
| Median task time (s) | -2.879 | -4.064 to -0.824 | 34 / 16 / 0 |
| Observation travel (cm) | -4.770 | -14.294 to +5.612 | 34 / 16 / 0 |
| Observation moves | -0.460 | -0.780 to -0.140 | 24 / 6 / 20 |
| View MoveIt calls | -0.580 | -0.920 to -0.240 | 26 / 7 / 17 |
| View ordering (s) | +0.104 | +0.067 to +0.149 | 0 / 50 / 0 |
| View frames | -3.880 | -6.080 to -1.880 | 35 / 11 / 4 |
| Screen drop (pp) | +6.000 | +0.000 to +14.000 | 0 / 3 / 47 |

On the 30 layouts where both current arms succeeded, mean task time was 16.45 s for full VOI and 17.87 s for random NBV. This timing comparison is conditional on both arms succeeding.

## Audit and sources

- [stage1 strict results](stage1/strict_results.json) cover 50 trials, 50 reset checks, and 0 replayed rejection snapshots.
  - voi_g4_full achieved 16/25 strict successes and 4/25 clean successes.
  - random_nbv achieved 17/25 strict successes and 3/25 clean successes.
- [stage2 strict results](stage2/strict_results.json) cover 50 trials, 50 reset checks, and 0 replayed rejection snapshots.
  - voi_g4_full achieved 21/25 strict successes and 8/25 clean successes.
  - random_nbv achieved 18/25 strict successes and 9/25 clean successes.
- [Frozen layout and counterbalance check](registration_check.txt)
- [Four development-case diagnostic results](../voi_v3_2_diag4/diagnostic_report.md)
- [Historical trial export](/home/liizi/task-motion-aware-active-grasping/baseline/view_comparison/lazy_random_200/trials.json)
