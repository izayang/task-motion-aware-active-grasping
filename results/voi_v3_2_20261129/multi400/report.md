# Full benchmark · multi400

400 of 400 scenes completed in both arms (800 audited attempts). Last completed stage `to_400`.

## 1. Physical pickup on matched scenes

Each method contributes one attempt per completed case ID. Time is search plus grasp execution. Time and motion summaries use each method’s physical pickups. A dash marks an empty sample. Post-entry loss counts attempts that entered execution and failed to pick up the target.

| Method | Pickup (95% Wilson CI) | Mean time (s) | Median (s) | P90 (s) | Observation travel (m) | Total joint motion (rad) | Entered execution | Post-entry loss |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Geometry NBV | 303/400 (75.75%) [71.32%, 79.69%] | 19.656 | 18.679 | 25.120 | 0.447 | 4.196 | 335/400 | 32 |
| Task region NBV | 297/400 (74.25%) [69.75%, 78.29%] | 19.660 | 18.852 | 24.689 | 0.444 | 4.044 | 345/400 | 48 |
| Original coupled policy | 301/400 (75.25%) [70.79%, 79.23%] | 19.541 | 18.684 | 24.017 | 0.435 | 4.066 | 350/400 | 49 |
| Focused (default) | 321/400 (80.25%) [76.07%, 83.86%] | 19.403 | 18.678 | 24.514 | 0.429 | 4.155 | 352/400 | 31 |
| Same-batch Random-NBV | 305/400 (76.25%) [71.84%, 80.16%] | 18.639 | 17.864 | 23.276 | 0.486 | 4.393 | 343/400 | 38 |
| ActiveGrasp v3.2 (VOI-TAMP) | 321/400 (80.25%) [76.07%, 83.86%] | 17.595 | 16.388 | 24.178 | 0.414 | 3.938 | 374/400 | 53 |

### Scene-paired pickup comparisons

Differences are VOI minus the comparator. Pointwise 95% percentile intervals use 40,000 scene-paired resamples with seed 271202. Time differences use scenes where both methods picked up the target. Lower time wins.

| Comparator | Pickup Δ (pp) [95% CI] | Pickup W / L / T | Joint pickups | Mean time Δ (s) [95% CI] | Time W / L / T |
| --- | --- | --- | --- | --- | --- |
| Focused (default) | +0.00 [-4.50, +4.50] | 41 / 41 / 318 | 280 | -2.21 [-2.58, -1.82] | 223 / 57 / 0 |
| Same-batch Random-NBV | +4.00 [-0.25, +8.25] | 46 / 30 / 324 | 275 | -1.72 [-2.17, -1.27] | 208 / 67 / 0 |

Subgroup cells give pickup count / mean successful time in seconds.

### Object

| Group | Scenes | Geometry NBV | Task region NBV | Original coupled policy | Focused (default) | Same-batch Random-NBV | ActiveGrasp v3.2 (VOI-TAMP) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 006_mustard_bottle | 80 | 58 / 18.14 | 50 / 18.50 | 57 / 18.99 | 63 / 19.42 | 55 / 17.76 | 61 / 17.39 |
| 025_mug | 80 | 61 / 19.88 | 62 / 19.54 | 59 / 20.01 | 59 / 19.11 | 57 / 19.16 | 58 / 17.34 |
| 040_large_marker | 80 | 64 / 18.41 | 68 / 18.99 | 65 / 18.83 | 72 / 18.96 | 71 / 17.77 | 68 / 16.71 |
| 043_phillips_screwdriver | 80 | 67 / 19.64 | 66 / 19.70 | 67 / 18.82 | 68 / 18.47 | 70 / 18.30 | 72 / 16.97 |
| polyhaven_wooden_spoon | 80 | 53 / 22.58 | 51 / 21.78 | 53 / 21.39 | 59 / 21.28 | 52 / 20.63 | 62 / 19.73 |

### Part task

| Group | Scenes | Geometry NBV | Task region NBV | Original coupled policy | Focused (default) | Same-batch Random-NBV | ActiveGrasp v3.2 (VOI-TAMP) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Wooden spoon/Spoon bowl only | 40 | 15 / 25.73 | 11 / 24.25 | 17 / 24.15 | 20 / 23.03 | 15 / 22.71 | 24 / 23.67 |
| Wooden spoon/Spoon handle only | 40 | 38 / 21.34 | 40 / 21.11 | 36 / 20.08 | 39 / 20.39 | 37 / 19.79 | 38 / 17.24 |
| Mug/Mug handle | 40 | 21 / 25.39 | 22 / 24.88 | 19 / 25.75 | 19 / 23.41 | 18 / 23.98 | 18 / 22.75 |
| Mug/Mug body | 40 | 40 / 16.99 | 40 / 16.60 | 40 / 17.29 | 40 / 17.08 | 39 / 16.94 | 40 / 14.91 |
| Bottle/Cap and nozzle only | 40 | 39 / 17.42 | 37 / 17.49 | 38 / 18.05 | 38 / 18.11 | 36 / 16.73 | 38 / 16.07 |
| Bottle/Bottle body only | 40 | 19 / 19.62 | 13 / 21.38 | 19 / 20.88 | 25 / 21.43 | 19 / 19.71 | 23 / 19.56 |
| Large marker/Marker cap only | 40 | 27 / 19.29 | 33 / 19.92 | 31 / 20.43 | 33 / 20.31 | 33 / 18.66 | 35 / 17.73 |
| Large marker/Marker body only | 40 | 37 / 17.77 | 35 / 18.11 | 34 / 17.37 | 39 / 17.82 | 38 / 17.01 | 33 / 15.62 |
| Screwdriver/Handle only | 40 | 40 / 18.89 | 39 / 18.62 | 38 / 18.10 | 40 / 17.53 | 39 / 17.67 | 39 / 15.32 |
| Screwdriver/Metal shaft and tip | 40 | 27 / 20.74 | 27 / 21.28 | 29 / 19.77 | 28 / 19.81 | 31 / 19.10 | 33 / 18.92 |

### Occlusion band

| Group | Scenes | Geometry NBV | Task region NBV | Original coupled policy | Focused (default) | Same-batch Random-NBV | ActiveGrasp v3.2 (VOI-TAMP) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| heavy | 134 | 98 / 20.51 | 94 / 20.20 | 95 / 20.01 | 109 / 20.20 | 103 / 18.93 | 111 / 17.87 |
| light | 133 | 102 / 19.01 | 102 / 18.86 | 102 / 18.84 | 106 / 18.68 | 101 / 18.37 | 104 / 16.82 |
| moderate | 133 | 103 / 19.49 | 101 / 19.96 | 104 / 19.80 | 106 / 19.30 | 101 / 18.62 | 106 / 18.06 |

### Obstacle count

| Group | Scenes | Geometry NBV | Task region NBV | Original coupled policy | Focused (default) | Same-batch Random-NBV | ActiveGrasp v3.2 (VOI-TAMP) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 2 | 200 | 158 / 19.55 | 151 / 19.37 | 157 / 19.30 | 159 / 19.15 | 155 / 18.32 | 149 / 17.03 |
| 3 | 200 | 145 / 19.77 | 146 / 19.96 | 144 / 19.80 | 162 / 19.65 | 150 / 18.97 | 172 / 18.08 |

## 2. Strict physical audit

All-attempt means include failures and zero grasp time before entry. Strict task success requires pickup, allowed-part contact and the requested direction. Clean success additionally requires zero incidental active-phase contacts. Screen drop records an occluder center over 10 cm below the table. View MoveIt calls count IK-solved view planning attempts. Differences use percentage points for rates. Wins favor higher success and lower time, motion, planning effort or failure incidence.

| Metric | VOI-TAMP | Random-NBV | Δ [paired 95% CI] | W / L / T |
| --- | --- | --- | --- | --- |
| Task success | 319/400 (79.8%) | 304/400 (76.0%) | +3.75 [-0.50, +8.00] | 46 / 31 / 323 |
| Clean task success | 104/400 (26.0%) | 121/400 (30.2%) | -4.25 [-8.25, -0.25] | 24 / 41 / 335 |
| Physical pickup | 321/400 (80.2%) | 305/400 (76.2%) | +4.00 [-0.25, +8.25] | 46 / 30 / 324 |
| Part success | 319/400 (79.8%) | 304/400 (76.0%) | +3.75 [-0.50, +8.00] | 46 / 31 / 323 |
| Task time (s) | 18.149 | 18.447 | -0.30 [-0.85, +0.26] | 260 / 140 / 0 |
| Median task time (s) | 16.804 | 17.789 | -0.98 [-1.59, -0.39] | 260 / 140 / 0 |
| Search time (s) | 9.504 | 10.404 | -0.90 [-1.34, -0.47] | 299 / 101 / 0 |
| Grasp time (s) | 8.645 | 8.043 | +0.60 [+0.21, +1.00] | 164 / 216 / 20 |
| Observation travel (cm) | 50.181 | 54.360 | -4.18 [-7.42, -0.81] | 281 / 119 / 0 |
| Observation moves | 1.643 | 1.930 | -0.29 [-0.40, -0.18] | 157 / 56 / 187 |
| View MoveIt calls | 1.702 | 2.030 | -0.33 [-0.45, -0.20] | 164 / 59 / 177 |
| View ordering (s) | 0.082 | 0.000 | +0.08 [+0.07, +0.09] | 0 / 400 / 0 |
| View frames | 17.832 | 21.360 | -3.53 [-4.54, -2.56] | 306 / 74 / 20 |
| Screen drop | 15/400 (3.8%) | 10/400 (2.5%) | +1.25 [-0.75, +3.25] | 6 / 11 / 383 |
| Jointly successful task time (s), n=273 | 16.79 | 18.49 | -1.70 [-2.15, -1.25] | 206 / 67 / 0 |
| Failure · approach_execution_failed | 17/400 | 6/400 | +2.75 [+0.75, +5.00] | 4 / 15 / 381 |
| Failure · candidate_recovery_time_limit | 11/400 | 0/400 | +2.75 [+1.25, +4.50] | 0 / 11 / 389 |
| Failure · failed | 19/400 | 16/400 | +0.75 [-2.00, +3.50] | 14 / 17 / 369 |
| Failure · maximum_observations | 7/400 | 10/400 | -0.75 [-2.00, +0.25] | 4 / 1 / 395 |
| Failure · observed_transit_unresolved | 8/400 | 47/400 | -9.75 [-13.00, -6.50] | 43 / 4 / 353 |
| Failure · part_contact_mismatch | 2/400 | 1/400 | +0.25 [-0.50, +1.25] | 1 / 2 / 397 |
| Failure · pregrasp_execution_failed | 17/400 | 12/400 | +1.25 [-0.75, +3.50] | 7 / 12 / 381 |
| Failure · retreat_replan_failed | 0/400 | 2/400 | -0.50 [-1.25, +0.00] | 2 / 0 / 398 |
| Failure · terminal_pickup_failed | 0/400 | 2/400 | -0.50 [-1.25, +0.00] | 2 / 0 / 398 |

![Physical pickups and strict outcomes](comparison_multi400.png)

Registration alternates the first arm in frozen suite order (200 scenes per order). VOI-first / Random-first counts by family across the registered schedule are 043_phillips_screwdriver 37/43, 006_mustard_bottle 38/42, 025_mug 35/45, polyhaven_wooden_spoon 46/34, 040_large_marker 44/36.
