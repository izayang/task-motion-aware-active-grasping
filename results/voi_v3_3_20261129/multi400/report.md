# Full benchmark · multi400 · ActiveGrasp v3.3 (VOI-TAMP v3.3)

400 of 400 scenes completed with full strict physical contact audit. Last completed stage `to_400`.

## 1. Physical pickup on matched scenes (7-method aligned table)

Each method contributes one attempt per case ID across all 400 scenes of `multi400.json`. Time and motion summaries in Section 1 use each method’s physical pickups (matching the published `multi400` convention). Post-entry loss counts attempts that entered grasp execution and failed to pick up the target.

| Method | Pickup (95% Wilson CI) | Mean time (s) | Median (s) | P90 (s) | Observation travel (m) | Total joint motion (rad) | Entered execution | Post-entry loss |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Geometry NBV | 303/400 (75.75%) [71.32%, 79.69%] | 19.656 | 18.679 | 25.120 | 0.447 | 4.196 | 335/400 | 32 |
| Task region NBV | 297/400 (74.25%) [69.75%, 78.29%] | 19.660 | 18.852 | 24.689 | 0.444 | 4.044 | 345/400 | 48 |
| Original coupled policy | 301/400 (75.25%) [70.79%, 79.23%] | 19.541 | 18.684 | 24.017 | 0.435 | 4.066 | 350/400 | 49 |
| Focused (default) | 321/400 (80.25%) [76.07%, 83.86%] | 19.403 | 18.678 | 24.514 | 0.429 | 4.155 | 352/400 | 31 |
| Random-NBV (matched random baseline) | 305/400 (76.25%) [71.84%, 80.16%] | 18.639 | 17.864 | 23.276 | 0.486 | 4.393 | 343/400 | 38 |
| ActiveGrasp v3.2 (VOI-TAMP) | 321/400 (80.25%) [76.07%, 83.86%] | 17.595 | 16.388 | 24.178 | 0.414 | 3.938 | 374/400 | 53 |
| ActiveGrasp v3.3 (VOI-TAMP v3.3) | 326/400 (81.50%) [77.40%, 85.00%] | 19.059 | 18.167 | 23.864 | 0.491 | 4.224 | 371/400 | 45 |

### Scene-paired pickup comparisons (VOI-TAMP v3.3 minus comparator)

Pointwise 95% percentile intervals use 40,000 scene-paired resamples with seed 271202. Time differences use scenes where both methods picked up the target.

| Comparator | Pickup Δ (pp) [95% CI] | Pickup W / L / T | Joint pickups | Joint mean time (s) | Mean time Δ (s) [95% CI] | Time W / L / T |
| --- | --- | --- | --- | --- | --- | --- |
| Focused (default) | +1.25 [-2.75, +5.25] | 36 / 31 / 333 | 290 | 18.54 vs 19.09 | -0.55 [-0.96, -0.15] | 172 / 118 / 0 |
| Random-NBV (matched random baseline) | +5.25 [+1.00, +9.50] | 51 / 30 / 319 | 275 | 18.32 vs 18.39 | -0.08 [-0.53, +0.37] | 144 / 131 / 0 |
| ActiveGrasp v3.2 (VOI-TAMP) | +1.25 [-3.00, +5.50] | 39 / 34 / 327 | 287 | 18.64 vs 17.12 | +1.51 [+1.14, +1.89] | 78 / 209 / 0 |

Subgroup cells give pickup count / mean successful time in seconds.

### Object

| Group | Scenes | Geometry NBV | Task region NBV | Original coupled policy | Focused (default) | Random-NBV (matched random baseline) | ActiveGrasp v3.2 (VOI-TAMP) | ActiveGrasp v3.3 (VOI-TAMP v3.3) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 006_mustard_bottle | 80 | 58 / 18.14 | 50 / 18.50 | 57 / 18.99 | 63 / 19.42 | 55 / 17.76 | 61 / 17.39 | 59 / 18.26 |
| 025_mug | 80 | 61 / 19.88 | 62 / 19.54 | 59 / 20.01 | 59 / 19.11 | 57 / 19.16 | 58 / 17.34 | 65 / 18.80 |
| 040_large_marker | 80 | 64 / 18.41 | 68 / 18.99 | 65 / 18.83 | 72 / 18.96 | 71 / 17.77 | 68 / 16.71 | 75 / 18.35 |
| 043_phillips_screwdriver | 80 | 67 / 19.64 | 66 / 19.70 | 67 / 18.82 | 68 / 18.47 | 70 / 18.30 | 72 / 16.97 | 69 / 18.81 |
| polyhaven_wooden_spoon | 80 | 53 / 22.58 | 51 / 21.78 | 53 / 21.39 | 59 / 21.28 | 52 / 20.63 | 62 / 19.73 | 58 / 21.37 |

### Part task

| Group | Scenes | Geometry NBV | Task region NBV | Original coupled policy | Focused (default) | Random-NBV (matched random baseline) | ActiveGrasp v3.2 (VOI-TAMP) | ActiveGrasp v3.3 (VOI-TAMP v3.3) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Wooden spoon/Spoon bowl only | 40 | 15 / 25.73 | 11 / 24.25 | 17 / 24.15 | 20 / 23.03 | 15 / 22.71 | 24 / 23.67 | 21 / 23.79 |
| Wooden spoon/Spoon handle only | 40 | 38 / 21.34 | 40 / 21.11 | 36 / 20.08 | 39 / 20.39 | 37 / 19.79 | 38 / 17.24 | 37 / 20.00 |
| Mug/Mug handle | 40 | 21 / 25.39 | 22 / 24.88 | 19 / 25.75 | 19 / 23.41 | 18 / 23.98 | 18 / 22.75 | 25 / 23.33 |
| Mug/Mug body | 40 | 40 / 16.99 | 40 / 16.60 | 40 / 17.29 | 40 / 17.08 | 39 / 16.94 | 40 / 14.91 | 40 / 15.97 |
| Bottle/Cap and nozzle only | 40 | 39 / 17.42 | 37 / 17.49 | 38 / 18.05 | 38 / 18.11 | 36 / 16.73 | 38 / 16.07 | 37 / 16.61 |
| Bottle/Bottle body only | 40 | 19 / 19.62 | 13 / 21.38 | 19 / 20.88 | 25 / 21.43 | 19 / 19.71 | 23 / 19.56 | 22 / 21.04 |
| Large marker/Marker cap only | 40 | 27 / 19.29 | 33 / 19.92 | 31 / 20.43 | 33 / 20.31 | 33 / 18.66 | 35 / 17.73 | 37 / 18.35 |
| Large marker/Marker body only | 40 | 37 / 17.77 | 35 / 18.11 | 34 / 17.37 | 39 / 17.82 | 38 / 17.01 | 33 / 15.62 | 38 / 18.36 |
| Screwdriver/Handle only | 40 | 40 / 18.89 | 39 / 18.62 | 38 / 18.10 | 40 / 17.53 | 39 / 17.67 | 39 / 15.32 | 40 / 18.53 |
| Screwdriver/Metal shaft and tip | 40 | 27 / 20.74 | 27 / 21.28 | 29 / 19.77 | 28 / 19.81 | 31 / 19.10 | 33 / 18.92 | 29 / 19.21 |

### Occlusion band

| Group | Scenes | Geometry NBV | Task region NBV | Original coupled policy | Focused (default) | Random-NBV (matched random baseline) | ActiveGrasp v3.2 (VOI-TAMP) | ActiveGrasp v3.3 (VOI-TAMP v3.3) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| heavy | 134 | 98 / 20.51 | 94 / 20.20 | 95 / 20.01 | 109 / 20.20 | 103 / 18.93 | 111 / 17.87 | 107 / 19.73 |
| light | 133 | 102 / 19.01 | 102 / 18.86 | 102 / 18.84 | 106 / 18.68 | 101 / 18.37 | 104 / 16.82 | 108 / 18.70 |
| moderate | 133 | 103 / 19.49 | 101 / 19.96 | 104 / 19.80 | 106 / 19.30 | 101 / 18.62 | 106 / 18.06 | 111 / 18.76 |

### Obstacle count

| Group | Scenes | Geometry NBV | Task region NBV | Original coupled policy | Focused (default) | Random-NBV (matched random baseline) | ActiveGrasp v3.2 (VOI-TAMP) | ActiveGrasp v3.3 (VOI-TAMP v3.3) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 2 | 200 | 158 / 19.55 | 151 / 19.37 | 157 / 19.30 | 159 / 19.15 | 155 / 18.32 | 149 / 17.03 | 165 / 18.74 |
| 3 | 200 | 145 / 19.77 | 146 / 19.96 | 144 / 19.80 | 162 / 19.65 | 150 / 18.97 | 172 / 18.08 | 161 / 19.38 |

## 2. Strict physical audit (VOI-TAMP v3.3 vs Random-NBV & ActiveGrasp v3.2)

All-attempt means include failures and zero grasp time before entry. Strict task success requires pickup, allowed-part bilateral dominant force >= 0.5, and requested approach direction. Clean task success additionally requires zero incidental active-phase contacts with obstacles or table.

| Metric | VOI-TAMP v3.3 | Random-NBV | ActiveGrasp v3.2 | Δ vs Random [95% CI] | W / L / T vs Random | Δ vs v3.2 [95% CI] |
| --- | --- | --- | --- | --- | --- | --- |
| Task success | 322/400 (80.5%) | 304/400 (76.0%) | 319/400 (79.8%) | +4.50 [+0.25, +8.75] | 48 / 30 / 322 | +0.75 [-3.50, +5.00] |
| Clean task success | 142/400 (35.5%) | 121/400 (30.2%) | 104/400 (26.0%) | +5.25 [+1.75, +8.75] | 38 / 17 / 345 | +9.50 [+5.50, +13.50] |
| Physical pickup | 326/400 (81.5%) | 305/400 (76.2%) | 321/400 (80.2%) | +5.25 [+1.00, +9.50] | 51 / 30 / 319 | +1.25 [-3.00, +5.50] |
| Part success | 322/400 (80.5%) | 304/400 (76.0%) | 319/400 (79.8%) | +4.50 [+0.25, +8.75] | 48 / 30 / 322 | +0.75 [-3.50, +5.00] |
| Task time (s) | 19.511 | 18.447 | 18.149 | +1.06 [+0.52, +1.60] | 190 / 210 / 0 | +1.36 [+0.95, +1.77] |
| Median task time (s) | 18.333 | 17.789 | 16.804 | +0.54 [+0.06, +1.27] | 190 / 210 / 0 | +1.53 [+1.07, +2.17] |
| Search time (s) | 11.019 | 10.404 | 9.504 | +0.61 [+0.15, +1.08] | 211 / 189 / 0 | +1.51 [+1.12, +1.91] |
| Grasp time (s) | 8.492 | 8.043 | 8.645 | +0.45 [+0.07, +0.84] | 181 / 195 / 24 | -0.15 [-0.49, +0.18] |
| Observation travel (cm) | 58.171 | 54.360 | 50.181 | +3.81 [+0.28, +7.52] | 210 / 190 / 0 | +7.99 [+5.22, +10.84] |
| Observation moves | 1.815 | 1.930 | 1.643 | -0.12 [-0.22, -0.01] | 128 / 82 / 190 | +0.17 [+0.09, +0.26] |
| View MoveIt calls | 1.857 | 2.030 | 1.702 | -0.17 [-0.29, -0.05] | 139 / 80 / 181 | +0.15 [+0.05, +0.26] |
| View ordering (s) | 0.094 | 0.000 | 0.082 | +0.09 [+0.08, +0.11] | 0 / 400 / 0 | +0.01 [+0.00, +0.02] |
| View frames | 20.020 | 21.360 | 17.832 | -1.34 [-2.32, -0.39] | 216 / 127 / 57 | +2.19 [+1.42, +2.96] |
| Screen drop | 8/400 (2.0%) | 10/400 (2.5%) | 15/400 (3.8%) | -0.50 [-2.50, +1.50] | 9 / 7 / 384 | -1.75 [-3.75, +0.25] |
| Jointly successful task time (s), n=274 (Rnd) / 283 (v3.2) | 18.30 | 18.39 | 17.06 | -0.10 [-0.54, +0.35] | 144 / 130 / 0 | +1.47 [+1.09, +1.85] |
| Failure · approach_execution_failed | 19/400 | 6/400 | 17/400 | +3.25 [+1.00, +5.50] | 4 / 17 / 379 | +0.50 [-2.00, +3.00] |
| Failure · candidate_recovery_time_limit | 13/400 | 0/400 | 11/400 | +3.25 [+1.75, +5.00] | 0 / 13 / 387 | +0.50 [-0.75, +2.00] |
| Failure · failed | 13/400 | 16/400 | 19/400 | -0.75 [-3.25, +1.75] | 14 / 11 / 375 | -1.50 [-3.75, +0.75] |
| Failure · maximum_observations | 6/400 | 10/400 | 7/400 | -1.00 [-2.50, +0.25] | 6 / 2 / 392 | -0.25 [-1.25, +0.75] |
| Failure · observed_transit_unresolved | 10/400 | 47/400 | 8/400 | -9.25 [-12.50, -6.25] | 40 / 3 / 357 | +0.50 [-1.25, +2.25] |
| Failure · part_contact_mismatch | 4/400 | 1/400 | 2/400 | +0.75 [-0.25, +2.00] | 1 / 4 / 395 | +0.50 [-0.75, +1.75] |
| Failure · pregrasp_execution_failed | 12/400 | 12/400 | 17/400 | +0.00 [-2.00, +2.00] | 9 / 9 / 382 | -1.25 [-3.50, +0.75] |
| Failure · retreat_replan_failed | 1/400 | 2/400 | 0/400 | -0.25 [-0.75, +0.00] | 1 / 0 / 399 | +0.25 [+0.00, +0.75] |
| Failure · terminal_pickup_failed | 0/400 | 2/400 | 0/400 | -0.50 [-1.25, +0.00] | 2 / 0 / 398 | +0.00 [+0.00, +0.00] |

![Physical pickups and strict outcomes](comparison_multi400_v3_3.png)
