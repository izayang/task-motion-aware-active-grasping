# Four view scores and one backend on 400 scenes

1600 trials completed, 400 per arm. View code at `da3dd2d`. All arms share one registered backend. The default is **focused contact scoring without observation-action coupling**. This differs from the earlier `a6c841d` frozen system and excludes the subsequent 150-trial development pilot.

## Metric definitions

- The primary endpoint is stable pickup. Screen contact is logged separately. Online part constraints apply without an independent part audit.
- For each method, successful trials contribute `search_time + grasp_time`, excluding resets and failures. Motion uses the same subset. Matched successes appear separately.
- Camera travel is measured during observation. Joint travel sums consecutive L2 differences across seven joints in radians. It does not measure energy.
- An execution event marks entry. Time to entry includes sensing, observation and checks and contributes to total time.

## Success, time and motion

| Method | Pickup/400 | 95% Wilson CI | Mean/s | Median/s | P90/s | Camera path/m | Total joint travel/rad |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Geometry NBV | 303/400 (75.75%) | 71.32–79.69% | 19.66 | 18.68 | 25.12 | 0.447 | 4.196 |
| Task region NBV | 297/400 (74.25%) | 69.75–78.29% | 19.66 | 18.85 | 24.69 | 0.444 | 4.044 |
| Focused (uncoupled) | 321/400 (80.25%) | 76.07–83.86% | 19.40 | 18.68 | 24.51 | 0.429 | 4.155 |
| Original coupled policy | 301/400 (75.25%) | 70.79–79.23% | 19.54 | 18.68 | 24.02 | 0.435 | 4.066 |

| Method | Search on success/s | Grasp on success/s | Camera joint travel/rad | Execution joint travel/rad |
| --- | --- | --- | --- | --- |
| Geometry NBV | 10.157 | 9.498 | 1.746 | 2.450 |
| Task region NBV | 10.325 | 9.335 | 1.704 | 2.341 |
| Focused (uncoupled) | 10.179 | 9.224 | 1.785 | 2.370 |
| Original coupled policy | 10.275 | 9.266 | 1.735 | 2.331 |

## Execution funnel

| Method | Entered execution | Failed before entry | Failed after entry | Pickup rate after entry | Mean time to entry/s |
| --- | --- | --- | --- | --- | --- |
| Geometry NBV | 335 | 65 | 32 | 90.45% | 10.36 |
| Task region NBV | 345 | 55 | 48 | 86.09% | 10.73 |
| Focused (uncoupled) | 352 | 48 | 31 | 91.19% | 10.48 |
| Original coupled policy | 350 | 50 | 49 | 86.00% | 10.69 |

The last column includes every attempt that entered execution, including subsequent failures.

| Method | 10s to entry/400 | 15s to entry/400 | 20s to entry/400 | 20s to pickup/400 | 30s to pickup/400 | ≤0.75m with pickup/400 | Single view command and pickup/400 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Geometry NBV | 194 | 302 | 328 | 193 | 295 | 278 | 225 |
| Task region NBV | 191 | 303 | 333 | 187 | 290 | 273 | 211 |
| Focused (uncoupled) | 187 | 315 | 346 | 212 | 318 | 307 | 251 |
| Original coupled policy | 186 | 309 | 338 | 188 | 294 | 281 | 234 |

These cumulative counts describe completed trajectories without hard time or distance limits. One command can produce multiple observations.

![Cumulative time, travel and execution entry](efficiency_curves.png)

## Matched scenes

| Comparison (first−second) | First only/Second only | Success rate difference/pp [95%] | Shared successes | Shared success times, first/second/s | Paired time difference/s [95%] |
| --- | --- | --- | --- | --- | --- |
| Geometry NBV − Focused (uncoupled) | 21 / 39 | -4.50 [-8.25, -0.75] | 282 | 19.294 / 18.909 | +0.386 [+0.054, +0.729] |
| Task region NBV − Focused (uncoupled) | 26 / 50 | -6.00 [-10.25, -1.75] | 271 | 19.189 / 18.880 | +0.309 [-0.025, +0.652] |
| Focused (uncoupled) − Original coupled policy | 42 / 22 | +5.00 [+1.00, +8.75] | 279 | 18.970 / 19.174 | -0.204 [-0.505, +0.093] |

Focused achieved 18, 24 and 20 more pickups than geometry, region and coupling. On shared successes it averaged 0.386 s faster than geometry. The other two paired time intervals included zero. Intervals resample scenes. See all six contrasts, motion differences and two-sided exact McNemar tests in [paired.json](paired.json).These comparisons are exploratory without multiple-testing correction.

## By object

Cells report pickups / mean time on successful trials (s).

| Breakdown | Cases per method | Geometry NBV | Task region NBV | Focused (uncoupled) | Original coupled policy |
| --- | --- | --- | --- | --- | --- |
| 006_mustard_bottle | 80 | 58 / 18.14 | 50 / 18.50 | 63 / 19.42 | 57 / 18.99 |
| 025_mug | 80 | 61 / 19.88 | 62 / 19.54 | 59 / 19.11 | 59 / 20.01 |
| 040_large_marker | 80 | 64 / 18.41 | 68 / 18.99 | 72 / 18.96 | 65 / 18.83 |
| 043_phillips_screwdriver | 80 | 67 / 19.64 | 66 / 19.70 | 68 / 18.47 | 67 / 18.82 |
| polyhaven_wooden_spoon | 80 | 53 / 22.58 | 51 / 21.78 | 59 / 21.28 | 53 / 21.39 |

## By part

Cells report pickups / mean time on successful trials (s).

| Breakdown | Cases per method | Geometry NBV | Task region NBV | Focused (uncoupled) | Original coupled policy |
| --- | --- | --- | --- | --- | --- |
| Wooden spoon/Spoon bowl only | 40 | 15 / 25.73 | 11 / 24.25 | 20 / 23.03 | 17 / 24.15 |
| Wooden spoon/Spoon handle only | 40 | 38 / 21.34 | 40 / 21.11 | 39 / 20.39 | 36 / 20.08 |
| Mug/Mug handle | 40 | 21 / 25.39 | 22 / 24.88 | 19 / 23.41 | 19 / 25.75 |
| Mug/Mug body | 40 | 40 / 16.99 | 40 / 16.60 | 40 / 17.08 | 40 / 17.29 |
| Bottle/Cap and nozzle only | 40 | 39 / 17.42 | 37 / 17.49 | 38 / 18.11 | 38 / 18.05 |
| Bottle/Bottle body only | 40 | 19 / 19.62 | 13 / 21.38 | 25 / 21.43 | 19 / 20.88 |
| Large marker/Marker cap only | 40 | 27 / 19.29 | 33 / 19.92 | 33 / 20.31 | 31 / 20.43 |
| Large marker/Marker body only | 40 | 37 / 17.77 | 35 / 18.11 | 39 / 17.82 | 34 / 17.37 |
| Screwdriver/Handle only | 40 | 40 / 18.89 | 39 / 18.62 | 40 / 17.53 | 38 / 18.10 |
| Screwdriver/Metal shaft and tip | 40 | 27 / 20.74 | 27 / 21.28 | 28 / 19.81 | 29 / 19.77 |

## By whole-object occlusion

Cells report pickups / mean time on successful trials (s).

| Breakdown | Cases per method | Geometry NBV | Task region NBV | Focused (uncoupled) | Original coupled policy |
| --- | --- | --- | --- | --- | --- |
| heavy | 134 | 98 / 20.51 | 94 / 20.20 | 109 / 20.20 | 95 / 20.01 |
| light | 133 | 102 / 19.01 | 102 / 18.86 | 106 / 18.68 | 102 / 18.84 |
| moderate | 133 | 103 / 19.49 | 101 / 19.96 | 106 / 19.30 | 104 / 19.80 |

## By occluder count

Cells report pickups / mean time on successful trials (s).

| Breakdown | Cases per method | Geometry NBV | Task region NBV | Focused (uncoupled) | Original coupled policy |
| --- | --- | --- | --- | --- | --- |
| 2 | 200 | 158 / 19.55 | 151 / 19.37 | 159 / 19.15 | 157 / 19.30 |
| 3 | 200 | 145 / 19.77 | 146 / 19.96 | 162 / 19.65 | 144 / 19.80 |

## Failure details

| Immediate stop/Execution result | Geometry NBV | Task region NBV | Focused (uncoupled) | Original coupled policy |
| --- | --- | --- | --- | --- |
| approach_execution_failed | 11 | 15 | 12 | 18 |
| contact_without_sustained_lift | 3 | 5 | 1 | 3 |
| grasp_pose_not_reached | 1 | 0 | 0 | 1 |
| lifted_then_not_held | 0 | 0 | 0 | 1 |
| maximum_observations | 11 | 5 | 11 | 9 |
| no_recorded_bilateral_hold | 8 | 11 | 4 | 14 |
| observed_transit_unresolved | 54 | 50 | 37 | 41 |
| pregrasp_execution_failed | 7 | 15 | 14 | 11 |
| reported_success_without_target_pickup | 0 | 1 | 0 | 0 |
| retreat_replan_failed | 2 | 1 | 0 | 1 |

Stop codes describe outcomes. For failure records and physical checks, see [failures.json](failures.json), All 1,600 rows are in [cases.json](cases.json).

## Coverage and obstacle contact

| Method | Initial coverage | Final coverage | 0.25m Coverage | 0.5m Coverage | Coverage gain/m |
| --- | --- | --- | --- | --- | --- |
| Geometry NBV | 9.52% | 42.57% | 30.88% | 39.52% | 0.653 |
| Task region NBV | 9.52% | 42.73% | 31.37% | 40.11% | 0.675 |
| Focused (uncoupled) | 9.52% | 44.36% | 32.88% | 41.38% | 0.717 |
| Original coupled policy | 9.53% | 43.68% | 31.86% | 41.06% | 0.696 |

All 400 attempts contribute. Coverage is area weighted using the entire target part as an offline denominator. The policy sees only observations. Early stops retain their last value. Gain/m divides cumulative gain by camera travel. No coverage errors occurred.

| Method | Observation contact/400 | Pregrasp contact/Reached stage | Approach contact/Reached stage | Pickups with obstacle contact |
| --- | --- | --- | --- | --- |
| Geometry NBV | 0 | 83/335 | 171/328 | 166 |
| Task region NBV | 0 | 95/345 | 183/330 | 169 |
| Focused (uncoupled) | 0 | 102/352 | 169/338 | 180 |
| Original coupled policy | 0 | 106/350 | 176/339 | 167 |

Contacts remain separate from pickup. The same trial can appear in several phases. For force, disturbance and motion by stage, see [summary.json](summary.json).

## Data, versions and scope

- [400 Scenes and reproduction](../../benchmarks/occlusion/README.md) · Light/moderate/heavy 133/133/134, 20–40%/40–60%/60–80%. Five objects with 80 scenes each and ten parts with 40 each. 2/3 occluders, 200 each. The 100 original and 300 extra scenes retain order, seeds, assets and labels.
- [Run order](case_order.json) · [Registration and hashes](provenance.json) · [Runtime validation](validation.json) · [Release settings](release_validation.json) · [Execution funnel](execution_funnel.json). Logs, trajectories and source archives remain in the study workspace. The published per-case metrics summarize those recordings.
- The first three variants change information scores on the same executor. Coupling also favors eligible reference grasps. Comparing against the earlier 1,600 trials changes the backend.
- 400 scenes expand coverage without repeated tests. Asynchronous simulation and planning vary. These are development objects and layouts.

Focused entered execution 352 times and lost 31 attempts after entry. Gains were larger under heavy occlusion, with three screens and on some small parts. Higher coverage gain per meter is consistent with this pattern but does not isolate any single score term.

## Complete archive

The [full records and plans](archive/README.md) preserve the original pickup criterion. The [five-policy study](../nightly2000_20261129/README.md) uses an independent task audit and different backends.
