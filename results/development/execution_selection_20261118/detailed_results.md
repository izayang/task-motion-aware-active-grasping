# Execution candidate selection across 54 matched attempts

All variants share the table prior, observed obstacle map, part tasks, network, view ranking, motion cost, speed and success criterion. Only development executors are compared here.

| Method | Pickup | Requested part success | Mean total time | Median | 90% percentile | Mean candidate check time |
|---|---:|---:|---:|---:|---:|---:|
| First feasible grasp | 13/18 | 13/18 | 31.11s | 24.44s | 53.26s | 7.10s |
| Stable alternatives and fewer retries | 13/18 | 13/18 | 39.95s | 20.58s | 113.13s | 14.79s |
| Shortest predicted action in the same pool | 13/18 | 13/18 | 36.01s | 23.56s | 61.46s | 10.23s |

Wall time includes failures and extra comparisons. Reset, model loading and warm-up are excluded. Several frames can share one viewpoint.

| Method | 20 s deadline | 30 s deadline | 45 s deadline | 60 s deadline | Mean fused frames | Path checks |
|---|---:|---:|---:|---:|---:|---:|
| First feasible grasp | 4 | 9 | 11 | 13 | 33.7 | 51 |
| Stable alternatives and fewer retries | 8 | 11 | 12 | 13 | 33.2 | 90 |
| Shortest predicted action in the same pool | 7 | 9 | 11 | 12 | 36.7 | 71 |

## Paired results

| Relative to baseline | Both passed | New only | Baseline only | Mean time change on shared successes |
|---|---:|---:|---:|---:|
| Stable alternatives and fewer retries | 11 | 2 | 2 | -5.65s |
| Shortest predicted action in the same pool | 12 | 1 | 1 | +4.07s |

## Individual trials

| ID | Scenes | Task | Group | Pickup/Part success | Total seconds | Path checks/Seconds | Outcome |
|---:|---|---|---|---|---:|---|---|
| 1 | 025_mug_yaw000_external | Mug handle only | baseline | True/True | 21.30 | 1 / 1.20 | Stable pickup with part audit passed |
| 2 | 025_mug_yaw000_external | Mug handle only | recovery | True/True | 19.70 | 1 / 1.14 | Stable pickup with part audit passed |
| 3 | 025_mug_yaw000_external | Mug handle only | duration | True/True | 19.98 | 1 / 1.15 | Stable pickup with part audit passed |
| 4 | 025_mug_yaw000_external | Outer wall only | recovery | True/True | 19.96 | 1 / 1.15 | Stable pickup with part audit passed |
| 5 | 025_mug_yaw000_external | Outer wall only | duration | True/True | 19.90 | 1 / 1.15 | Stable pickup with part audit passed |
| 6 | 025_mug_yaw000_external | Outer wall only | baseline | True/True | 19.53 | 1 / 1.18 | Stable pickup with part audit passed |
| 7 | 025_mug_yaw000_external | Outer and inner walls | duration | True/True | 20.31 | 3 / 2.25 | Stable pickup with part audit passed |
| 8 | 025_mug_yaw000_external | Outer and inner walls | baseline | True/True | 19.17 | 1 / 1.15 | Stable pickup with part audit passed |
| 9 | 025_mug_yaw000_external | Outer and inner walls | recovery | True/True | 17.36 | 1 / 1.10 | Stable pickup with part audit passed |
| 10 | 025_mug_yaw090_external | Mug handle only | baseline | False/False | 30.50 | 1 / 4.16 | No executable part grasp after planning feedback. Reason maximum_observations |
| 11 | 025_mug_yaw090_external | Mug handle only | recovery | False/False | 53.82 | 6 / 24.61 | No executable part grasp after planning feedback. Reason maximum_observations |
| 12 | 025_mug_yaw090_external | Mug handle only | duration | False/False | 43.87 | 4 / 16.51 | No executable part grasp after planning feedback. Reason maximum_observations |
| 13 | 025_mug_yaw090_external | Outer wall only | recovery | True/True | 25.53 | 2 / 5.25 | Stable pickup with part audit passed |
| 14 | 025_mug_yaw090_external | Outer wall only | duration | True/True | 16.83 | 1 / 1.14 | Stable pickup with part audit passed |
| 15 | 025_mug_yaw090_external | Outer wall only | baseline | True/True | 29.89 | 3 / 9.40 | Stable pickup with part audit passed |
| 16 | 025_mug_yaw090_external | Outer and inner walls | duration | True/True | 18.46 | 1 / 1.15 | Stable pickup with part audit passed |
| 17 | 025_mug_yaw090_external | Outer and inner walls | baseline | True/True | 35.52 | 2 / 5.31 | Stable pickup with part audit passed |
| 18 | 025_mug_yaw090_external | Outer and inner walls | recovery | True/True | 19.80 | 1 / 1.14 | Stable pickup with part audit passed |
| 19 | 043_phillips_screwdriver_yaw000_external | Handle only | baseline | True/True | 21.23 | 2 / 5.21 | Stable pickup with part audit passed |
| 20 | 043_phillips_screwdriver_yaw000_external | Handle only | recovery | True/True | 16.86 | 1 / 1.11 | Stable pickup with part audit passed |
| 21 | 043_phillips_screwdriver_yaw000_external | Handle only | duration | True/True | 16.24 | 1 / 1.10 | Stable pickup with part audit passed |
| 22 | 043_phillips_screwdriver_yaw000_external | Metal shaft and tip | recovery | True/True | 39.12 | 4 / 4.65 | Stable pickup with part audit passed |
| 23 | 043_phillips_screwdriver_yaw000_external | Metal shaft and tip | duration | False/False | 47.72 | 10 / 17.51 | No executable part grasp after planning feedback. Reason maximum_observations |
| 24 | 043_phillips_screwdriver_yaw000_external | Metal shaft and tip | baseline | False/False | 53.31 | 11 / 19.09 | No executable part grasp after planning feedback. Reason maximum_observations |
| 25 | 043_phillips_screwdriver_yaw090_external | Handle only | duration | True/True | 26.81 | 3 / 9.38 | Stable pickup with part audit passed |
| 26 | 043_phillips_screwdriver_yaw090_external | Handle only | baseline | True/True | 27.58 | 1 / 1.11 | Stable pickup with part audit passed |
| 27 | 043_phillips_screwdriver_yaw090_external | Handle only | recovery | True/True | 22.53 | 3 / 3.44 | Stable pickup with part audit passed |
| 28 | 043_phillips_screwdriver_yaw090_external | Metal shaft and tip | baseline | False/False | 78.41 | 10 / 41.02 | No executable part grasp after planning feedback. Reason maximum_observations |
| 29 | 043_phillips_screwdriver_yaw090_external | Metal shaft and tip | recovery | False/False | 118.05 | 20 / 82.03 | No executable part grasp after planning feedback. Reason maximum_observations |
| 30 | 043_phillips_screwdriver_yaw090_external | Metal shaft and tip | duration | False/False | 72.94 | 9 / 37.11 | No executable part grasp after planning feedback. Reason maximum_observations |
| 31 | polyhaven_wooden_spoon_yaw000_external | Spoon handle only | recovery | True/True | 53.27 | 3 / 9.39 | Stable pickup with part audit passed |
| 32 | polyhaven_wooden_spoon_yaw000_external | Spoon handle only | duration | True/True | 127.16 | 19 / 63.16 | Stable pickup with part audit passed |
| 33 | polyhaven_wooden_spoon_yaw000_external | Spoon handle only | baseline | True/True | 53.24 | 7 / 19.97 | Stable pickup with part audit passed |
| 34 | polyhaven_wooden_spoon_yaw000_external | Spoon bowl only | duration | False/False | 16.25 | 1 / 1.19 | Execution phase grasp_pose_not_reached |
| 35 | polyhaven_wooden_spoon_yaw000_external | Spoon bowl only | baseline | False/False | 15.00 | 1 / 1.15 | Execution phase grasp_pose_not_reached |
| 36 | polyhaven_wooden_spoon_yaw000_external | Spoon bowl only | recovery | False/False | 15.69 | 1 / 1.15 | Execution phase grasp_pose_not_reached |
| 37 | polyhaven_wooden_spoon_yaw090_external | Spoon handle only | baseline | True/True | 33.81 | 1 / 1.20 | Stable pickup with part audit passed |
| 38 | polyhaven_wooden_spoon_yaw090_external | Spoon handle only | recovery | False/False | 113.07 | 22 / 52.16 | No executable part grasp after planning feedback. Reason maximum_observations |
| 39 | polyhaven_wooden_spoon_yaw090_external | Spoon handle only | duration | True/True | 31.11 | 1 / 1.15 | Stable pickup with part audit passed |
| 40 | polyhaven_wooden_spoon_yaw090_external | Spoon bowl only | recovery | True/True | 19.17 | 1 / 1.18 | Stable pickup with part audit passed |
| 41 | polyhaven_wooden_spoon_yaw090_external | Spoon bowl only | duration | True/True | 17.76 | 1 / 1.15 | Stable pickup with part audit passed |
| 42 | polyhaven_wooden_spoon_yaw090_external | Spoon bowl only | baseline | True/True | 18.69 | 1 / 1.15 | Stable pickup with part audit passed |
| 43 | 006_mustard_bottle_yaw000_external | Bottle body only | duration | False/False | 56.54 | 5 / 13.66 | Execution phase failed |
| 44 | 006_mustard_bottle_yaw000_external | Bottle body only | baseline | True/True | 20.63 | 1 / 1.16 | Stable pickup with part audit passed |
| 45 | 006_mustard_bottle_yaw000_external | Bottle body only | recovery | False/False | 113.26 | 19 / 69.25 | No executable part grasp after planning feedback. Reason maximum_observations |
| 46 | 006_mustard_bottle_yaw000_external | Cap and nozzle only | baseline | False/False | 15.28 | 1 / 1.14 | Execution phase failed |
| 47 | 006_mustard_bottle_yaw000_external | Cap and nozzle only | recovery | True/True | 15.09 | 1 / 1.14 | Stable pickup with part audit passed |
| 48 | 006_mustard_bottle_yaw000_external | Cap and nozzle only | duration | True/True | 15.11 | 1 / 1.17 | Stable pickup with part audit passed |
| 49 | 006_mustard_bottle_yaw090_external | Bottle body only | recovery | True/True | 21.21 | 2 / 5.25 | Stable pickup with part audit passed |
| 50 | 006_mustard_bottle_yaw090_external | Bottle body only | duration | True/True | 50.67 | 5 / 10.61 | Stable pickup with part audit passed |
| 51 | 006_mustard_bottle_yaw090_external | Bottle body only | baseline | True/True | 50.12 | 4 / 10.70 | Stable pickup with part audit passed |
| 52 | 006_mustard_bottle_yaw090_external | Cap and nozzle only | duration | True/True | 30.56 | 4 / 3.63 | Stable pickup with part audit passed |
| 53 | 006_mustard_bottle_yaw090_external | Cap and nozzle only | baseline | True/True | 16.82 | 2 / 2.39 | Stable pickup with part audit passed |
| 54 | 006_mustard_bottle_yaw090_external | Cap and nozzle only | recovery | True/True | 15.61 | 1 / 1.18 | Stable pickup with part audit passed |

## Verification and scope

- Registered source mismatches [].Plan and protocol SHA-256 verified.
- Each scene/task pair uses one seed. The three arms alternate in a rotating order on development scenes. Generalization to novel objects remains untested.
- Pairs share initial geometry, task and generator seed. Camera sampling, planning and execution vary. Small time differences can arise from scheduling.
- The recovery policy combines stable alternatives, diversity and short retry memory. This study evaluates the package as a whole.
- The timing variant checks another action only if the first feasible path exceeds 6 s, comparing at most two feasible actions. The budget is checked between calls. Wall time includes all overhead.
- The collision map contains observed non-target obstacles. The known table imposes a soft cost. The policy has no prior on hidden target geometry or unobserved free space.
- The frozen rule uses dominant force on both fingers with a fingertip-scale surface margin. The earlier 3 mm all-contact measure is separate.
- Contacts are independent diagnostics. Complete meshes and true poses are used for simulation and offline evaluation.
