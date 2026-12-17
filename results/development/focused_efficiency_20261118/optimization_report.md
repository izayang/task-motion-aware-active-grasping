# Focused scoring and computation across four configurations

Each method ran 16 trials covering two objects, two parts per object, two orientations and two repeats. External screens were present and direction was unrestricted. Order was randomized within conditions. Four interface checks are excluded.

The primary rule for this batch requires a stable lift and at least 80% of the recorded normal force of each finger in the requested region on every frame of the last 0.5 s. The mapping tolerance is 5 mm. Incidental contact is allowed. The earlier 3 mm metric appears separately.

| Method | Stable pickup | Primary part success | Legacy strict part success | Mean seconds over attempts | Mean fused frames | Mean view decisions |
|---|---:|---:|---:|---:|---:|---:|
| Baseline | 12/16 | 10/16 | 9/16 | 26.77 | 22.62 | 2.19 |
| Faster computation only | 15/16 | 13/16 | 9/16 | 19.99 | 23.69 | 1.25 |
| Faster computation + focused | 15/16 | 15/16 | 13/16 | 20.61 | 24.50 | 1.62 |
| Focused + path information | 14/16 | 14/16 | 10/16 | 20.45 | 25.06 | 1.50 |

## Paired timing

Times compare cases that pass the primary rule in both arms. Negative right minus left favors the right. Interpret these conditional times with overall success and deadline counts.

| Left policy | Right policy | Left only | Right only | Both succeeded | Mean right minus left (s) | Median (s) | Fused frame difference |
|---|---|---:|---:|---:|---:|---:|---:|
| Baseline | Faster computation only | 2 | 5 | 8 | -8.24 | -8.34 | 0.25 |
| Baseline | Faster computation + focused | 0 | 5 | 10 | -6.74 | -7.18 | 0.90 |
| Baseline | Focused + path information | 1 | 5 | 9 | -6.43 | -6.22 | 2.00 |
| Faster computation only | Faster computation + focused | 0 | 2 | 13 | 0.91 | 0.64 | 0.69 |
| Faster computation only | Focused + path information | 1 | 2 | 12 | 0.70 | 0.41 | 1.42 |
| Faster computation + focused | Focused + path information | 1 | 0 | 14 | -0.20 | -0.14 | 0.79 |

## Task completion by deadline

| Method | 20 s deadline | 30 s deadline | 45 s deadline | 60 s deadline |
|---|---:|---:|---:|---:|
| Baseline | 1/16 | 7/16 | 10/16 | 10/16 |
| Faster computation only | 8/16 | 13/16 | 13/16 | 13/16 |
| Faster computation + focused | 6/16 | 15/16 | 15/16 | 15/16 |
| Focused + path information | 7/16 | 14/16 | 14/16 | 14/16 |

## Time breakdown

Backend time includes contact checks, candidate maintenance and the GPU worker. Avoid counting nested timers twice. Motion overlaps perception.

| Method | Total backend (s)/Task | Fingertip test | Full finger test | Candidate maintenance | Endpoint score | Extra path score |
|---|---:|---:|---:|---:|---:|---:|
| Baseline | 7.32 | 1.21 | 4.06 | 1.05 | 0.31 | 0.00 |
| Faster computation only | 1.83 | 0.20 | 0.22 | 0.37 | 0.17 | 0.00 |
| Faster computation + focused | 1.97 | 0.23 | 0.22 | 0.41 | 0.23 | 0.00 |
| Focused + path information | 2.05 | 0.23 | 0.27 | 0.43 | 0.21 | 0.01 |

| Method | Camera planning | Camera motion with perception | Grasp execution |
|---|---:|---:|---:|
| Baseline | 3.08 | 10.07 | 9.79 |
| Faster computation only | 1.75 | 5.81 | 9.39 |
| Faster computation + focused | 2.27 | 5.99 | 9.03 |
| Focused + path information | 2.08 | 6.23 | 8.93 |

## Sensitivity to the criterion

| Method | 3 mm All contacts | 5 mm All contacts | 5 mm / 50% Dominant contact | 5 mm / 80% (Primary) | 5 mm / 90% |
|---|---:|---:|---:|---:|---:|
| Baseline | 9 | 10 | 11 | 10 | 10 |
| Faster computation only | 9 | 12 | 13 | 13 | 13 |
| Faster computation + focused | 13 | 15 | 15 | 15 | 15 |
| Focused + path information | 10 | 13 | 14 | 14 | 14 |

## Individual trials

| ID | Method | Object/Part/Orientation | Repeat | Pickup | Primary part | s | Fused frames | View decisions | Stop reason |
|---|---|---|---:|---|---|---:|---:|---:|---|
| 1 | Faster computation + focused | 025_mug_yaw000_external/handle | 1 | True | True | 20.29 | 28 | 2 | executable_grasp_found |
| 2 | Baseline | 025_mug_yaw000_external/handle | 1 | True | True | 21.79 | 32 | 2 | executable_grasp_found |
| 3 | Focused + path information | 025_mug_yaw000_external/handle | 1 | True | True | 20.71 | 29 | 2 | executable_grasp_found |
| 4 | Faster computation only | 025_mug_yaw000_external/handle | 1 | True | True | 17.74 | 24 | 1 | executable_grasp_found |
| 5 | Faster computation only | 025_mug_yaw000_external/body_inner | 1 | True | True | 18.58 | 20 | 1 | executable_grasp_found |
| 6 | Faster computation + focused | 025_mug_yaw000_external/body_inner | 1 | True | True | 20.95 | 24 | 2 | executable_grasp_found |
| 7 | Baseline | 025_mug_yaw000_external/body_inner | 1 | True | True | 29.48 | 20 | 3 | executable_grasp_found |
| 8 | Focused + path information | 025_mug_yaw000_external/body_inner | 1 | True | True | 18.60 | 21 | 1 | executable_grasp_found |
| 9 | Faster computation + focused | 025_mug_yaw090_external/handle | 1 | False | False | 18.05 | 31 | 2 | executable_grasp_found |
| 10 | Faster computation only | 025_mug_yaw090_external/handle | 1 | True | False | 21.63 | 28 | 1 | executable_grasp_found |
| 11 | Baseline | 025_mug_yaw090_external/handle | 1 | True | False | 23.81 | 25 | 1 | executable_grasp_found |
| 12 | Focused + path information | 025_mug_yaw090_external/handle | 1 | False | False | 20.27 | 29 | 1 | executable_grasp_found |
| 13 | Faster computation + focused | 025_mug_yaw090_external/body_inner | 1 | True | True | 24.06 | 18 | 1 | executable_grasp_found |
| 14 | Focused + path information | 025_mug_yaw090_external/body_inner | 1 | True | True | 19.59 | 20 | 1 | executable_grasp_found |
| 15 | Faster computation only | 025_mug_yaw090_external/body_inner | 1 | True | True | 18.10 | 14 | 1 | executable_grasp_found |
| 16 | Baseline | 025_mug_yaw090_external/body_inner | 1 | False | False | 40.20 | 20 | 2 | executable_grasp_found |
| 17 | Baseline | 043_phillips_screwdriver_yaw000_external/handle | 1 | False | False | 21.37 | 16 | 2 | executable_grasp_found |
| 18 | Faster computation only | 043_phillips_screwdriver_yaw000_external/handle | 1 | True | True | 16.61 | 16 | 1 | executable_grasp_found |
| 19 | Faster computation + focused | 043_phillips_screwdriver_yaw000_external/handle | 1 | True | True | 17.38 | 15 | 1 | executable_grasp_found |
| 20 | Focused + path information | 043_phillips_screwdriver_yaw000_external/handle | 1 | True | True | 18.30 | 18 | 1 | executable_grasp_found |
| 21 | Faster computation only | 043_phillips_screwdriver_yaw000_external/metal | 1 | True | True | 22.48 | 28 | 1 | executable_grasp_found |
| 22 | Faster computation + focused | 043_phillips_screwdriver_yaw000_external/metal | 1 | True | True | 23.48 | 28 | 2 | executable_grasp_found |
| 23 | Focused + path information | 043_phillips_screwdriver_yaw000_external/metal | 1 | True | True | 23.27 | 28 | 2 | executable_grasp_found |
| 24 | Baseline | 043_phillips_screwdriver_yaw000_external/metal | 1 | True | True | 28.37 | 28 | 2 | executable_grasp_found |
| 25 | Faster computation + focused | 043_phillips_screwdriver_yaw090_external/handle | 1 | True | True | 19.95 | 20 | 2 | executable_grasp_found |
| 26 | Baseline | 043_phillips_screwdriver_yaw090_external/handle | 1 | True | True | 24.37 | 20 | 2 | executable_grasp_found |
| 27 | Focused + path information | 043_phillips_screwdriver_yaw090_external/handle | 1 | True | True | 19.70 | 20 | 2 | executable_grasp_found |
| 28 | Faster computation only | 043_phillips_screwdriver_yaw090_external/handle | 1 | True | True | 20.10 | 21 | 1 | executable_grasp_found |
| 29 | Baseline | 043_phillips_screwdriver_yaw090_external/metal | 1 | False | False | 21.16 | 24 | 3 | executable_grasp_found |
| 30 | Faster computation only | 043_phillips_screwdriver_yaw090_external/metal | 1 | True | True | 22.96 | 28 | 2 | executable_grasp_found |
| 31 | Focused + path information | 043_phillips_screwdriver_yaw090_external/metal | 1 | True | True | 20.21 | 24 | 1 | executable_grasp_found |
| 32 | Faster computation + focused | 043_phillips_screwdriver_yaw090_external/metal | 1 | True | True | 22.33 | 28 | 2 | executable_grasp_found |
| 33 | Faster computation only | 025_mug_yaw000_external/handle | 2 | True | True | 19.94 | 28 | 2 | executable_grasp_found |
| 34 | Focused + path information | 025_mug_yaw000_external/handle | 2 | True | True | 19.72 | 28 | 2 | executable_grasp_found |
| 35 | Baseline | 025_mug_yaw000_external/handle | 2 | True | False | 17.52 | 24 | 1 | executable_grasp_found |
| 36 | Faster computation + focused | 025_mug_yaw000_external/handle | 2 | True | True | 21.71 | 35 | 2 | executable_grasp_found |
| 37 | Faster computation only | 025_mug_yaw000_external/body_inner | 2 | True | True | 20.34 | 24 | 2 | executable_grasp_found |
| 38 | Faster computation + focused | 025_mug_yaw000_external/body_inner | 2 | True | True | 18.12 | 20 | 1 | executable_grasp_found |
| 39 | Baseline | 025_mug_yaw000_external/body_inner | 2 | True | True | 30.02 | 20 | 3 | executable_grasp_found |
| 40 | Focused + path information | 025_mug_yaw000_external/body_inner | 2 | True | True | 19.14 | 24 | 1 | executable_grasp_found |
| 41 | Focused + path information | 025_mug_yaw090_external/handle | 2 | True | True | 22.08 | 32 | 2 | executable_grasp_found |
| 42 | Baseline | 025_mug_yaw090_external/handle | 2 | True | True | 19.98 | 24 | 1 | executable_grasp_found |
| 43 | Faster computation + focused | 025_mug_yaw090_external/handle | 2 | True | True | 22.54 | 32 | 2 | executable_grasp_found |
| 44 | Faster computation only | 025_mug_yaw090_external/handle | 2 | True | False | 21.69 | 28 | 1 | executable_grasp_found |
| 45 | Baseline | 025_mug_yaw090_external/body_inner | 2 | True | True | 31.77 | 20 | 3 | executable_grasp_found |
| 46 | Focused + path information | 025_mug_yaw090_external/body_inner | 2 | True | True | 22.45 | 24 | 2 | executable_grasp_found |
| 47 | Faster computation only | 025_mug_yaw090_external/body_inner | 2 | True | True | 19.37 | 21 | 1 | executable_grasp_found |
| 48 | Faster computation + focused | 025_mug_yaw090_external/body_inner | 2 | True | True | 19.18 | 20 | 1 | executable_grasp_found |
| 49 | Baseline | 043_phillips_screwdriver_yaw000_external/handle | 2 | False | False | 28.62 | 17 | 2 | executable_grasp_found |
| 50 | Faster computation only | 043_phillips_screwdriver_yaw000_external/handle | 2 | True | True | 17.23 | 19 | 1 | executable_grasp_found |
| 51 | Faster computation + focused | 043_phillips_screwdriver_yaw000_external/handle | 2 | True | True | 17.87 | 20 | 1 | executable_grasp_found |
| 52 | Focused + path information | 043_phillips_screwdriver_yaw000_external/handle | 2 | True | True | 20.22 | 24 | 1 | executable_grasp_found |
| 53 | Baseline | 043_phillips_screwdriver_yaw000_external/metal | 2 | True | True | 29.46 | 24 | 3 | executable_grasp_found |
| 54 | Faster computation + focused | 043_phillips_screwdriver_yaw000_external/metal | 2 | True | True | 22.43 | 28 | 2 | executable_grasp_found |
| 55 | Faster computation only | 043_phillips_screwdriver_yaw000_external/metal | 2 | True | True | 22.45 | 28 | 1 | executable_grasp_found |
| 56 | Focused + path information | 043_phillips_screwdriver_yaw000_external/metal | 2 | False | False | 20.56 | 28 | 2 | executable_grasp_found |
| 57 | Faster computation + focused | 043_phillips_screwdriver_yaw090_external/handle | 2 | True | True | 19.80 | 20 | 2 | executable_grasp_found |
| 58 | Faster computation only | 043_phillips_screwdriver_yaw090_external/handle | 2 | True | True | 19.85 | 24 | 1 | executable_grasp_found |
| 59 | Baseline | 043_phillips_screwdriver_yaw090_external/handle | 2 | True | True | 31.60 | 24 | 3 | executable_grasp_found |
| 60 | Focused + path information | 043_phillips_screwdriver_yaw090_external/handle | 2 | True | True | 19.73 | 24 | 1 | executable_grasp_found |
| 61 | Faster computation only | 043_phillips_screwdriver_yaw090_external/metal | 2 | False | False | 20.71 | 28 | 2 | executable_grasp_found |
| 62 | Baseline | 043_phillips_screwdriver_yaw090_external/metal | 2 | True | True | 28.86 | 24 | 2 | executable_grasp_found |
| 63 | Faster computation + focused | 043_phillips_screwdriver_yaw090_external/metal | 2 | True | True | 21.53 | 25 | 1 | executable_grasp_found |
| 64 | Focused + path information | 043_phillips_screwdriver_yaw090_external/metal | 2 | True | True | 22.64 | 28 | 2 | executable_grasp_found |

## Failures under the primary rule

Only primary failures appear below. The earlier failure_phases.md uses a 3 mm all-contact rule. Link 8 is the palm, 9/10 are fingers and link 5 is an arm segment. Contact and failure can coincide without a single proven cause.

| Trial | Method | Direct evidence |
|---|---|---|
| 9 | Faster computation + focused | Execution incomplete. This phase recorded robot contact with an occluder link 8 |
| 10 | Faster computation only | Lifted, Minimum target normal force fraction per finger 0.0% / 0.0%, Below 80% on at least one finger. |
| 11 | Baseline | Lifted, Minimum target normal force fraction per finger 0.0% / 0.0%, Below 80% on at least one finger. |
| 12 | Focused + path information | Execution incomplete. This phase recorded robot contact with an occluder link 8 |
| 16 | Baseline | Execution phase failed |
| 17 | Baseline | Execution incomplete. This phase recorded robot contact with an occluder link 5 |
| 29 | Baseline | Execution incomplete. This phase recorded robot contact with an occluder link 8, Robot–occluder link 10 |
| 35 | Baseline | Lifted, Minimum target normal force fraction per finger 65.3% / 76.8%, Below 80% but passes at 50%, Sensitive to criterion. |
| 44 | Faster computation only | Lifted, Minimum target normal force fraction per finger 0.0% / 0.0%, Below 80% on at least one finger. |
| 49 | Baseline | Execution phase failed |
| 56 | Focused + path information | Execution incomplete. This phase recorded robot contact with an occluder link 5, Robot–occluder link 8 |
| 61 | Faster computation only | Execution incomplete. This phase recorded robot contact with an occluder link 5, Robot–occluder link 8, Robot–occluder link 10 |

## Interpretation and checks

- The reference uses recommended settings in a contemporaneous run. Historical results from 15/16 are kept separate.
- All four arms use shared checks, networks, views, stability and a motion weight of 0.25. Upstream ActiveGrasp is unchanged and excluded from this comparison.
- Compilation preserves contact decisions on static inputs. Online timing can still change the sampled frames and trajectories.
- Source and configuration hashes matched. See optimization_summary.json for paired initial joint and object states.
- Only past and present visible labels and depth enter the planner. Full geometry serves simulation and offline contact auditing.
- Grasp planning keeps the relaxed map and physical collisions. Contacts are reported by phase. Improved avoidance remains unverified.
- Two objects and fixed layouts form the development set. Sixteen attempts/method cannot establish generalization to novel objects or layouts, or statistical significance.
- Frames accumulate continuously. Execution can start as soon as stability and motion checks pass.
- Images/Videos illustrate individual examples. The report uses the complete batch.
