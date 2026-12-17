# GraspGen and task scoring in closed-loop simulation

Each trial starts under occlusion. The wrist camera moves, fuses observed geometry and labels, and supports candidate generation, pregrasp planning, closure and lift. GraspGen uses bilateral evidence, 12-frame rescoring and a threshold of 0.8. VGN uses its own voxel history and a threshold of 0.9. The comparison spans complete backends.

VGN still runs in parallel each frame to retain the original TSDF/recording chain. GraspGen controls its own proposals and stopping. Timings include auxiliary inference in all arms. Physics stays enabled. The subsequent complete/feedback arms check the full approach and endpoint without inflating obstacles or imposing a new unknown-space gate. The nomap setting removes only the grasp planning map. Camera planning uses observed geometry. See experiment_plan.json for settings.

| Method | Pickup | Strict task success | Mean total time | Mean fused frames | Mean view decisions |
|---|---:|---:|---:|---:|---:|
| VGN Region NBV + same executor | 5/16 | 4/16 | 24.65 s | 57.5 | 3.1 |
| Contact verification + same executor | 7/16 | 6/16 | 19.99 s | 18.4 | 1.5 |
| Contact NBV + approach feedback | 7/16 | 4/16 | 69.53 s | 40.8 | 4.1 |
| GraspGen Region NBV + same executor | 8/16 | 6/16 | 20.92 s | 19.6 | 1.6 |
| GraspGen Contact NBV + no grasp scene | 9/16 | 7/16 | 20.86 s | 19.7 | 1.7 |

## Individual trials

| Count | Object/Orientation | Part | Method | Pickup/Part | Time | Frames | Measured contacts and failure reason |
|---:|---|---|---|---|---:|---:|---|
| 1 | 025_mug_yaw000_external | Mug handle only | VGN Region NBV + same executor | False/False | 29.43s | 80 | No contact / No contact, No stable reachable part grasp ·  maximum_observations |
| 2 | 025_mug_yaw000_external | Mug handle only | Contact verification + same executor | True/True | 21.34s | 29 | Mug handle / Mug handle, Pickup with both fingers verified |
| 3 | 025_mug_yaw000_external | Mug handle only | Contact NBV + approach feedback | True/True | 17.83s | 24 | Mug handle / Mug handle, Pickup with both fingers verified |
| 4 | 025_mug_yaw000_external | Mug handle only | GraspGen Region NBV + same executor | True/True | 20.49s | 28 | Mug handle / Mug handle, Pickup with both fingers verified |
| 5 | 025_mug_yaw000_external | Mug handle only | GraspGen Contact NBV + no grasp scene | True/True | 25.28s | 40 | Mug handle / Mug handle, Pickup with both fingers verified |
| 6 | 025_mug_yaw000_external | Outer and inner walls | VGN Region NBV + same executor | False/False | 26.52s | 80 | No contact / No contact, No stable reachable part grasp ·  maximum_observations |
| 7 | 025_mug_yaw000_external | Outer and inner walls | Contact verification + same executor | False/False | 22.23s | 12 | No contact / No contact, Execution stage ·  failed |
| 8 | 025_mug_yaw000_external | Outer and inner walls | GraspGen Contact NBV + no grasp scene | True/True | 22.02s | 14 | Outer mug wall / Inner mug wall, Pickup with both fingers verified |
| 9 | 025_mug_yaw000_external | Outer and inner walls | GraspGen Region NBV + same executor | True/False | 24.10s | 16 | Mug handle, Outer mug wall / Outer mug wall, Inner mug wall, Pickup, Off-target contact |
| 10 | 025_mug_yaw000_external | Outer and inner walls | Contact NBV + approach feedback | True/False | 28.85s | 20 | Unknown (over 3 mm from mesh) / Outer mug wall, Pickup, Unresolved contact |
| 11 | 025_mug_yaw090_external | Mug handle only | GraspGen Region NBV + same executor | True/True | 23.71s | 30 | Mug handle / Mug handle, Pickup with both fingers verified |
| 12 | 025_mug_yaw090_external | Mug handle only | Contact verification + same executor | True/True | 22.37s | 32 | Mug handle / Mug handle, Pickup with both fingers verified |
| 13 | 025_mug_yaw090_external | Mug handle only | GraspGen Contact NBV + no grasp scene | False/False | 18.29s | 27 | No contact / No contact, Execution stage ·  approach_execution_failed |
| 14 | 025_mug_yaw090_external | Mug handle only | Contact NBV + approach feedback | False/False | 40.86s | 80 | No contact / No contact, No feasible part grasp after feedback ·  maximum_observations |
| 15 | 025_mug_yaw090_external | Mug handle only | VGN Region NBV + same executor | False/False | 25.44s | 80 | No contact / No contact, No stable reachable part grasp ·  maximum_observations |
| 16 | 025_mug_yaw090_external | Outer and inner walls | GraspGen Contact NBV + no grasp scene | True/False | 19.39s | 12 | Outer mug wall / Unknown (Distance from mesh above3mm), Pickup, Unresolved contact |
| 17 | 025_mug_yaw090_external | Outer and inner walls | Contact NBV + approach feedback | True/False | 97.80s | 33 | Outer mug wall / Unknown (Distance from mesh above3mm), Outer mug wall, Pickup, Unresolved contact |
| 18 | 025_mug_yaw090_external | Outer and inner walls | VGN Region NBV + same executor | False/False | 20.99s | 33 | No contact / Outer mug wall, Execution stage ·  failed |
| 19 | 025_mug_yaw090_external | Outer and inner walls | GraspGen Region NBV + same executor | True/True | 23.38s | 12 | Inner mug wall / Outer mug wall, Pickup with both fingers verified |
| 20 | 025_mug_yaw090_external | Outer and inner walls | Contact verification + same executor | True/True | 22.09s | 12 | Inner mug wall / Outer mug wall, Pickup with both fingers verified |
| 21 | 043_phillips_screwdriver_yaw000_external | Handle only | Contact NBV + approach feedback | False/False | 15.39s | 12 | No contact / No contact, Execution stage ·  grasp_pose_not_reached |
| 22 | 043_phillips_screwdriver_yaw000_external | Handle only | GraspGen Contact NBV + no grasp scene | False/False | 15.30s | 12 | No contact / No contact, Execution stage ·  grasp_pose_not_reached |
| 23 | 043_phillips_screwdriver_yaw000_external | Handle only | Contact verification + same executor | False/False | 13.98s | 12 | No contact / No contact, Execution stage ·  approach_execution_failed |
| 24 | 043_phillips_screwdriver_yaw000_external | Handle only | VGN Region NBV + same executor | True/True | 19.76s | 27 | Handle / Handle, Pickup with both fingers verified |
| 25 | 043_phillips_screwdriver_yaw000_external | Handle only | GraspGen Region NBV + same executor | False/False | 15.59s | 12 | No contact / No contact, Execution stage ·  approach_execution_failed |
| 26 | 043_phillips_screwdriver_yaw000_external | Metal shaft and tip | GraspGen Contact NBV + no grasp scene | True/True | 28.46s | 24 | Metal shaft / Metal shaft, Pickup with both fingers verified |
| 27 | 043_phillips_screwdriver_yaw000_external | Metal shaft and tip | Contact NBV + approach feedback | False/False | 146.56s | 74 | No contact / No contact, No feasible part grasp after feedback ·  maximum_decisions |
| 28 | 043_phillips_screwdriver_yaw000_external | Metal shaft and tip | VGN Region NBV + same executor | False/False | 27.87s | 80 | No contact / No contact, No stable reachable part grasp ·  maximum_observations |
| 29 | 043_phillips_screwdriver_yaw000_external | Metal shaft and tip | Contact verification + same executor | False/False | 16.21s | 18 | No contact / No contact, Execution stage ·  approach_execution_failed |
| 30 | 043_phillips_screwdriver_yaw000_external | Metal shaft and tip | GraspGen Region NBV + same executor | False/False | 22.60s | 24 | No contact / No contact, Execution stage ·  grasp_pose_not_reached |
| 31 | 043_phillips_screwdriver_yaw090_external | Handle only | Contact verification + same executor | False/False | 22.59s | 20 | Handle / Handle, Execution stage ·  grasp_pose_not_reached |
| 32 | 043_phillips_screwdriver_yaw090_external | Handle only | VGN Region NBV + same executor | True/True | 17.94s | 21 | Handle / Handle, Pickup with both fingers verified |
| 33 | 043_phillips_screwdriver_yaw090_external | Handle only | Contact NBV + approach feedback | True/True | 35.51s | 20 | Handle / Handle, Pickup with both fingers verified |
| 34 | 043_phillips_screwdriver_yaw090_external | Handle only | GraspGen Region NBV + same executor | False/False | 26.18s | 24 | Metal shaft / No contact, Execution stage ·  approach_execution_failed |
| 35 | 043_phillips_screwdriver_yaw090_external | Handle only | GraspGen Contact NBV + no grasp scene | False/False | 23.33s | 20 | No contact / No contact, Execution stage ·  approach_execution_failed |
| 36 | 043_phillips_screwdriver_yaw090_external | Metal shaft and tip | GraspGen Contact NBV + no grasp scene | False/False | 15.55s | 12 | No contact / No contact, Execution stage ·  approach_execution_failed |
| 37 | 043_phillips_screwdriver_yaw090_external | Metal shaft and tip | GraspGen Region NBV + same executor | False/False | 15.59s | 15 | No contact / No contact, Execution stage ·  approach_execution_failed |
| 38 | 043_phillips_screwdriver_yaw090_external | Metal shaft and tip | Contact NBV + approach feedback | False/False | 162.89s | 62 | No contact / No contact, No feasible part grasp after feedback ·  maximum_decisions |
| 39 | 043_phillips_screwdriver_yaw090_external | Metal shaft and tip | VGN Region NBV + same executor | False/False | 29.77s | 80 | No contact / No contact, No stable reachable part grasp ·  maximum_observations |
| 40 | 043_phillips_screwdriver_yaw090_external | Metal shaft and tip | Contact verification + same executor | False/False | 14.34s | 12 | No contact / No contact, Execution stage ·  approach_execution_failed |
| 41 | 025_mug_yaw000_external | Mug handle only | GraspGen Contact NBV + no grasp scene | True/True | 21.47s | 32 | Mug handle / Mug handle, Pickup with both fingers verified |
| 42 | 025_mug_yaw000_external | Mug handle only | VGN Region NBV + same executor | False/False | 29.26s | 80 | No contact / No contact, No stable reachable part grasp ·  maximum_observations |
| 43 | 025_mug_yaw000_external | Mug handle only | GraspGen Region NBV + same executor | True/True | 20.64s | 28 | Mug handle / Mug handle, Pickup with both fingers verified |
| 44 | 025_mug_yaw000_external | Mug handle only | Contact NBV + approach feedback | True/True | 21.80s | 32 | Mug handle / Mug handle, Pickup with both fingers verified |
| 45 | 025_mug_yaw000_external | Mug handle only | Contact verification + same executor | True/False | 17.79s | 24 | Mug handle, Outer mug wall / Mug handle, Pickup, Off-target contact |
| 46 | 025_mug_yaw000_external | Outer and inner walls | GraspGen Contact NBV + no grasp scene | True/False | 24.39s | 16 | Unknown (Distance from mesh above3mm), Outer mug wall / Mug handle, Outer mug wall, Pickup, Unresolved contact |
| 47 | 025_mug_yaw000_external | Outer and inner walls | GraspGen Region NBV + same executor | True/True | 29.15s | 20 | Outer mug wall / Inner mug wall, Pickup with both fingers verified |
| 48 | 025_mug_yaw000_external | Outer and inner walls | Contact verification + same executor | True/True | 21.14s | 12 | Outer mug wall / Inner mug wall, Pickup with both fingers verified |
| 49 | 025_mug_yaw000_external | Outer and inner walls | VGN Region NBV + same executor | False/False | 23.42s | 40 | No contact / Outer mug wall, Execution stage ·  failed |
| 50 | 025_mug_yaw000_external | Outer and inner walls | Contact NBV + approach feedback | True/True | 33.13s | 20 | Outer mug wall / Inner mug wall, Pickup with both fingers verified |
| 51 | 025_mug_yaw090_external | Mug handle only | GraspGen Region NBV + same executor | False/False | 16.17s | 24 | No contact / No contact, Execution stage ·  approach_execution_failed |
| 52 | 025_mug_yaw090_external | Mug handle only | VGN Region NBV + same executor | False/False | 25.15s | 80 | No contact / No contact, No stable reachable part grasp ·  maximum_observations |
| 53 | 025_mug_yaw090_external | Mug handle only | GraspGen Contact NBV + no grasp scene | False/False | 14.82s | 22 | No contact / No contact, Execution stage ·  approach_execution_failed |
| 54 | 025_mug_yaw090_external | Mug handle only | Contact NBV + approach feedback | False/False | 65.39s | 80 | No contact / No contact, No feasible part grasp after feedback ·  maximum_observations |
| 55 | 025_mug_yaw090_external | Mug handle only | Contact verification + same executor | True/True | 20.81s | 24 | Mug handle / Mug handle, Pickup with both fingers verified |
| 56 | 025_mug_yaw090_external | Outer and inner walls | Contact verification + same executor | False/False | 19.30s | 12 | No contact / No contact, Execution stage ·  approach_execution_failed |
| 57 | 025_mug_yaw090_external | Outer and inner walls | GraspGen Contact NBV + no grasp scene | True/True | 19.14s | 12 | Inner mug wall / Outer mug wall, Pickup with both fingers verified |
| 58 | 025_mug_yaw090_external | Outer and inner walls | VGN Region NBV + same executor | True/False | 21.53s | 32 | Unknown (Distance from mesh above3mm), Outer mug wall / Outer mug wall, Pickup, Unresolved contact |
| 59 | 025_mug_yaw090_external | Outer and inner walls | GraspGen Region NBV + same executor | True/False | 19.65s | 12 | Outer mug wall / Unknown (Distance from mesh above3mm), Pickup, Unresolved contact |
| 60 | 025_mug_yaw090_external | Outer and inner walls | Contact NBV + approach feedback | True/False | 57.78s | 22 | Outer mug wall / Unknown (Distance from mesh above3mm), Inner mug wall, Pickup, Unresolved contact |
| 61 | 043_phillips_screwdriver_yaw000_external | Handle only | Contact verification + same executor | False/False | 15.40s | 12 | No contact / No contact, Execution stage ·  approach_execution_failed |
| 62 | 043_phillips_screwdriver_yaw000_external | Handle only | Contact NBV + approach feedback | False/False | 25.32s | 12 | No contact / Handle, Execution stage ·  grasp_pose_not_reached |
| 63 | 043_phillips_screwdriver_yaw000_external | Handle only | GraspGen Contact NBV + no grasp scene | True/True | 19.39s | 12 | Handle / Handle, Pickup with both fingers verified |
| 64 | 043_phillips_screwdriver_yaw000_external | Handle only | VGN Region NBV + same executor | True/True | 21.52s | 26 | Handle / Handle, Pickup with both fingers verified |
| 65 | 043_phillips_screwdriver_yaw000_external | Handle only | GraspGen Region NBV + same executor | False/False | 15.03s | 12 | No contact / Handle, Execution stage ·  grasp_pose_not_reached |
| 66 | 043_phillips_screwdriver_yaw000_external | Metal shaft and tip | Contact NBV + approach feedback | False/False | 185.68s | 80 | No contact / No contact, Execution stage ·  grasp_pose_not_reached |
| 67 | 043_phillips_screwdriver_yaw000_external | Metal shaft and tip | Contact verification + same executor | True/True | 27.15s | 28 | Metal shaft / Metal shaft, Pickup with both fingers verified |
| 68 | 043_phillips_screwdriver_yaw000_external | Metal shaft and tip | GraspGen Contact NBV + no grasp scene | True/True | 28.17s | 24 | Metal shaft / Metal shaft, Pickup with both fingers verified |
| 69 | 043_phillips_screwdriver_yaw000_external | Metal shaft and tip | VGN Region NBV + same executor | False/False | 29.72s | 80 | No contact / No contact, No stable reachable part grasp ·  maximum_observations |
| 70 | 043_phillips_screwdriver_yaw000_external | Metal shaft and tip | GraspGen Region NBV + same executor | True/True | 27.65s | 24 | Metal shaft / Metal shaft, Pickup with both fingers verified |
| 71 | 043_phillips_screwdriver_yaw090_external | Handle only | GraspGen Region NBV + same executor | False/False | 20.22s | 20 | No contact / No contact, Execution stage ·  approach_execution_failed |
| 72 | 043_phillips_screwdriver_yaw090_external | Handle only | VGN Region NBV + same executor | True/True | 18.15s | 21 | Handle / Handle, Pickup with both fingers verified |
| 73 | 043_phillips_screwdriver_yaw090_external | Handle only | Contact verification + same executor | False/False | 20.23s | 20 | No contact / No contact, Execution stage ·  approach_execution_failed |
| 74 | 043_phillips_screwdriver_yaw090_external | Handle only | Contact NBV + approach feedback | False/False | 30.84s | 20 | No contact / Handle, Execution stage ·  grasp_pose_not_reached |
| 75 | 043_phillips_screwdriver_yaw090_external | Handle only | GraspGen Contact NBV + no grasp scene | False/False | 20.98s | 20 | Handle / No contact, Execution stage ·  approach_execution_failed |
| 76 | 043_phillips_screwdriver_yaw090_external | Metal shaft and tip | Contact verification + same executor | False/False | 22.93s | 16 | No contact / No contact, Execution stage ·  approach_execution_failed |
| 77 | 043_phillips_screwdriver_yaw090_external | Metal shaft and tip | GraspGen Contact NBV + no grasp scene | False/False | 17.72s | 16 | No contact / No contact, Execution stage ·  approach_execution_failed |
| 78 | 043_phillips_screwdriver_yaw090_external | Metal shaft and tip | Contact NBV + approach feedback | False/False | 146.84s | 62 | No contact / No contact, No feasible part grasp after feedback ·  maximum_decisions |
| 79 | 043_phillips_screwdriver_yaw090_external | Metal shaft and tip | VGN Region NBV + same executor | False/False | 27.91s | 80 | No contact / No contact, No stable reachable part grasp ·  maximum_observations |
| 80 | 043_phillips_screwdriver_yaw090_external | Metal shaft and tip | GraspGen Region NBV + same executor | False/False | 14.52s | 12 | No contact / No contact, Execution stage ·  approach_execution_failed |

## Metrics and scope

- A pickup requires a lift over 2 cm, final bilateral contact and a hold of at least 30 physics frames at 60 Hz.
- A part success also requires all contacts on both fingers in the last 0.5 s to belong to allowed regions. Contacts farther than 3 mm from the visual surface are uncertain. Only the offline audit uses full meshes and object poses.
- Frames count fusion/inference steps. A stable candidate can stop observation before the 80-frame cap.
- Total time includes observation, both networks, candidate selection, view scoring/planning and execution. It excludes reset, model startup and warm-up.
- Fixed development scenes and repeats are diagnostic. The logs preserve initial states, unexpected contacts, scores, candidate histories and physics steps. Generalization remains untested.
- Part boxes use visible points. Hidden regions remain unknown and cannot be treated as free space. New grasps require observed contact evidence on both sides.
