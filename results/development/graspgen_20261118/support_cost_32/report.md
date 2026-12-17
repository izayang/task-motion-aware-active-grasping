# GraspGen and task scoring in closed-loop simulation

Each trial starts under occlusion. The wrist camera moves, fuses observed geometry and labels, and supports candidate generation, pregrasp planning, closure and lift. GraspGen uses bilateral evidence, 12-frame rescoring and a threshold of 0.8. VGN uses its own voxel history and a threshold of 0.9. The comparison spans complete backends.

VGN still runs in parallel each frame to retain the original TSDF/recording chain. GraspGen controls its own proposals and stopping. Timings include auxiliary inference in all arms. Physics stays enabled. The subsequent complete/feedback arms check the full approach and endpoint without inflating obstacles or imposing a new unknown-space gate. The nomap setting removes only the grasp planning map. Camera planning uses observed geometry. See experiment_plan.json for settings.

| Method | Pickup | Strict task success | Mean total time | Mean fused frames | Mean view decisions |
|---|---:|---:|---:|---:|---:|
| GraspGen Contact NBV + no grasp scene | 9/16 | 8/16 | 21.48 s | 19.8 | 1.8 |
| Contact NBV + observed table penalty | 11/16 | 10/16 | 21.39 s | 18.8 | 1.3 |

## Individual trials

| Count | Object/Orientation | Part | Method | Pickup/Part | Time | Frames | Measured contacts and failure reason |
|---:|---|---|---|---|---:|---:|---|
| 1 | 025_mug_yaw000_external | Mug handle only | GraspGen Contact NBV + no grasp scene | True/True | 20.22s | 25 | Mug handle / Mug handle, Pickup with both fingers verified |
| 2 | 025_mug_yaw000_external | Mug handle only | Contact NBV + observed table penalty | True/True | 17.57s | 24 | Mug handle / Mug handle, Pickup with both fingers verified |
| 3 | 025_mug_yaw000_external | Outer and inner walls | GraspGen Contact NBV + no grasp scene | True/False | 23.88s | 16 | Outer mug wall / Mug handle, Outer mug wall, Pickup, Off-target contact |
| 4 | 025_mug_yaw000_external | Outer and inner walls | Contact NBV + observed table penalty | True/True | 22.22s | 13 | Outer mug wall / Inner mug wall, Pickup with both fingers verified |
| 5 | 025_mug_yaw090_external | Mug handle only | Contact NBV + observed table penalty | False/False | 15.91s | 24 | No contact / No contact, Execution stage ·  approach_execution_failed |
| 6 | 025_mug_yaw090_external | Mug handle only | GraspGen Contact NBV + no grasp scene | True/True | 23.10s | 25 | Mug handle / Mug handle, Pickup with both fingers verified |
| 7 | 025_mug_yaw090_external | Outer and inner walls | Contact NBV + observed table penalty | True/True | 21.51s | 12 | Outer mug wall, Inner mug wall / Outer mug wall, Pickup with both fingers verified |
| 8 | 025_mug_yaw090_external | Outer and inner walls | GraspGen Contact NBV + no grasp scene | True/True | 20.95s | 12 | Inner mug wall / Outer mug wall, Pickup with both fingers verified |
| 9 | 043_phillips_screwdriver_yaw000_external | Handle only | Contact NBV + observed table penalty | False/False | 21.56s | 13 | Handle / Handle, Execution stage ·  grasp_pose_not_reached |
| 10 | 043_phillips_screwdriver_yaw000_external | Handle only | GraspGen Contact NBV + no grasp scene | False/False | 15.61s | 12 | No contact / No contact, Execution stage ·  approach_execution_failed |
| 11 | 043_phillips_screwdriver_yaw000_external | Metal shaft and tip | Contact NBV + observed table penalty | False/False | 23.57s | 24 | No contact / No contact, Execution stage ·  grasp_pose_not_reached |
| 12 | 043_phillips_screwdriver_yaw000_external | Metal shaft and tip | GraspGen Contact NBV + no grasp scene | True/True | 29.48s | 24 | Metal shaft / Metal shaft, Pickup with both fingers verified |
| 13 | 043_phillips_screwdriver_yaw090_external | Handle only | Contact NBV + observed table penalty | True/True | 25.93s | 20 | Handle / Handle, Pickup with both fingers verified |
| 14 | 043_phillips_screwdriver_yaw090_external | Handle only | GraspGen Contact NBV + no grasp scene | False/False | 23.92s | 24 | No contact / No contact, Execution stage ·  approach_execution_failed |
| 15 | 043_phillips_screwdriver_yaw090_external | Metal shaft and tip | Contact NBV + observed table penalty | True/True | 23.46s | 18 | Metal shaft / Metal shaft, Pickup with both fingers verified |
| 16 | 043_phillips_screwdriver_yaw090_external | Metal shaft and tip | GraspGen Contact NBV + no grasp scene | False/False | 14.98s | 12 | No contact / No contact, Execution stage ·  approach_execution_failed |
| 17 | 025_mug_yaw000_external | Mug handle only | GraspGen Contact NBV + no grasp scene | True/True | 20.01s | 28 | Mug handle / Mug handle, Pickup with both fingers verified |
| 18 | 025_mug_yaw000_external | Mug handle only | Contact NBV + observed table penalty | True/True | 17.40s | 24 | Mug handle / Mug handle, Pickup with both fingers verified |
| 19 | 025_mug_yaw000_external | Outer and inner walls | GraspGen Contact NBV + no grasp scene | True/True | 25.65s | 16 | Outer mug wall / Inner mug wall, Pickup with both fingers verified |
| 20 | 025_mug_yaw000_external | Outer and inner walls | Contact NBV + observed table penalty | True/False | 19.72s | 12 | Unknown (over 3 mm from mesh) / Outer mug wall, Pickup, Unresolved contact |
| 21 | 025_mug_yaw090_external | Mug handle only | Contact NBV + observed table penalty | True/True | 21.78s | 26 | Mug handle / Mug handle, Pickup with both fingers verified |
| 22 | 025_mug_yaw090_external | Mug handle only | GraspGen Contact NBV + no grasp scene | False/False | 16.77s | 27 | No contact / No contact, Execution stage ·  approach_execution_failed |
| 23 | 025_mug_yaw090_external | Outer and inner walls | Contact NBV + observed table penalty | True/True | 19.50s | 12 | Inner mug wall / Outer mug wall, Pickup with both fingers verified |
| 24 | 025_mug_yaw090_external | Outer and inner walls | GraspGen Contact NBV + no grasp scene | True/True | 19.70s | 12 | Inner mug wall / Outer mug wall, Pickup with both fingers verified |
| 25 | 043_phillips_screwdriver_yaw000_external | Handle only | GraspGen Contact NBV + no grasp scene | False/False | 14.94s | 12 | No contact / No contact, Execution stage ·  approach_execution_failed |
| 26 | 043_phillips_screwdriver_yaw000_external | Handle only | Contact NBV + observed table penalty | True/True | 21.77s | 15 | Handle / Handle, Pickup with both fingers verified |
| 27 | 043_phillips_screwdriver_yaw000_external | Metal shaft and tip | Contact NBV + observed table penalty | False/False | 23.70s | 24 | No contact / No contact, Execution stage ·  grasp_pose_not_reached |
| 28 | 043_phillips_screwdriver_yaw000_external | Metal shaft and tip | GraspGen Contact NBV + no grasp scene | True/True | 28.31s | 28 | Metal shaft / Metal shaft, Pickup with both fingers verified |
| 29 | 043_phillips_screwdriver_yaw090_external | Handle only | GraspGen Contact NBV + no grasp scene | False/False | 20.86s | 20 | Handle / No contact, Execution stage ·  grasp_pose_not_reached |
| 30 | 043_phillips_screwdriver_yaw090_external | Handle only | Contact NBV + observed table penalty | True/True | 25.73s | 20 | Handle / Handle, Pickup with both fingers verified |
| 31 | 043_phillips_screwdriver_yaw090_external | Metal shaft and tip | Contact NBV + observed table penalty | False/False | 20.97s | 20 | No contact / No contact, Execution stage ·  retreat_execution_failed |
| 32 | 043_phillips_screwdriver_yaw090_external | Metal shaft and tip | GraspGen Contact NBV + no grasp scene | False/False | 25.26s | 24 | No contact / No contact, Execution stage ·  approach_execution_failed |

## Metrics and scope

- A pickup requires a lift over 2 cm, final bilateral contact and a hold of at least 30 physics frames at 60 Hz.
- A part success also requires all contacts on both fingers in the last 0.5 s to belong to allowed regions. Contacts farther than 3 mm from the visual surface are uncertain. Only the offline audit uses full meshes and object poses.
- Frames count fusion/inference steps. A stable candidate can stop observation before the 80-frame cap.
- Total time includes observation, both networks, candidate selection, view scoring/planning and execution. It excludes reset, model startup and warm-up.
- Fixed development scenes and repeats are diagnostic. The logs preserve initial states, unexpected contacts, scores, candidate histories and physics steps. Generalization remains untested.
- Part boxes use visible points. Hidden regions remain unknown and cannot be treated as free space. New grasps require observed contact evidence on both sides.
