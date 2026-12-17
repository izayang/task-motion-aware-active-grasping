# GraspGen and task scoring in closed-loop simulation

Each trial starts under occlusion. The wrist camera moves, fuses observed geometry and labels, and supports candidate generation, pregrasp planning, closure and lift. GraspGen uses bilateral evidence, 12-frame rescoring and a threshold of 0.8. VGN uses its own voxel history and a threshold of 0.9. The comparison spans complete backends.

VGN still runs in parallel each frame to retain the original TSDF/recording chain. GraspGen controls its own proposals and stopping. Timings include auxiliary inference in all arms. Physics stays enabled. The subsequent complete/feedback arms check the full approach and endpoint without inflating obstacles or imposing a new unknown-space gate. The nomap setting removes only the grasp planning map. Camera planning uses observed geometry. See experiment_plan.json for settings.

| Method | Pickup | Strict task success | Mean total time | Mean fused frames | Mean view decisions |
|---|---:|---:|---:|---:|---:|
| Contact NBV + table penalty + stable selection | 15/16 | 11/16 | 27.94 s | 23.8 | 2.3 |
| Contact NBV + observed table penalty | 12/16 | 8/16 | 21.95 s | 19.1 | 1.5 |

## Individual trials

| Count | Object/Orientation | Part | Method | Pickup/Part | Time | Frames | Measured contacts and failure reason |
|---:|---|---|---|---|---:|---:|---|
| 1 | 025_mug_yaw000_external | Mug handle only | Contact NBV + table penalty + stable selection | True/True | 21.01s | 32 | Mug handle / Mug handle, Pickup with both fingers verified |
| 2 | 025_mug_yaw000_external | Mug handle only | Contact NBV + observed table penalty | True/False | 21.48s | 31 | Mug handle / Mug handle, Outer mug wall, Pickup, Off-target contact |
| 3 | 025_mug_yaw000_external | Outer and inner walls | Contact NBV + table penalty + stable selection | True/False | 29.15s | 20 | Unknown (over 3 mm from mesh) / Outer mug wall, Pickup, Unresolved contact |
| 4 | 025_mug_yaw000_external | Outer and inner walls | Contact NBV + observed table penalty | True/False | 22.84s | 14 | Unknown (over 3 mm from mesh) / Outer mug wall, Pickup, Unresolved contact |
| 5 | 025_mug_yaw090_external | Mug handle only | Contact NBV + observed table penalty | False/False | 16.65s | 27 | No contact / No contact, Execution stage ·  approach_execution_failed |
| 6 | 025_mug_yaw090_external | Mug handle only | Contact NBV + table penalty + stable selection | False/False | 22.62s | 28 | Outer mug wall / No contact, Execution stage ·  failed |
| 7 | 025_mug_yaw090_external | Outer and inner walls | Contact NBV + observed table penalty | True/True | 21.22s | 12 | Inner mug wall / Outer mug wall, Pickup with both fingers verified |
| 8 | 025_mug_yaw090_external | Outer and inner walls | Contact NBV + table penalty + stable selection | True/False | 38.94s | 24 | Unknown (over 3 mm from mesh) / Outer mug wall, Pickup, Unresolved contact |
| 9 | 043_phillips_screwdriver_yaw000_external | Handle only | Contact NBV + observed table penalty | False/False | 14.02s | 12 | No contact / No contact, Execution stage ·  approach_execution_failed |
| 10 | 043_phillips_screwdriver_yaw000_external | Handle only | Contact NBV + table penalty + stable selection | True/True | 22.13s | 16 | Handle / Handle, Pickup with both fingers verified |
| 11 | 043_phillips_screwdriver_yaw000_external | Metal shaft and tip | Contact NBV + table penalty + stable selection | True/True | 28.23s | 24 | Metal shaft / Metal shaft, Pickup with both fingers verified |
| 12 | 043_phillips_screwdriver_yaw000_external | Metal shaft and tip | Contact NBV + observed table penalty | False/False | 22.74s | 24 | No contact / No contact, Execution stage ·  grasp_pose_not_reached |
| 13 | 043_phillips_screwdriver_yaw090_external | Handle only | Contact NBV + table penalty + stable selection | True/True | 30.43s | 24 | Handle / Handle, Pickup with both fingers verified |
| 14 | 043_phillips_screwdriver_yaw090_external | Handle only | Contact NBV + observed table penalty | True/True | 25.41s | 19 | Handle / Handle, Pickup with both fingers verified |
| 15 | 043_phillips_screwdriver_yaw090_external | Metal shaft and tip | Contact NBV + observed table penalty | False/False | 21.89s | 16 | No contact / Metal shaft, Execution stage ·  failed |
| 16 | 043_phillips_screwdriver_yaw090_external | Metal shaft and tip | Contact NBV + table penalty + stable selection | True/True | 27.37s | 20 | Metal shaft / Metal shaft, Pickup with both fingers verified |
| 17 | 025_mug_yaw000_external | Mug handle only | Contact NBV + table penalty + stable selection | True/True | 20.59s | 28 | Mug handle / Mug handle, Pickup with both fingers verified |
| 18 | 025_mug_yaw000_external | Mug handle only | Contact NBV + observed table penalty | True/True | 20.09s | 28 | Mug handle / Mug handle, Pickup with both fingers verified |
| 19 | 025_mug_yaw000_external | Outer and inner walls | Contact NBV + table penalty + stable selection | True/True | 29.02s | 20 | Outer mug wall / Inner mug wall, Pickup with both fingers verified |
| 20 | 025_mug_yaw000_external | Outer and inner walls | Contact NBV + observed table penalty | True/False | 22.58s | 13 | Unknown (Distance from mesh above3mm), Outer mug wall / Outer mug wall, Pickup, Unresolved contact |
| 21 | 025_mug_yaw090_external | Mug handle only | Contact NBV + table penalty + stable selection | True/False | 22.13s | 30 | Mug handle, Outer mug wall / Mug handle, Pickup, Off-target contact |
| 22 | 025_mug_yaw090_external | Mug handle only | Contact NBV + observed table penalty | True/False | 23.53s | 26 | Inner mug wall / Outer mug wall, Pickup, Off-target contact |
| 23 | 025_mug_yaw090_external | Outer and inner walls | Contact NBV + table penalty + stable selection | True/False | 32.54s | 20 | Unknown (over 3 mm from mesh) / Outer mug wall, Pickup, Unresolved contact |
| 24 | 025_mug_yaw090_external | Outer and inner walls | Contact NBV + observed table penalty | True/True | 19.52s | 12 | Inner mug wall / Outer mug wall, Pickup with both fingers verified |
| 25 | 043_phillips_screwdriver_yaw000_external | Handle only | Contact NBV + observed table penalty | True/True | 21.13s | 13 | Handle / Handle, Pickup with both fingers verified |
| 26 | 043_phillips_screwdriver_yaw000_external | Handle only | Contact NBV + table penalty + stable selection | True/True | 33.47s | 23 | Handle / Handle, Pickup with both fingers verified |
| 27 | 043_phillips_screwdriver_yaw000_external | Metal shaft and tip | Contact NBV + table penalty + stable selection | True/True | 28.03s | 24 | Metal shaft / Metal shaft, Pickup with both fingers verified |
| 28 | 043_phillips_screwdriver_yaw000_external | Metal shaft and tip | Contact NBV + observed table penalty | True/True | 29.39s | 24 | Metal shaft / Metal shaft, Pickup with both fingers verified |
| 29 | 043_phillips_screwdriver_yaw090_external | Handle only | Contact NBV + observed table penalty | True/True | 25.46s | 20 | Handle / Handle, Pickup with both fingers verified |
| 30 | 043_phillips_screwdriver_yaw090_external | Handle only | Contact NBV + table penalty + stable selection | True/True | 32.58s | 24 | Handle / Handle, Pickup with both fingers verified |
| 31 | 043_phillips_screwdriver_yaw090_external | Metal shaft and tip | Contact NBV + observed table penalty | True/True | 23.21s | 15 | Metal shaft / Metal shaft, Pickup with both fingers verified |
| 32 | 043_phillips_screwdriver_yaw090_external | Metal shaft and tip | Contact NBV + table penalty + stable selection | True/True | 28.76s | 24 | Metal shaft / Metal shaft, Pickup with both fingers verified |

## Metrics and scope

- A pickup requires a lift over 2 cm, final bilateral contact and a hold of at least 30 physics frames at 60 Hz.
- A part success also requires all contacts on both fingers in the last 0.5 s to belong to allowed regions. Contacts farther than 3 mm from the visual surface are uncertain. Only the offline audit uses full meshes and object poses.
- Frames count fusion/inference steps. A stable candidate can stop observation before the 80-frame cap.
- Total time includes observation, both networks, candidate selection, view scoring/planning and execution. It excludes reset, model startup and warm-up.
- Fixed development scenes and repeats are diagnostic. The logs preserve initial states, unexpected contacts, scores, candidate histories and physics steps. Generalization remains untested.
- Part boxes use visible points. Hidden regions remain unknown and cannot be treated as free space. New grasps require observed contact evidence on both sides.
