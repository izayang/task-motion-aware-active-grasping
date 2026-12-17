# GraspGen and task scoring in closed-loop simulation

Each trial starts under occlusion. The wrist camera moves, fuses observed geometry and labels, and supports candidate generation, pregrasp planning, closure and lift. GraspGen uses bilateral evidence, 12-frame rescoring and a threshold of 0.8. VGN uses its own voxel history and a threshold of 0.9. The comparison spans complete backends.

VGN runs on every frame to preserve the reconstruction and logging pipeline. GraspGen controls proposals and stopping in its own arms. Timings include both networks. Physical collisions remain enabled.

| Method | Pickup | Strict task success | Mean total time | Mean fused frames | Mean view decisions |
|---|---:|---:|---:|---:|---:|
| GraspGen + contact evidence NBV | 7/16 | 4/16 | 16.64 s | 20.2 | 1.2 |
| GraspGen part-guided sampling + region NBV | 5/16 | 3/16 | 16.29 s | 19.7 | 1.2 |
| GraspGen + geometry NBV | 3/16 | 1/16 | 14.67 s | 19.0 | 1.2 |
| GraspGen standard sampling + region NBV | 5/16 | 2/16 | 18.02 s | 28.8 | 1.6 |
| VGN + Part region NBV | 5/16 | 4/16 | 24.12 s | 56.9 | 3.0 |

## Individual trials

| Count | Object/Orientation | Part | Method | Pickup/Part | Time | Frames | Measured contacts and failure reason |
|---:|---|---|---|---|---:|---:|---|
| 1 | 025_mug_yaw000_external | Mug handle only | GraspGen + contact evidence NBV | False/False | 15.24s | 28 | No contact / No contact, Execution stage ·  no_motion_plan_found |
| 2 | 025_mug_yaw000_external | Mug handle only | GraspGen part-guided sampling + region NBV | True/False | 17.96s | 20 | Inner mug wall / Mug handle, Pickup, Off-target contact |
| 3 | 025_mug_yaw000_external | Mug handle only | GraspGen + geometry NBV | False/False | 12.71s | 24 | No contact / No contact, Execution stage ·  no_motion_plan_found |
| 4 | 025_mug_yaw000_external | Mug handle only | GraspGen standard sampling + region NBV | True/False | 18.58s | 24 | Inner mug wall / Mug handle, Outer mug wall, Pickup, Off-target contact |
| 5 | 025_mug_yaw000_external | Mug handle only | VGN + Part region NBV | False/False | 27.66s | 80 | No contact / No contact, No stable reachable part grasp ·  maximum_observations |
| 6 | 025_mug_yaw000_external | Outer and inner walls | GraspGen standard sampling + region NBV | True/False | 17.64s | 20 | Unknown (over 3 mm from mesh) / Outer mug wall, Pickup, Unresolved contact |
| 7 | 025_mug_yaw000_external | Outer and inner walls | GraspGen + geometry NBV | True/False | 21.31s | 20 | Unknown (over 3 mm from mesh) / Outer mug wall, Pickup, Unresolved contact |
| 8 | 025_mug_yaw000_external | Outer and inner walls | GraspGen + contact evidence NBV | True/True | 19.07s | 16 | Outer mug wall / Inner mug wall, Pickup with both fingers verified |
| 9 | 025_mug_yaw000_external | Outer and inner walls | GraspGen part-guided sampling + region NBV | False/False | 15.08s | 20 | No contact / No contact, Execution stage ·  no_motion_plan_found |
| 10 | 025_mug_yaw000_external | Outer and inner walls | VGN + Part region NBV | True/False | 23.46s | 41 | Mug handle / Outer mug wall, Pickup, Off-target contact |
| 11 | 025_mug_yaw090_external | Mug handle only | GraspGen + geometry NBV | False/False | 12.72s | 24 | No contact / No contact, Execution stage ·  no_motion_plan_found |
| 12 | 025_mug_yaw090_external | Mug handle only | GraspGen standard sampling + region NBV | False/False | 26.55s | 80 | No contact / No contact, No stable reachable part grasp ·  maximum_observations |
| 13 | 025_mug_yaw090_external | Mug handle only | GraspGen + contact evidence NBV | False/False | 16.15s | 32 | No contact / No contact, Execution stage ·  no_motion_plan_found |
| 14 | 025_mug_yaw090_external | Mug handle only | VGN + Part region NBV | False/False | 26.35s | 80 | No contact / No contact, No stable reachable part grasp ·  maximum_observations |
| 15 | 025_mug_yaw090_external | Mug handle only | GraspGen part-guided sampling + region NBV | False/False | 12.53s | 24 | No contact / No contact, Execution stage ·  no_motion_plan_found |
| 16 | 025_mug_yaw090_external | Outer and inner walls | GraspGen + contact evidence NBV | True/True | 17.63s | 12 | Inner mug wall / Outer mug wall, Pickup with both fingers verified |
| 17 | 025_mug_yaw090_external | Outer and inner walls | GraspGen part-guided sampling + region NBV | False/False | 10.91s | 12 | No contact / No contact, Execution stage ·  no_motion_plan_found |
| 18 | 025_mug_yaw090_external | Outer and inner walls | GraspGen + geometry NBV | False/False | 11.03s | 12 | No contact / No contact, Execution stage ·  no_motion_plan_found |
| 19 | 025_mug_yaw090_external | Outer and inner walls | GraspGen standard sampling + region NBV | False/False | 9.62s | 12 | No contact / No contact, Execution stage ·  no_motion_plan_found |
| 20 | 025_mug_yaw090_external | Outer and inner walls | VGN + Part region NBV | False/False | 21.47s | 32 | No contact / Unknown (Distance from mesh above3mm), Execution stage ·  failed |
| 21 | 043_phillips_screwdriver_yaw000_external | Handle only | GraspGen + geometry NBV | False/False | 20.54s | 12 | Handle / No contact, Execution stage ·  failed |
| 22 | 043_phillips_screwdriver_yaw000_external | Handle only | GraspGen standard sampling + region NBV | False/False | 9.84s | 12 | No contact / No contact, Execution stage ·  no_motion_plan_found |
| 23 | 043_phillips_screwdriver_yaw000_external | Handle only | GraspGen + contact evidence NBV | False/False | 13.02s | 16 | No contact / No contact, Execution stage ·  no_motion_plan_found |
| 24 | 043_phillips_screwdriver_yaw000_external | Handle only | VGN + Part region NBV | True/True | 16.78s | 14 | Handle / Handle, Pickup with both fingers verified |
| 25 | 043_phillips_screwdriver_yaw000_external | Handle only | GraspGen part-guided sampling + region NBV | False/False | 19.44s | 12 | Handle / No contact, Execution stage ·  failed |
| 26 | 043_phillips_screwdriver_yaw000_external | Metal shaft and tip | GraspGen part-guided sampling + region NBV | False/False | 15.40s | 28 | No contact / No contact, Execution stage ·  no_motion_plan_found |
| 27 | 043_phillips_screwdriver_yaw000_external | Metal shaft and tip | VGN + Part region NBV | False/False | 27.75s | 80 | No contact / No contact, No stable reachable part grasp ·  maximum_observations |
| 28 | 043_phillips_screwdriver_yaw000_external | Metal shaft and tip | GraspGen standard sampling + region NBV | False/False | 13.86s | 28 | No contact / No contact, Execution stage ·  no_motion_plan_found |
| 29 | 043_phillips_screwdriver_yaw000_external | Metal shaft and tip | GraspGen + geometry NBV | False/False | 17.09s | 28 | No contact / No contact, Execution stage ·  no_motion_plan_found |
| 30 | 043_phillips_screwdriver_yaw000_external | Metal shaft and tip | GraspGen + contact evidence NBV | False/False | 17.21s | 28 | No contact / No contact, Execution stage ·  no_motion_plan_found |
| 31 | 043_phillips_screwdriver_yaw090_external | Handle only | GraspGen + contact evidence NBV | False/False | 13.67s | 20 | No contact / No contact, Execution stage ·  no_motion_plan_found |
| 32 | 043_phillips_screwdriver_yaw090_external | Handle only | GraspGen part-guided sampling + region NBV | True/True | 19.35s | 20 | Handle / Handle, Pickup with both fingers verified |
| 33 | 043_phillips_screwdriver_yaw090_external | Handle only | VGN + Part region NBV | True/True | 20.40s | 23 | Handle / Handle, Pickup with both fingers verified |
| 34 | 043_phillips_screwdriver_yaw090_external | Handle only | GraspGen standard sampling + region NBV | False/False | 30.13s | 20 | No contact / No contact, Execution stage ·  succeeded |
| 35 | 043_phillips_screwdriver_yaw090_external | Handle only | GraspGen + geometry NBV | False/False | 13.63s | 20 | No contact / No contact, Execution stage ·  no_motion_plan_found |
| 36 | 043_phillips_screwdriver_yaw090_external | Metal shaft and tip | VGN + Part region NBV | False/False | 27.69s | 80 | No contact / No contact, No stable reachable part grasp ·  maximum_observations |
| 37 | 043_phillips_screwdriver_yaw090_external | Metal shaft and tip | GraspGen + contact evidence NBV | False/False | 12.55s | 18 | No contact / No contact, Execution stage ·  no_motion_plan_found |
| 38 | 043_phillips_screwdriver_yaw090_external | Metal shaft and tip | GraspGen + geometry NBV | False/False | 11.44s | 12 | No contact / No contact, Execution stage ·  no_motion_plan_found |
| 39 | 043_phillips_screwdriver_yaw090_external | Metal shaft and tip | GraspGen standard sampling + region NBV | False/False | 15.64s | 28 | No contact / No contact, Execution stage ·  no_motion_plan_found |
| 40 | 043_phillips_screwdriver_yaw090_external | Metal shaft and tip | GraspGen part-guided sampling + region NBV | False/False | 10.93s | 12 | No contact / No contact, Execution stage ·  no_motion_plan_found |
| 41 | 025_mug_yaw000_external | Mug handle only | VGN + Part region NBV | False/False | 27.61s | 80 | No contact / No contact, No stable reachable part grasp ·  maximum_observations |
| 42 | 025_mug_yaw000_external | Mug handle only | GraspGen part-guided sampling + region NBV | False/False | 12.33s | 23 | No contact / No contact, Execution stage ·  no_motion_plan_found |
| 43 | 025_mug_yaw000_external | Mug handle only | GraspGen + geometry NBV | False/False | 11.82s | 21 | No contact / No contact, Execution stage ·  no_motion_plan_found |
| 44 | 025_mug_yaw000_external | Mug handle only | GraspGen + contact evidence NBV | True/False | 16.62s | 12 | Unknown (over 3 mm from mesh) / Outer mug wall, Pickup, Unresolved contact |
| 45 | 025_mug_yaw000_external | Mug handle only | GraspGen standard sampling + region NBV | False/False | 26.10s | 60 | No contact / No contact, Execution stage ·  no_motion_plan_found |
| 46 | 025_mug_yaw000_external | Outer and inner walls | GraspGen + geometry NBV | True/False | 21.55s | 20 | Unknown (over 3 mm from mesh) / Outer mug wall, Pickup, Unresolved contact |
| 47 | 025_mug_yaw000_external | Outer and inner walls | VGN + Part region NBV | False/False | 26.43s | 80 | No contact / No contact, No stable reachable part grasp ·  maximum_observations |
| 48 | 025_mug_yaw000_external | Outer and inner walls | GraspGen standard sampling + region NBV | True/False | 16.80s | 12 | Unknown (over 3 mm from mesh) / Outer mug wall, Pickup, Unresolved contact |
| 49 | 025_mug_yaw000_external | Outer and inner walls | GraspGen part-guided sampling + region NBV | True/False | 21.51s | 20 | Unknown (over 3 mm from mesh) / Outer mug wall, Pickup, Unresolved contact |
| 50 | 025_mug_yaw000_external | Outer and inner walls | GraspGen + contact evidence NBV | True/False | 17.79s | 16 | Unknown (over 3 mm from mesh) / Outer mug wall, Pickup, Unresolved contact |
| 51 | 025_mug_yaw090_external | Mug handle only | GraspGen + geometry NBV | False/False | 13.80s | 27 | No contact / No contact, Execution stage ·  no_motion_plan_found |
| 52 | 025_mug_yaw090_external | Mug handle only | VGN + Part region NBV | False/False | 26.24s | 80 | No contact / No contact, No stable reachable part grasp ·  maximum_observations |
| 53 | 025_mug_yaw090_external | Mug handle only | GraspGen + contact evidence NBV | True/False | 22.21s | 31 | Mug handle, Outer mug wall / Mug handle, Pickup, Off-target contact |
| 54 | 025_mug_yaw090_external | Mug handle only | GraspGen part-guided sampling + region NBV | False/False | 16.32s | 32 | No contact / No contact, Execution stage ·  no_motion_plan_found |
| 55 | 025_mug_yaw090_external | Mug handle only | GraspGen standard sampling + region NBV | False/False | 25.56s | 80 | No contact / No contact, No stable reachable part grasp ·  maximum_observations |
| 56 | 025_mug_yaw090_external | Outer and inner walls | GraspGen standard sampling + region NBV | True/True | 16.15s | 12 | Inner mug wall / Outer mug wall, Pickup with both fingers verified |
| 57 | 025_mug_yaw090_external | Outer and inner walls | GraspGen + geometry NBV | False/False | 10.95s | 12 | No contact / No contact, Execution stage ·  no_motion_plan_found |
| 58 | 025_mug_yaw090_external | Outer and inner walls | VGN + Part region NBV | False/False | 21.24s | 34 | No contact / Unknown (Distance from mesh above3mm), Outer mug wall, Execution stage ·  failed |
| 59 | 025_mug_yaw090_external | Outer and inner walls | GraspGen + contact evidence NBV | True/True | 18.14s | 14 | Inner mug wall / Outer mug wall, Pickup with both fingers verified |
| 60 | 025_mug_yaw090_external | Outer and inner walls | GraspGen part-guided sampling + region NBV | True/True | 21.45s | 20 | Inner mug wall / Outer mug wall, Pickup with both fingers verified |
| 61 | 043_phillips_screwdriver_yaw000_external | Handle only | GraspGen standard sampling + region NBV | True/True | 19.19s | 13 | Handle / Handle, Pickup with both fingers verified |
| 62 | 043_phillips_screwdriver_yaw000_external | Handle only | GraspGen + geometry NBV | False/False | 11.13s | 12 | No contact / No contact, Execution stage ·  no_motion_plan_found |
| 63 | 043_phillips_screwdriver_yaw000_external | Handle only | VGN + Part region NBV | True/True | 19.46s | 26 | Handle / Handle, Pickup with both fingers verified |
| 64 | 043_phillips_screwdriver_yaw000_external | Handle only | GraspGen + contact evidence NBV | False/False | 10.93s | 12 | No contact / No contact, Execution stage ·  no_motion_plan_found |
| 65 | 043_phillips_screwdriver_yaw000_external | Handle only | GraspGen part-guided sampling + region NBV | True/True | 18.10s | 12 | Handle / Handle, Pickup with both fingers verified |
| 66 | 043_phillips_screwdriver_yaw000_external | Metal shaft and tip | GraspGen + geometry NBV | False/False | 14.87s | 28 | No contact / No contact, Execution stage ·  no_motion_plan_found |
| 67 | 043_phillips_screwdriver_yaw000_external | Metal shaft and tip | GraspGen standard sampling + region NBV | False/False | 14.31s | 28 | No contact / No contact, Execution stage ·  no_motion_plan_found |
| 68 | 043_phillips_screwdriver_yaw000_external | Metal shaft and tip | GraspGen + contact evidence NBV | False/False | 15.35s | 28 | No contact / No contact, Execution stage ·  no_motion_plan_found |
| 69 | 043_phillips_screwdriver_yaw000_external | Metal shaft and tip | VGN + Part region NBV | False/False | 28.02s | 80 | No contact / No contact, No stable reachable part grasp ·  maximum_observations |
| 70 | 043_phillips_screwdriver_yaw000_external | Metal shaft and tip | GraspGen part-guided sampling + region NBV | False/False | 17.55s | 28 | No contact / No contact, Execution stage ·  no_motion_plan_found |
| 71 | 043_phillips_screwdriver_yaw090_external | Handle only | VGN + Part region NBV | True/True | 17.87s | 21 | Handle / Handle, Pickup with both fingers verified |
| 72 | 043_phillips_screwdriver_yaw090_external | Handle only | GraspGen + contact evidence NBV | True/True | 20.55s | 20 | Handle / Handle, Pickup with both fingers verified |
| 73 | 043_phillips_screwdriver_yaw090_external | Handle only | GraspGen standard sampling + region NBV | False/False | 18.40s | 20 | Handle / No contact, Execution stage ·  failed |
| 74 | 043_phillips_screwdriver_yaw090_external | Handle only | GraspGen + geometry NBV | True/True | 19.06s | 20 | Handle / Handle, Pickup with both fingers verified |
| 75 | 043_phillips_screwdriver_yaw090_external | Handle only | GraspGen part-guided sampling + region NBV | False/False | 20.42s | 20 | Handle / No contact, Execution stage ·  failed |
| 76 | 043_phillips_screwdriver_yaw090_external | Metal shaft and tip | GraspGen standard sampling + region NBV | False/False | 10.03s | 12 | No contact / No contact, Execution stage ·  no_motion_plan_found |
| 77 | 043_phillips_screwdriver_yaw090_external | Metal shaft and tip | GraspGen + geometry NBV | False/False | 11.12s | 12 | No contact / No contact, Execution stage ·  no_motion_plan_found |
| 78 | 043_phillips_screwdriver_yaw090_external | Metal shaft and tip | GraspGen + contact evidence NBV | False/False | 20.06s | 20 | No contact / No contact, Execution stage ·  succeeded |
| 79 | 043_phillips_screwdriver_yaw090_external | Metal shaft and tip | GraspGen part-guided sampling + region NBV | False/False | 11.33s | 12 | No contact / No contact, Execution stage ·  no_motion_plan_found |
| 80 | 043_phillips_screwdriver_yaw090_external | Metal shaft and tip | VGN + Part region NBV | False/False | 27.55s | 80 | No contact / No contact, No stable reachable part grasp ·  maximum_observations |

## Metrics and scope

- A pickup requires a lift over 2 cm, final bilateral contact and a hold of at least 30 physics frames at 60 Hz.
- A part success also requires all contacts on both fingers in the last 0.5 s to belong to allowed regions. Contacts farther than 3 mm from the visual surface are uncertain. Only the offline audit uses full meshes and object poses.
- Frames count fusion/inference steps. A stable candidate can stop observation before the 80-frame cap.
- Total time includes observation, both networks, candidate selection, view scoring/planning and execution. It excludes reset, model startup and warm-up.
- Fixed development scenes and repeats are diagnostic. The logs preserve initial states, unexpected contacts, scores, candidate histories and physics steps. Generalization remains untested.
- Part boxes use visible points. Hidden regions remain unknown and cannot be treated as free space. New grasps require observed contact evidence on both sides.
