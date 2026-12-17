# Approach and closure failures in paired stationary scenes

All arms extend the speedup development revision with a shared table plane and settled starts. Recovery differs from upstream ActiveGrasp.

## Shared controls

5 object classes and 11 part tasks, each with two occluded layouts. Three arms rotated through 22 conditions for 66 attempts with one seed per condition. This is a development test.
All arms share GraspGen, observed labels and history, task NBV, motion weight 0.25, 12-frame stability, quality 0.8, up to four actions, planner and speed.
Objects settle passively until linear speed <1 mm/s, angular speed <0.01 rad/s hold for 1 s. Only then do bounding-box estimation, observation and timing begin. The arm tracks the reset pose. Friction and object dynamics are unchanged.
Each arm receives the known table, target box and visible part labels. Obstacle costs use fused depth and robot geometry only.

## Changes

- Approach scoring counts observed points inside the open gripper or swept solids in the last 6 cm. The finger gap stays free. Counts determine the 0–1 soft cost at weight 0.2 without robot inflation or penalties for unknown space.
- The full-arm score samples links along planned transfer and approach paths. Measured interference has weight 0.3. Up to four stable candidates are compared with an early exit for low interference. The score alone cannot reject every action.
- All arms retain physical contact. Recovery uses an empty grasp planning map and a measured observation map. Scores give no continuous collision guarantee.

## Outcome

| Method | Stable pickup | Requested part success | Mean over all attempts | Median | P90 | Mean fused frames |
|---|---:|---:|---:|---:|---:|---:|
| Recovery + known table | 12/22 | 12/22 | 18.16s | 17.99s | 21.60s | 20.5 |
| Add gripper approach cost | 15/22 | 15/22 | 19.87s | 18.74s | 24.26s | 19.7 |
| Add full-arm path cost | 15/22 | 15/22 | 20.22s | 18.74s | 26.43s | 20.6 |

Wall time includes sensing, inference, scoring, planning and execution, excluding reset and warm-up. Frames can share a viewpoint. Pickup requires a lift over 2 cm and final bilateral contact held for 0.5 s. See the frozen evaluation_protocol.json for part criteria.

## Trials and physical evidence

Displacement is the maximum from grasp onset until the close command. Neither shift nor contact alone implies failure. See execution_stage_audit.json for motion during closure and lift.

| ID | Condition/Part | Setting | Pickup/Part | Total time | Execution result | Target displacement before closure |
|---:|---|---|---|---:|---|---:|
| 1 | 025_mug_yaw000_external / handle | Recovery + known table | True/True | 20.09s | succeeded | 0.0 mm / 0.0° |
| 2 | 025_mug_yaw000_external / handle | Add gripper approach cost | True/True | 17.30s | succeeded | 0.0 mm / 0.0° |
| 3 | 025_mug_yaw000_external / handle | Add full-arm path cost | True/True | 18.06s | succeeded | 0.0 mm / 0.0° |
| 4 | 025_mug_yaw000_external / body | Add gripper approach cost | True/True | 23.03s | succeeded | 0.0 mm / 0.0° |
| 5 | 025_mug_yaw000_external / body | Add full-arm path cost | True/True | 23.03s | succeeded | 0.0 mm / 0.0° |
| 6 | 025_mug_yaw000_external / body | Recovery + known table | True/True | 17.98s | succeeded | 0.0 mm / 0.0° |
| 7 | 025_mug_yaw000_external / body_inner | Add full-arm path cost | True/True | 26.55s | succeeded | 0.0 mm / 0.0° |
| 8 | 025_mug_yaw000_external / body_inner | Recovery + known table | True/True | 18.99s | succeeded | 0.0 mm / 0.0° |
| 9 | 025_mug_yaw000_external / body_inner | Add gripper approach cost | True/True | 19.39s | succeeded | 0.0 mm / 0.0° |
| 10 | 025_mug_yaw090_external / handle | Recovery + known table | False/False | 17.60s | approach_execution_failed | 0.0 mm / 0.0° |
| 11 | 025_mug_yaw090_external / handle | Add gripper approach cost | True/True | 21.55s | succeeded | 0.0 mm / 0.0° |
| 12 | 025_mug_yaw090_external / handle | Add full-arm path cost | False/False | 17.48s | approach_execution_failed | 5.9 mm / 3.8° |
| 13 | 025_mug_yaw090_external / body | Add gripper approach cost | True/True | 18.82s | succeeded | 0.0 mm / 0.0° |
| 14 | 025_mug_yaw090_external / body | Add full-arm path cost | True/True | 18.18s | succeeded | 0.0 mm / 0.0° |
| 15 | 025_mug_yaw090_external / body | Recovery + known table | True/True | 18.68s | succeeded | 0.0 mm / 0.0° |
| 16 | 025_mug_yaw090_external / body_inner | Add full-arm path cost | True/True | 19.52s | succeeded | 0.0 mm / 0.0° |
| 17 | 025_mug_yaw090_external / body_inner | Recovery + known table | True/True | 19.42s | succeeded | 0.0 mm / 0.0° |
| 18 | 025_mug_yaw090_external / body_inner | Add gripper approach cost | True/True | 19.22s | succeeded | 0.0 mm / 0.0° |
| 19 | 043_phillips_screwdriver_yaw000_external / handle | Recovery + known table | True/True | 17.63s | succeeded | 0.0 mm / 0.0° |
| 20 | 043_phillips_screwdriver_yaw000_external / handle | Add gripper approach cost | True/True | 18.67s | succeeded | 0.0 mm / 0.0° |
| 21 | 043_phillips_screwdriver_yaw000_external / handle | Add full-arm path cost | True/True | 18.77s | succeeded | 0.0 mm / 0.0° |
| 22 | 043_phillips_screwdriver_yaw000_external / metal | Add gripper approach cost | False/False | 17.84s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 23 | 043_phillips_screwdriver_yaw000_external / metal | Add full-arm path cost | False/False | 17.60s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 24 | 043_phillips_screwdriver_yaw000_external / metal | Recovery + known table | False/False | 14.79s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 25 | 043_phillips_screwdriver_yaw090_external / handle | Add full-arm path cost | True/True | 21.10s | succeeded | 0.0 mm / 0.0° |
| 26 | 043_phillips_screwdriver_yaw090_external / handle | Recovery + known table | False/False | 16.16s | grasp_pose_not_reached | 0.0 mm / 0.2° |
| 27 | 043_phillips_screwdriver_yaw090_external / handle | Add gripper approach cost | True/True | 20.43s | succeeded | 0.0 mm / 0.0° |
| 28 | 043_phillips_screwdriver_yaw090_external / metal | Recovery + known table | True/True | 21.76s | succeeded | 0.0 mm / 0.2° |
| 29 | 043_phillips_screwdriver_yaw090_external / metal | Add gripper approach cost | True/True | 24.40s | succeeded | 0.0 mm / 0.3° |
| 30 | 043_phillips_screwdriver_yaw090_external / metal | Add full-arm path cost | True/True | 21.79s | succeeded | 0.0 mm / 0.3° |
| 31 | polyhaven_wooden_spoon_yaw000_external / handle | Add gripper approach cost | False/False | 15.32s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 32 | polyhaven_wooden_spoon_yaw000_external / handle | Add full-arm path cost | False/False | 16.40s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 33 | polyhaven_wooden_spoon_yaw000_external / handle | Recovery + known table | True/True | 17.99s | succeeded | 0.0 mm / 0.0° |
| 34 | polyhaven_wooden_spoon_yaw000_external / bowl | Add full-arm path cost | False/False | 17.01s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 35 | polyhaven_wooden_spoon_yaw000_external / bowl | Recovery + known table | False/False | 16.06s | grasp_pose_not_reached | 0.7 mm / 2.6° |
| 36 | polyhaven_wooden_spoon_yaw000_external / bowl | Add gripper approach cost | False/False | 16.58s | grasp_pose_not_reached | 0.6 mm / 1.6° |
| 37 | polyhaven_wooden_spoon_yaw090_external / handle | Recovery + known table | False/False | 18.77s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 38 | polyhaven_wooden_spoon_yaw090_external / handle | Add gripper approach cost | True/True | 29.71s | succeeded | 0.0 mm / 0.0° |
| 39 | polyhaven_wooden_spoon_yaw090_external / handle | Add full-arm path cost | True/True | 29.76s | succeeded | 0.0 mm / 0.0° |
| 40 | polyhaven_wooden_spoon_yaw090_external / bowl | Add gripper approach cost | False/False | 16.92s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 41 | polyhaven_wooden_spoon_yaw090_external / bowl | Add full-arm path cost | False/False | 16.96s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 42 | polyhaven_wooden_spoon_yaw090_external / bowl | Recovery + known table | False/False | 16.12s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 43 | 006_mustard_bottle_yaw000_external / body | Add full-arm path cost | True/True | 20.76s | succeeded | 0.1 mm / 0.1° |
| 44 | 006_mustard_bottle_yaw000_external / body | Recovery + known table | False/False | 19.09s | failed | 37.7 mm / 17.4° |
| 45 | 006_mustard_bottle_yaw000_external / body | Add gripper approach cost | True/True | 19.94s | succeeded | 0.1 mm / 0.1° |
| 46 | 006_mustard_bottle_yaw000_external / cap | Recovery + known table | True/True | 15.12s | succeeded | 0.1 mm / 0.1° |
| 47 | 006_mustard_bottle_yaw000_external / cap | Add gripper approach cost | True/True | 15.45s | succeeded | 0.0 mm / 0.1° |
| 48 | 006_mustard_bottle_yaw000_external / cap | Add full-arm path cost | True/True | 15.20s | succeeded | 0.0 mm / 0.1° |
| 49 | 006_mustard_bottle_yaw090_external / body | Add gripper approach cost | True/True | 18.00s | succeeded | 0.0 mm / 0.0° |
| 50 | 006_mustard_bottle_yaw090_external / body | Add full-arm path cost | True/True | 17.73s | succeeded | 0.0 mm / 0.0° |
| 51 | 006_mustard_bottle_yaw090_external / body | Recovery + known table | True/True | 18.59s | succeeded | 0.0 mm / 0.0° |
| 52 | 006_mustard_bottle_yaw090_external / cap | Add full-arm path cost | True/True | 15.61s | succeeded | 0.0 mm / 0.0° |
| 53 | 006_mustard_bottle_yaw090_external / cap | Recovery + known table | True/True | 15.60s | succeeded | 0.0 mm / 0.0° |
| 54 | 006_mustard_bottle_yaw090_external / cap | Add gripper approach cost | True/True | 15.74s | succeeded | 0.0 mm / 0.0° |
| 55 | 040_large_marker_yaw000_external / body | Recovery + known table | True/True | 25.00s | succeeded | 0.0 mm / 0.0° |
| 56 | 040_large_marker_yaw000_external / body | Add gripper approach cost | True/True | 30.57s | succeeded | 0.0 mm / 0.0° |
| 57 | 040_large_marker_yaw000_external / body | Add full-arm path cost | False/False | 28.50s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 58 | 040_large_marker_yaw000_external / cap | Add gripper approach cost | False/False | 22.27s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 59 | 040_large_marker_yaw000_external / cap | Add full-arm path cost | True/True | 25.36s | succeeded | 0.0 mm / 0.0° |
| 60 | 040_large_marker_yaw000_external / cap | Recovery + known table | False/False | 21.92s | retreat_execution_failed | 0.0 mm / 0.0° |
| 61 | 040_large_marker_yaw090_external / body | Add full-arm path cost | True/True | 20.73s | succeeded | 0.0 mm / 0.0° |
| 62 | 040_large_marker_yaw090_external / body | Recovery + known table | False/False | 15.56s | retreat_execution_failed | 0.0 mm / 0.0° |
| 63 | 040_large_marker_yaw090_external / body | Add gripper approach cost | False/False | 18.32s | retreat_execution_failed | 0.0 mm / 0.0° |
| 64 | 040_large_marker_yaw090_external / cap | Recovery + known table | False/False | 16.51s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 65 | 040_large_marker_yaw090_external / cap | Add gripper approach cost | False/False | 17.71s | grasp_pose_not_reached | 4.3 mm / 10.5° |
| 66 | 040_large_marker_yaw090_external / cap | Add full-arm path cost | False/False | 18.70s | grasp_pose_not_reached | 0.0 mm / 0.0° |

## Original record

- experiment_plan.json, protocol.json, registered_source.zip · Registration and source snapshot.
- scene_initialization.jsonl · Settling checks with setup time recorded separately.
- trial_records.json, backend_trace_*.json, physics_trial_*.jsonl · Candidates, execution, 60 Hz contacts and object motion.
- analysis/records.json · Offline part audit. See controlled_summary.json for grouped and paired results.
- analysis/execution_stage_audit.json · Contacts and displacement by command time. See target_motion_audit.json for preclosure shifts.
