# Failure stage and recorded contacts

Evidence comes from physics logs. Planning failure alone does not imply contact. Execution failures with environmental contact are listed separately. Logged phases do not resolve approach/closure at each control cycle.

Robot link 8 is the palm, 9/10 are fingers and 3–6 are arm links. Frames count contacts above 0.01 N normal force. The simulated forces lack physical calibration.

| Method | Trials | Scene contact during observation | Scene contact during grasp | Motion failed with scene contact |
|---|---:|---:|---:|---:|
| GraspGen Contact NBV + no grasp scene | 16 | 0 | 12 | 7 |
| Contact NBV + observed table penalty | 16 | 0 | 11 | 5 |

## Failed trials

| ID | Method | Scenes/Part | Direct evidence |
|---:|---|---|---|
| 3 | GraspGen Contact NBV + no grasp scene | 025_mug_yaw000_external/body_inner | Pickup with contact on a disallowed part |
| 5 | Contact NBV + observed table penalty | 025_mug_yaw090_external/handle | Execution incomplete. This phase recorded robot contact with an occluder link 8 |
| 9 | Contact NBV + observed table penalty | 043_phillips_screwdriver_yaw000_external/handle | Execution incomplete. This phase recorded robot contact with an occluder link 8, Robot–table link 8, Robot–table link 10 |
| 10 | GraspGen Contact NBV + no grasp scene | 043_phillips_screwdriver_yaw000_external/handle | Execution incomplete. This phase recorded robot contact with the table link 3, Robot–table link 4, Robot–table link 5, Robot–table link 6 |
| 11 | Contact NBV + observed table penalty | 043_phillips_screwdriver_yaw000_external/metal | Execution incomplete. This phase recorded robot contact with an occluder link 5, Robot–occluder link 8 |
| 14 | GraspGen Contact NBV + no grasp scene | 043_phillips_screwdriver_yaw090_external/handle | Execution incomplete. This phase recorded robot contact with the table link 8 |
| 16 | GraspGen Contact NBV + no grasp scene | 043_phillips_screwdriver_yaw090_external/metal | Execution incomplete. This phase recorded robot contact with the table link 8 |
| 20 | Contact NBV + observed table penalty | 025_mug_yaw000_external/body_inner | Pickup with unresolved contact labels |
| 22 | GraspGen Contact NBV + no grasp scene | 025_mug_yaw090_external/handle | Execution incomplete. This phase recorded robot contact with an occluder link 8 |
| 25 | GraspGen Contact NBV + no grasp scene | 043_phillips_screwdriver_yaw000_external/handle | Execution incomplete. This phase recorded robot contact with an occluder link 3, Robot–occluder link 8, Robot–table link 4, Robot–table link 5 |
| 27 | Contact NBV + observed table penalty | 043_phillips_screwdriver_yaw000_external/metal | Execution incomplete. This phase recorded robot contact with an occluder link 4, Robot–occluder link 5, Robot–occluder link 8 |
| 29 | GraspGen Contact NBV + no grasp scene | 043_phillips_screwdriver_yaw090_external/handle | Execution incomplete. This phase recorded robot contact with the table link 8, Robot–table link 9 |
| 31 | Contact NBV + observed table penalty | 043_phillips_screwdriver_yaw090_external/metal | Execution incomplete. This phase recorded robot contact with an occluder link 8, Robot–table link 9 |
| 32 | GraspGen Contact NBV + no grasp scene | 043_phillips_screwdriver_yaw090_external/metal | Execution incomplete. This phase recorded robot contact with an occluder link 6, Robot–occluder link 8, Robot–table link 4, Robot–table link 5, Robot–table link 6, Robot–table link 8, Robot–table link 9, Robot–table link 10 |
