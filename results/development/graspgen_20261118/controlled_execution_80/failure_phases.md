# Failure stage and recorded contacts

Evidence comes from physics logs. Planning failure alone does not imply contact. Execution failures with environmental contact are listed separately. Logged phases do not resolve approach/closure at each control cycle.

Robot link 8 is the palm, 9/10 are fingers and 3–6 are arm links. Frames count contacts above 0.01 N normal force. The simulated forces lack physical calibration.

| Method | Trials | Scene contact during observation | Scene contact during grasp | Motion failed with scene contact |
|---|---:|---:|---:|---:|
| VGN Region NBV + same executor | 16 | 0 | 0 | 0 |
| Contact verification + same executor | 16 | 0 | 14 | 8 |
| Contact NBV + approach feedback | 16 | 0 | 4 | 4 |
| GraspGen Region NBV + same executor | 16 | 0 | 12 | 8 |
| GraspGen Contact NBV + no grasp scene | 16 | 0 | 12 | 7 |

## Failed trials

| ID | Method | Scenes/Part | Direct evidence |
|---:|---|---|---|
| 1 | VGN Region NBV + same executor | 025_mug_yaw000_external/handle | No stable, reachable part grasp found. Reason maximum_observations |
| 6 | VGN Region NBV + same executor | 025_mug_yaw000_external/body_inner | No stable, reachable part grasp found. Reason maximum_observations |
| 7 | Contact verification + same executor | 025_mug_yaw000_external/body_inner | Execution phase failed |
| 9 | GraspGen Region NBV + same executor | 025_mug_yaw000_external/body_inner | Pickup with contact on a disallowed part |
| 10 | Contact NBV + approach feedback | 025_mug_yaw000_external/body_inner | Pickup with unresolved contact labels |
| 13 | GraspGen Contact NBV + no grasp scene | 025_mug_yaw090_external/handle | Execution incomplete. This phase recorded robot contact with an occluder link 8 |
| 14 | Contact NBV + approach feedback | 025_mug_yaw090_external/handle | No executable part grasp after planning feedback. Reason maximum_observations |
| 15 | VGN Region NBV + same executor | 025_mug_yaw090_external/handle | No stable, reachable part grasp found. Reason maximum_observations |
| 16 | GraspGen Contact NBV + no grasp scene | 025_mug_yaw090_external/body_inner | Pickup with unresolved contact labels |
| 17 | Contact NBV + approach feedback | 025_mug_yaw090_external/body_inner | Pickup with unresolved contact labels |
| 18 | VGN Region NBV + same executor | 025_mug_yaw090_external/body_inner | Execution phase failed |
| 21 | Contact NBV + approach feedback | 043_phillips_screwdriver_yaw000_external/handle | Execution incomplete. This phase recorded robot contact with the table link 8 |
| 22 | GraspGen Contact NBV + no grasp scene | 043_phillips_screwdriver_yaw000_external/handle | Execution incomplete. This phase recorded robot contact with the table link 8 |
| 23 | Contact verification + same executor | 043_phillips_screwdriver_yaw000_external/handle | Execution incomplete. This phase recorded robot contact with the table link 6, Robot–table link 8 |
| 25 | GraspGen Region NBV + same executor | 043_phillips_screwdriver_yaw000_external/handle | Execution incomplete. This phase recorded robot contact with an occluder link 4, Robot–occluder link 5, Robot–occluder link 6, Robot–occluder link 8 |
| 27 | Contact NBV + approach feedback | 043_phillips_screwdriver_yaw000_external/metal | No executable part grasp after planning feedback. Reason maximum_decisions |
| 28 | VGN Region NBV + same executor | 043_phillips_screwdriver_yaw000_external/metal | No stable, reachable part grasp found. Reason maximum_observations |
| 29 | Contact verification + same executor | 043_phillips_screwdriver_yaw000_external/metal | Execution incomplete. This phase recorded robot contact with the table link 6, Robot–table link 8 |
| 30 | GraspGen Region NBV + same executor | 043_phillips_screwdriver_yaw000_external/metal | Execution incomplete. This phase recorded robot contact with an occluder link 4, Robot–occluder link 5, Robot–occluder link 8 |
| 31 | Contact verification + same executor | 043_phillips_screwdriver_yaw090_external/handle | Execution incomplete. This phase recorded robot contact with the table link 8, Robot–table link 9 |
| 34 | GraspGen Region NBV + same executor | 043_phillips_screwdriver_yaw090_external/handle | Execution incomplete. This phase recorded robot contact with the table link 8 |
| 35 | GraspGen Contact NBV + no grasp scene | 043_phillips_screwdriver_yaw090_external/handle | Execution incomplete. This phase recorded robot contact with an occluder link 3, Robot–occluder link 4, Robot–table link 4, Robot–table link 5 |
| 36 | GraspGen Contact NBV + no grasp scene | 043_phillips_screwdriver_yaw090_external/metal | Execution incomplete. This phase recorded robot contact with the table link 8 |
| 37 | GraspGen Region NBV + same executor | 043_phillips_screwdriver_yaw090_external/metal | Execution incomplete. This phase recorded robot contact with the table link 6, Robot–table link 8 |
| 38 | Contact NBV + approach feedback | 043_phillips_screwdriver_yaw090_external/metal | No executable part grasp after planning feedback. Reason maximum_decisions |
| 39 | VGN Region NBV + same executor | 043_phillips_screwdriver_yaw090_external/metal | No stable, reachable part grasp found. Reason maximum_observations |
| 40 | Contact verification + same executor | 043_phillips_screwdriver_yaw090_external/metal | Execution incomplete. This phase recorded robot contact with the table link 6, Robot–table link 8 |
| 42 | VGN Region NBV + same executor | 025_mug_yaw000_external/handle | No stable, reachable part grasp found. Reason maximum_observations |
| 45 | Contact verification + same executor | 025_mug_yaw000_external/handle | Pickup with contact on a disallowed part |
| 46 | GraspGen Contact NBV + no grasp scene | 025_mug_yaw000_external/body_inner | Pickup with unresolved contact labels |
| 49 | VGN Region NBV + same executor | 025_mug_yaw000_external/body_inner | Execution phase failed |
| 51 | GraspGen Region NBV + same executor | 025_mug_yaw090_external/handle | Execution incomplete. This phase recorded robot contact with an occluder link 8 |
| 52 | VGN Region NBV + same executor | 025_mug_yaw090_external/handle | No stable, reachable part grasp found. Reason maximum_observations |
| 53 | GraspGen Contact NBV + no grasp scene | 025_mug_yaw090_external/handle | Execution incomplete. This phase recorded robot contact with an occluder link 8 |
| 54 | Contact NBV + approach feedback | 025_mug_yaw090_external/handle | No executable part grasp after planning feedback. Reason maximum_observations |
| 56 | Contact verification + same executor | 025_mug_yaw090_external/body_inner | Execution incomplete. This phase recorded robot contact with an occluder link 8, Robot–occluder link 9 |
| 58 | VGN Region NBV + same executor | 025_mug_yaw090_external/body_inner | Pickup with unresolved contact labels |
| 59 | GraspGen Region NBV + same executor | 025_mug_yaw090_external/body_inner | Pickup with unresolved contact labels |
| 60 | Contact NBV + approach feedback | 025_mug_yaw090_external/body_inner | Pickup with unresolved contact labels |
| 61 | Contact verification + same executor | 043_phillips_screwdriver_yaw000_external/handle | Execution incomplete. This phase recorded robot contact with an occluder link 3, Robot–table link 3, Robot–table link 4, Robot–table link 5 |
| 62 | Contact NBV + approach feedback | 043_phillips_screwdriver_yaw000_external/handle | Execution incomplete. This phase recorded robot contact with the table link 8, Robot–table link 10 |
| 65 | GraspGen Region NBV + same executor | 043_phillips_screwdriver_yaw000_external/handle | Execution incomplete. This phase recorded robot contact with the table link 8 |
| 66 | Contact NBV + approach feedback | 043_phillips_screwdriver_yaw000_external/metal | Execution incomplete. This phase recorded robot contact with an occluder link 8, Robot–table link 8, Robot–table link 9 |
| 69 | VGN Region NBV + same executor | 043_phillips_screwdriver_yaw000_external/metal | No stable, reachable part grasp found. Reason maximum_observations |
| 71 | GraspGen Region NBV + same executor | 043_phillips_screwdriver_yaw090_external/handle | Execution incomplete. This phase recorded robot contact with the table link 8 |
| 73 | Contact verification + same executor | 043_phillips_screwdriver_yaw090_external/handle | Execution incomplete. This phase recorded robot contact with the table link 8 |
| 74 | Contact NBV + approach feedback | 043_phillips_screwdriver_yaw090_external/handle | Execution incomplete. This phase recorded robot contact with an occluder link 4 |
| 75 | GraspGen Contact NBV + no grasp scene | 043_phillips_screwdriver_yaw090_external/handle | Execution incomplete. This phase recorded robot contact with an occluder link 3, Robot–table link 4, Robot–table link 5, Robot–table link 6, Robot–table link 8 |
| 76 | Contact verification + same executor | 043_phillips_screwdriver_yaw090_external/metal | Execution incomplete. This phase recorded robot contact with an occluder link 8, Robot–table link 4 |
| 77 | GraspGen Contact NBV + no grasp scene | 043_phillips_screwdriver_yaw090_external/metal | Execution incomplete. This phase recorded robot contact with the table link 8 |
| 78 | Contact NBV + approach feedback | 043_phillips_screwdriver_yaw090_external/metal | No executable part grasp after planning feedback. Reason maximum_decisions |
| 79 | VGN Region NBV + same executor | 043_phillips_screwdriver_yaw090_external/metal | No stable, reachable part grasp found. Reason maximum_observations |
| 80 | GraspGen Region NBV + same executor | 043_phillips_screwdriver_yaw090_external/metal | Execution incomplete. This phase recorded robot contact with the table link 8 |
