# Failure stage and recorded contacts

Evidence comes from physics logs. Planning failure alone does not imply contact. Execution failures with environmental contact are listed separately. Logged phases do not resolve approach/closure at each control cycle.

Robot link 8 is the palm, 9/10 are fingers and 3–6 are arm links. Frames count contacts above 0.01 N normal force. The simulated forces lack physical calibration.

| Method | Trials | Scene contact during observation | Scene contact during grasp | Motion failed with scene contact |
|---|---:|---:|---:|---:|
| Contact NBV + table penalty + stable selection | 16 | 0 | 11 | 0 |
| Contact NBV + observed table penalty | 16 | 0 | 10 | 3 |

## Failed trials

| ID | Method | Scenes/Part | Direct evidence |
|---:|---|---|---|
| 2 | Contact NBV + observed table penalty | 025_mug_yaw000_external/handle | Pickup with contact on a disallowed part |
| 3 | Contact NBV + table penalty + stable selection | 025_mug_yaw000_external/body_inner | Pickup with unresolved contact labels |
| 4 | Contact NBV + observed table penalty | 025_mug_yaw000_external/body_inner | Pickup with unresolved contact labels |
| 5 | Contact NBV + observed table penalty | 025_mug_yaw090_external/handle | Execution incomplete. This phase recorded robot contact with an occluder link 8 |
| 6 | Contact NBV + table penalty + stable selection | 025_mug_yaw090_external/handle | Execution phase failed |
| 8 | Contact NBV + table penalty + stable selection | 025_mug_yaw090_external/body_inner | Pickup with unresolved contact labels |
| 9 | Contact NBV + observed table penalty | 043_phillips_screwdriver_yaw000_external/handle | Execution incomplete. This phase recorded robot contact with the table link 5, Robot–table link 6 |
| 12 | Contact NBV + observed table penalty | 043_phillips_screwdriver_yaw000_external/metal | Execution incomplete. This phase recorded robot contact with an occluder link 4, Robot–occluder link 5, Robot–occluder link 8 |
| 15 | Contact NBV + observed table penalty | 043_phillips_screwdriver_yaw090_external/metal | Execution phase failed |
| 20 | Contact NBV + observed table penalty | 025_mug_yaw000_external/body_inner | Pickup with unresolved contact labels |
| 21 | Contact NBV + table penalty + stable selection | 025_mug_yaw090_external/handle | Pickup with contact on a disallowed part |
| 22 | Contact NBV + observed table penalty | 025_mug_yaw090_external/handle | Pickup with contact on a disallowed part |
| 23 | Contact NBV + table penalty + stable selection | 025_mug_yaw090_external/body_inner | Pickup with unresolved contact labels |
