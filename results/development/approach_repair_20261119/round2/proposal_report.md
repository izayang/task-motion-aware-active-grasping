# Table-aware proposals · 44 paired attempts with a second seed

Both groups share settled starts, a known table, GraspGen, task NBV, approach penalties, stability and execution. Only proposals from measured part points and the known plane vary. Full-arm scores are off.
New proposals pass the same discriminator, 0.8 threshold, observed bilateral evidence, forbidden-part checks and 12-frame history. Models, physics and criteria are unchanged.

| Setting | Stable pickup | Requested part success | Mean over all attempts | 30 s to success |
|---|---:|---:|---:|---:|
| Gripper approach cost | 15/22 | 15/22 | 20.80s | 15/22 |
| Add table-aware proposals | 14/22 | 14/22 | 20.20s | 14/22 |

Initial states, seeds and settings matched within pairs. Cross-round differences include a seed change. This round is preliminary evidence on fixed scenes.
Asynchronous sensing/motion can vary at a fixed seed. When the new proposal never fired, changed outcomes cannot be attributed to it. See nontriggered_outcome_disagreements in proposal_comparison.json.

| ID | Condition/Part | Setting | Added proposals | Pickup/Part | Time | Execution result | Peak shift before closure |
|---:|---|---|---:|---|---:|---|---:|
| 1 | 025_mug_yaw000_external / handle | Gripper approach cost | 0 | True/True | 17.90s | succeeded | 0.0 mm / 0.0° |
| 2 | 025_mug_yaw000_external / handle | Add table-aware proposals | 0 | True/True | 17.54s | succeeded | 0.0 mm / 0.0° |
| 3 | 025_mug_yaw000_external / body | Add table-aware proposals | 0 | True/True | 23.21s | succeeded | 0.0 mm / 0.0° |
| 4 | 025_mug_yaw000_external / body | Gripper approach cost | 0 | True/True | 18.64s | succeeded | 0.0 mm / 0.0° |
| 5 | 025_mug_yaw000_external / body_inner | Gripper approach cost | 0 | True/True | 20.10s | succeeded | 0.0 mm / 0.0° |
| 6 | 025_mug_yaw000_external / body_inner | Add table-aware proposals | 0 | True/True | 19.68s | succeeded | 0.0 mm / 0.0° |
| 7 | 025_mug_yaw090_external / handle | Add table-aware proposals | 0 | False/False | 20.32s | approach_execution_failed | 0.0 mm / 0.0° |
| 8 | 025_mug_yaw090_external / handle | Gripper approach cost | 0 | False/False | 17.85s | approach_execution_failed | 0.0 mm / 0.0° |
| 9 | 025_mug_yaw090_external / body | Gripper approach cost | 0 | True/True | 17.99s | succeeded | 0.0 mm / 0.0° |
| 10 | 025_mug_yaw090_external / body | Add table-aware proposals | 0 | True/True | 20.05s | succeeded | 0.0 mm / 0.0° |
| 11 | 025_mug_yaw090_external / body_inner | Add table-aware proposals | 0 | True/True | 19.57s | succeeded | 0.0 mm / 0.0° |
| 12 | 025_mug_yaw090_external / body_inner | Gripper approach cost | 0 | True/True | 18.01s | succeeded | 0.0 mm / 0.0° |
| 13 | 043_phillips_screwdriver_yaw000_external / handle | Gripper approach cost | 0 | True/True | 18.56s | succeeded | 0.0 mm / 0.0° |
| 14 | 043_phillips_screwdriver_yaw000_external / handle | Add table-aware proposals | 1811 | True/True | 18.02s | succeeded | 0.0 mm / 0.0° |
| 15 | 043_phillips_screwdriver_yaw000_external / metal | Add table-aware proposals | 1774 | False/False | 17.34s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 16 | 043_phillips_screwdriver_yaw000_external / metal | Gripper approach cost | 0 | True/True | 20.97s | succeeded | 0.0 mm / 0.0° |
| 17 | 043_phillips_screwdriver_yaw090_external / handle | Gripper approach cost | 0 | True/True | 20.29s | succeeded | 0.0 mm / 0.1° |
| 18 | 043_phillips_screwdriver_yaw090_external / handle | Add table-aware proposals | 2110 | True/True | 20.43s | succeeded | 0.0 mm / 0.0° |
| 19 | 043_phillips_screwdriver_yaw090_external / metal | Add table-aware proposals | 3016 | True/True | 23.07s | succeeded | 2.2 mm / 30.3° |
| 20 | 043_phillips_screwdriver_yaw090_external / metal | Gripper approach cost | 0 | True/True | 22.92s | succeeded | 0.0 mm / 0.3° |
| 21 | polyhaven_wooden_spoon_yaw000_external / handle | Gripper approach cost | 0 | False/False | 18.27s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 22 | polyhaven_wooden_spoon_yaw000_external / handle | Add table-aware proposals | 1783 | False/False | 17.84s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 23 | polyhaven_wooden_spoon_yaw000_external / bowl | Add table-aware proposals | 2963 | False/False | 22.60s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 24 | polyhaven_wooden_spoon_yaw000_external / bowl | Gripper approach cost | 0 | False/False | 28.55s | retreat_execution_failed | 0.0 mm / 0.0° |
| 25 | polyhaven_wooden_spoon_yaw090_external / handle | Gripper approach cost | 0 | True/True | 28.66s | succeeded | 0.0 mm / 0.0° |
| 26 | polyhaven_wooden_spoon_yaw090_external / handle | Add table-aware proposals | 1773 | True/True | 21.73s | succeeded | 0.0 mm / 0.0° |
| 27 | polyhaven_wooden_spoon_yaw090_external / bowl | Add table-aware proposals | 2403 | False/False | 19.01s | grasp_pose_not_reached | 2.4 mm / 10.6° |
| 28 | polyhaven_wooden_spoon_yaw090_external / bowl | Gripper approach cost | 0 | False/False | 26.80s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 29 | 006_mustard_bottle_yaw000_external / body | Gripper approach cost | 0 | False/False | 20.62s | failed | 143.4 mm / 120.3° |
| 30 | 006_mustard_bottle_yaw000_external / body | Add table-aware proposals | 0 | True/True | 17.56s | succeeded | 0.1 mm / 0.1° |
| 31 | 006_mustard_bottle_yaw000_external / cap | Add table-aware proposals | 0 | True/True | 15.19s | succeeded | 0.0 mm / 0.1° |
| 32 | 006_mustard_bottle_yaw000_external / cap | Gripper approach cost | 0 | True/True | 15.32s | succeeded | 0.1 mm / 0.1° |
| 33 | 006_mustard_bottle_yaw090_external / body | Gripper approach cost | 0 | True/True | 17.65s | succeeded | 0.0 mm / 0.0° |
| 34 | 006_mustard_bottle_yaw090_external / body | Add table-aware proposals | 0 | True/True | 17.98s | succeeded | 0.0 mm / 0.0° |
| 35 | 006_mustard_bottle_yaw090_external / cap | Add table-aware proposals | 0 | True/True | 16.35s | succeeded | 0.0 mm / 0.0° |
| 36 | 006_mustard_bottle_yaw090_external / cap | Gripper approach cost | 0 | True/True | 15.36s | succeeded | 0.0 mm / 0.0° |
| 37 | 040_large_marker_yaw000_external / body | Gripper approach cost | 0 | False/False | 29.57s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 38 | 040_large_marker_yaw000_external / body | Add table-aware proposals | 4158 | False/False | 35.71s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 39 | 040_large_marker_yaw000_external / cap | Add table-aware proposals | 1424 | True/True | 26.11s | succeeded | 19.3 mm / 27.1° |
| 40 | 040_large_marker_yaw000_external / cap | Gripper approach cost | 0 | True/True | 26.57s | succeeded | 0.0 mm / 0.0° |
| 41 | 040_large_marker_yaw090_external / body | Gripper approach cost | 0 | True/True | 20.54s | succeeded | 0.0 mm / 0.0° |
| 42 | 040_large_marker_yaw090_external / body | Add table-aware proposals | 2584 | False/False | 18.81s | retreat_execution_failed | 0.0 mm / 0.0° |
| 43 | 040_large_marker_yaw090_external / cap | Add table-aware proposals | 1388 | False/False | 16.37s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 44 | 040_large_marker_yaw090_external / cap | Gripper approach cost | 0 | False/False | 16.49s | grasp_pose_not_reached | 0.0 mm / 0.0° |

## Target disturbance review

Trials 19 and 39 passed the pickup and part checks, but the object rotated or moved before closure. Excluding clear disturbances changes the proposal arm from 14/22 to 12/22. The primary outcomes are unchanged. See disturbance_review.json.
