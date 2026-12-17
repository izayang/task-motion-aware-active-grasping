# Why pickups fail on other objects

This audit compares focused and earlier scoring on five objects using the same recorded batch. The endpoint is stable pickup, independent of millimeter-scale part verification. No new simulation was run.

| Object | Focused pickups | Earlier pickups | Focused failures by stage |
|---|---:|---:|---|
| Mug | 10/12 | 10/12 | {'approach_execution_failed': 2} |
| Screwdriver | 5/8 | 4/8 | {'failed': 1, 'grasp_pose_not_reached': 2} |
| Spatula | 3/12 | 4/12 | {'approach_execution_failed': 6, 'failed': 1, 'grasp_pose_not_reached': 1, 'retreat_execution_failed': 1} |
| Wooden spoon | 8/12 | 7/12 | {'grasp_pose_not_reached': 3, 'retreat_execution_failed': 1} |
| Bottle | 5/8 | 7/8 | {'failed': 3} |

## Linking observations to code

1. All 52 focused trials reached ready with complete approach and retreat paths. Of 21 pickup failures, 16 stopped at approach, arrival or retreat. Five reached closure or lift without a stable hold. Excluding the mug, 21 of 40 succeeded and 19 failed (14 incomplete motions and five unstable grasps).

2. Spatula failure yaw 0° had no valid table estimate in six runs. estimate_support used a bounding box lower edge below the visible tabletop and filtered out all samples. SupportGraspCost returned zero. GraspGenPolicy.integrate checks for None, so a failure dictionary prevented retries.

3. Even with an estimate, the table penalty only ranks grasps. A near-best pose can still penetrate the table. The diagnostic used an empty grasp map, so a complete planned path could intersect the table or a screen.

4. The two failed shaft grasps had position errors of 9.3 and 11.6 mm. Arm links link 4/5 maintained contact with a screen. Spoon failures included hand contact with the table and arm contact with screens. The arrival tolerance is 5 mm / 5°, Relaxing it may leave physical obstructions unresolved.

5. Bottle cap 4/4 pickups, versus only 1/4.All three body failures reached the required pose without sustained bilateral contact. In trial 54 the palm pushed the bottle about 15 cm before closure and tipped it by about 94°, Trial 57 never reached simultaneous contact. Trial 117 sustained it for two physics frames. Both closed nearly empty. Inspect approach and closure geometry before revising the part rule.

These observations link code to logs. Isolating individual causes requires controlled changes and new closed-loop trials.

## Table recheck on the same first frame

- Trial 30 retained no points in the original [0.0462479737408268, 0.1862479737408268] m window. Removing it recovered 3925 support points at 0.2020 m. The lowest palm and finger points were 0.0659 and 0.1428 m.
- Trial 32 retained no points in the original [0.0462479737408268, 0.1862479737408268] m window. Removing it recovered 3927 support points at 0.2020 m. The lowest palm and finger points were 0.1206 and 0.1582 m.

## Focused failures by trial

| ID | Object / part | Executor outcome | Selected score | Position error mm | Rotation error ° | Contact evidence |
|---:|---|---|---:|---:|---:|---|
| 8 | Mug/Handle only | approach_execution_failed | 0.852 | — | — | non_target / link 8 / 70 frames |
| 13 | Screwdriver/Handle only | failed | 0.915 | 1.1 | 0.2 | non_target / link 4 / 7 frames,  non_target / link 5 / 55 frames,  table / link 10 / 119 frames |
| 16 | Screwdriver/Metal shaft and tip | grasp_pose_not_reached | 0.916 | 9.3 | 0.7 | non_target / link 4 / 71 frames,  non_target / link 5 / 72 frames |
| 30 | Spatula/Handle only | approach_execution_failed | 0.971 | — | — | table / link 4 / 113 frames,  table / link 5 / 38 frames,  table / link 6 / 98 frames,  table / link 8 / 111 frames,  table / link 9 / 64 frames |
| 32 | Spatula/Blade only | approach_execution_failed | 0.957 | — | — | table / link 4 / 76 frames,  table / link 8 / 147 frames |
| 34 | Spatula/Handle and stem | approach_execution_failed | 0.976 | — | — | table / link 4 / 192 frames,  table / link 5 / 161 frames,  table / link 6 / 28 frames,  table / link 8 / 109 frames,  table / link 10 / 12 frames |
| 35 | Spatula/Handle only | failed | 0.978 | 0.0 | 0.0 | non_target / link 8 / 15 frames,  non_target / link 10 / 14 frames,  table / link 9 / 137 frames,  table / link 10 / 137 frames |
| 37 | Spatula/Blade only | grasp_pose_not_reached | 0.915 | 17.0 | 25.1 | table / link 8 / 154 frames |
| 41 | Wooden spoon (Replacement)/Handle only | grasp_pose_not_reached | 0.978 | 14.3 | 2.4 | non_target / link 5 / 70 frames,  table / link 9 / 3 frames,  table / link 10 / 3 frames |
| 43 | Wooden spoon (Replacement)/Bowl only | grasp_pose_not_reached | 0.839 | 16.0 | 30.1 | table / link 8 / 140 frames,  table / link 9 / 136 frames |
| 54 | Bottle/Body only | failed | 0.910 | 0.1 | 0.0 | non_target / link 4 / 53 frames,  non_target / link 6 / 27 frames,  non_target / link 8 / 34 frames |
| 57 | Bottle/Body only | failed | 0.903 | 0.1 | 0.0 | non_target / link 8 / 20 frames,  non_target / link 9 / 20 frames,  non_target / link 10 / 62 frames |
| 68 | Mug/Handle only | approach_execution_failed | 0.844 | — | — | non_target / link 8 / 71 frames |
| 76 | Screwdriver/Metal shaft and tip | grasp_pose_not_reached | 0.907 | 11.6 | 1.4 | non_target / link 4 / 71 frames,  non_target / link 5 / 70 frames |
| 89 | Spatula/Handle only | approach_execution_failed | 0.974 | — | — | table / link 4 / 97 frames,  table / link 5 / 187 frames |
| 91 | Spatula/Blade only | approach_execution_failed | 0.949 | — | — | table / link 4 / 88 frames,  table / link 8 / 94 frames |
| 94 | Spatula/Handle and stem | approach_execution_failed | 0.978 | — | — | non_target / link 3 / 17 frames,  table / link 4 / 155 frames,  table / link 5 / 244 frames,  table / link 9 / 42 frames,  table / link 10 / 40 frames |
| 97 | Spatula/Blade only | retreat_execution_failed | 0.846 | 1.1 | 2.0 | table / link 8 / 123 frames,  table / link 10 / 84 frames |
| 107 | Wooden spoon (Replacement)/Handle only | retreat_execution_failed | 0.943 | 3.2 | 1.2 | non_target / link 4 / 61 frames,  non_target / link 5 / 40 frames,  table / link 9 / 91 frames,  table / link 10 / 79 frames |
| 109 | Wooden spoon (Replacement)/Bowl only | grasp_pose_not_reached | 0.899 | 14.4 | 3.4 | table / link 8 / 71 frames,  table / link 10 / 84 frames |
| 117 | Bottle/Body only | failed | 0.931 | 0.1 | 0.0 | non_target / link 8 / 15 frames,  non_target / link 9 / 3 frames,  non_target / link 10 / 52 frames |

## Controls for the next experiment

- Keep the network, NBV, proposals and stopping fixed. Change only the table height filter and retry logic. Verify nonzero table costs on the spatula scenes.
- Distinguish a fingertip brushing the table from deep palm or arm penetration. Check execution even when planning returns ready.
- Check whether pregrasp motion displaces the bottle and whether the fingers enclose its body. Compare scores with a common backend.
- For blocked pairs, remove a screen in a controlled diagnostic. A success without the screen is evidence about the obstruction only.

Audit script`scripts/part_grasp/diagnose_object_execution.py`.See diagnosis.json for per-trial fields and source hashes.
