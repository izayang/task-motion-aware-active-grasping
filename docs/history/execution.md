# Contact evidence, execution and recovery

## Why a visible handle can still fail

The mug study separated three events. The camera exposed handle pixels, the network generated a candidate compatible with those pixels, and the robot found a path to close the fingers. Each can fail independently. In the [six-layout pilot](../../results/proposal_pilot_20261127/README.md), mug 191 exposed the handle but never reached the quality threshold. Two visible spoon bowls reached high candidate quality and still failed motion validation.

The first VGN studies retained voxel scores across views. The GraspGen integration used the upstream pretrained generator and discriminator on observed target points. The discriminator scores geometry. A separate bilateral check estimates first contact on each side of the closing volume. The early implementation required observed support on both sides and an estimated opening between 3 and 80 mm. This geometric test can disagree with contact after closure.

[GraspGen client](../../src/active_grasp/graspgen_client.py) · [Pose conversion](../../src/active_grasp/graspgen_geometry.py) · [Finger geometry](../../src/active_grasp/finger_contact_geometry.py)

## What the execution studies isolated

1. **Generator and stopping.** The [224-attempt series](../../results/development/graspgen_20261118/README.md) separated backend selection, execution controls, support costs and stable-candidate choice. The historical VGN threshold was 0.9 and the GraspGen threshold was 0.8. Their scores come from different models.
2. **Support estimation.** An early height window used the search box as a proxy for the tabletop and retained no support samples in two failed trials. [Reprocessing the depth](../../results/development/object_execution_diagnosis_20261118/README.md) recovered a plane at 0.202 m. Fixing the estimator alone did not increase the paired success count.
3. **Observed obstacles.** A motion plan depends on the geometry given to its planner. The [known-table comparison](../../results/development/known_table_obstacle_ablation_20261118/README.md) excluded occluders in one planning map and included observed surfaces in the other. Both simulated physical collisions. The latter plan took longer, especially when the initial choice was blocked.
4. **Alternative approaches.** The [three rounds](../../results/development/approach_repair_20261119/README.md) tested gripper and arm scores, table-aware proposals and tolerance. The final combination passed 18/22 part checks. Removing a clear pre-closure disturbance left 17/22. A later direction-diversity build also recorded 17/22, with a different all-attempt mean of 20.04 s.
5. **Contact pose and conditional candidates.** The [100-scene paired study](../../results/development/contact_refinement_20261119/paired_summary.json) recorded 64 pickups before refinement and 68 after. Across light, moderate and heavy occlusion the counts changed from 25, 20 and 19 to 24, 22 and 22. A [later single-version run](../../results/development/conditional_candidates_20261119/summary_100.json) lifted 81/100 in 19.01 s on successes. The runs have different controls.

## Current execution boundary

The [registered preset](../../cfg/contact_regions/approach_repair.json) keeps a known finite table plane. The planner evaluates observed surfaces around the open hand and arm during camera motion. Transit to pregrasp and the lift use measured obstacles. The final 6 cm uses a more permissive map. This explains how unintended contact can occur after a feasible plan.

At most four full plans enter each validation, with a nominal 1.5 s action-check budget. When the first choice is rejected, one extra validation can run within a six-second recovery window. A nearby actual endpoint can proceed only if fresh depth and the observed part history still support allowed contacts on both sides. The lift is then replanned from the actual pose.

[Candidate screening](../../src/active_grasp/candidate_screening.py) · [Observed obstacles](../../src/active_grasp/observed_obstacles.py) · [Recovery](../../src/active_grasp/contact_recovery.py) · [Execution](../../src/active_grasp/checked_executor.py)

## Why the contact metric changed

A strict 3 mm all-contact rule treated thin-wall disagreements as uncertain. Later studies tested per-frame normal-force rules with distance tolerances. The [current audit](../method.md#auditing-the-outcome) follows the surface boundary at finger scale and aggregates over a hold window. The [historical reanalysis](../../results/development/contact_success_finger_scale_20261118/README.md) rescores old trajectories. It cannot change the grasp that was executed.
