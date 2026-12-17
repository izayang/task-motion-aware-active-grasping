# Development experiments

These studies trace changes to the contact rules, camera objective and execution pipeline. Earlier object sets include tools that were later retired. Results apply to the labels, seeds and metrics frozen for each study.

| Development question | Evidence |
| --- | --- |
| How does changing the generator affect the closed loop? | [224 GraspGen trials](graspgen_20261118/README.md) |
| What changes when contact evidence is computed faster? | [Focused scoring](focused_efficiency_20261118/optimization_report.md) · [Catalog coverage](catalog_coverage_20261118/catalog_report.md) |
| Which surface contacts count? | [Retired distance rule](contact_success_revision_20261118/README.md) · [Finger-scale rule](contact_success_finger_scale_20261118/README.md) |
| Where does execution fail? | [Object diagnosis](object_execution_diagnosis_20261118/README.md) · [Combined repairs](execution_repair_20261118/README.md) |
| Which geometry changes help? | [Table estimate](table_only_ablation_20261118/README.md) · [Observed obstacles](known_table_obstacle_ablation_20261118/README.md) |
| Can another candidate recover a failure? | [Candidate choice](execution_selection_20261118/README.md) · [Approach and closure](approach_repair_20261119/README.md) |
| What happened after the pilot? | [Contact refinement](contact_refinement_20261119/) · [Conditional candidates](conditional_candidates_20261119/summary_100.json) |
| What preceded the 400-scene comparison? | [50-scene repeat](multi50_repeat_20261124.json) · [Feedback freeze](action_feedback_freeze_20261125.json) · [Coupled policy](coupled400_20261126.json) |

[Earlier clean-checkout replay](repository_validation_20261118/clean_checkout_demo.mp4) · [Experiment index](../README.md) · [Design history](../../docs/history/README.md)
