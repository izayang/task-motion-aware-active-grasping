# Design history

The research notes are organized by topic. The current setup, task definitions and launch commands live in the [documentation index](../README.md).

| Question | Technical note | Supporting measurements |
| --- | --- | --- |
| How does the camera balance gain and cost? | [View planning](view-planning.md) | [Matched camera policies](../../baseline/view_comparison/README.md) |
| Why can a visible object be hard to grasp? | [Contact and execution](execution.md) | [Controlled development studies](../../results/development/README.md) |
| What can be compared across methods? | [Inputs and controls](comparisons.md) | [System and view baselines](../../baseline/README.md) |
| How should the recordings be read? | [Film guide](../media/README.md) | [Presentation notes](../presentation.md) |

## Original research log

The following links pin the complete original notes at commit `bc0fec9`. They include machine-specific commands, older label definitions and proposals that were later retired. The [file inventory](version_changed_files_20261119.txt) records paths as they stood in the November 19 revision.

### View selection and motion

- [Early motion-aware camera planner](https://github.com/izayang/task-motion-aware-active-grasping/blob/bc0fec95ead8ca9fdd89573b34c315054e074be7/docs/task_motion_pilot.md)
- [Scoring evidence along a path](https://github.com/izayang/task-motion-aware-active-grasping/blob/bc0fec95ead8ca9fdd89573b34c315054e074be7/docs/path_information_experiment.md)
- [Why the controller asks for another view](https://github.com/izayang/task-motion-aware-active-grasping/blob/bc0fec95ead8ca9fdd89573b34c315054e074be7/docs/reobservation_diagnosis_20261117.md)
- [Effect of a manually supplied free-space prior](https://github.com/izayang/task-motion-aware-active-grasping/blob/bc0fec95ead8ca9fdd89573b34c315054e074be7/docs/workspace_knowledge_experiment.md)
- [Fast contact scoring and trajectory samples](https://github.com/izayang/task-motion-aware-active-grasping/blob/bc0fec95ead8ca9fdd89573b34c315054e074be7/docs/focused_efficiency_20261118.md)
- [Predicting the next grasp while planning a view](https://github.com/izayang/task-motion-aware-active-grasping/blob/bc0fec95ead8ca9fdd89573b34c315054e074be7/docs/coupled_observation_action.md)
- [Selecting the uncoupled focused configuration](https://github.com/izayang/task-motion-aware-active-grasping/blob/bc0fec95ead8ca9fdd89573b34c315054e074be7/docs/focused_new_backend_20261127.md)

### Part labels and execution

- [Label definitions and retired assets](https://github.com/izayang/task-motion-aware-active-grasping/blob/bc0fec95ead8ca9fdd89573b34c315054e074be7/docs/contact_regions.md)
- [Visible label fusion and physical evaluation](https://github.com/izayang/task-motion-aware-active-grasping/blob/bc0fec95ead8ca9fdd89573b34c315054e074be7/docs/part_conditioned_grasping.md)
- [Mug-handle proposals with VGN and GraspGen](https://github.com/izayang/task-motion-aware-active-grasping/blob/bc0fec95ead8ca9fdd89573b34c315054e074be7/docs/mug_handle_diagnosis.md)
- [Backend integration and pose conventions](https://github.com/izayang/task-motion-aware-active-grasping/blob/bc0fec95ead8ca9fdd89573b34c315054e074be7/docs/graspgen_closed_loop.md)
- [Alignment of the simulation and action checks](https://github.com/izayang/task-motion-aware-active-grasping/blob/bc0fec95ead8ca9fdd89573b34c315054e074be7/docs/execution_alignment.md)
- [Recovery, alternative candidates and timing](https://github.com/izayang/task-motion-aware-active-grasping/blob/bc0fec95ead8ca9fdd89573b34c315054e074be7/docs/execution_selection_20261118.md)
- [Failures at approach and closure](https://github.com/izayang/task-motion-aware-active-grasping/blob/bc0fec95ead8ca9fdd89573b34c315054e074be7/docs/approach_closure_diagnosis_20261119.md)
- [Direction diversity on 22 conditions](https://github.com/izayang/task-motion-aware-active-grasping/blob/bc0fec95ead8ca9fdd89573b34c315054e074be7/docs/contact_alternatives_20261119.md)
- [Contact pose adjustment on 100 cases](https://github.com/izayang/task-motion-aware-active-grasping/blob/bc0fec95ead8ca9fdd89573b34c315054e074be7/docs/contact_refinement_20261119.md)
- [Fallback candidates after a rejected approach](https://github.com/izayang/task-motion-aware-active-grasping/blob/bc0fec95ead8ca9fdd89573b34c315054e074be7/docs/conditional_candidates_20261119.md)

### Experiments and related work

- [Part-conditioned grasping interfaces](https://github.com/izayang/task-motion-aware-active-grasping/blob/bc0fec95ead8ca9fdd89573b34c315054e074be7/docs/contact_region_related_work.md)
- [Comparison of task inputs and outcome definitions](https://github.com/izayang/task-motion-aware-active-grasping/blob/bc0fec95ead8ca9fdd89573b34c315054e074be7/docs/task_grasp_comparison_20261119.md)
- [Review of collision and computation costs](https://github.com/izayang/task-motion-aware-active-grasping/blob/bc0fec95ead8ca9fdd89573b34c315054e074be7/docs/collision_speed_review_20261118.md)
- [Four GraspGen experiments totaling 224 trials](https://github.com/izayang/task-motion-aware-active-grasping/blob/bc0fec95ead8ca9fdd89573b34c315054e074be7/docs/graspgen_night_experiments_20261118.md)
- [Camera, depth and replay conventions](https://github.com/izayang/task-motion-aware-active-grasping/blob/bc0fec95ead8ca9fdd89573b34c315054e074be7/docs/process_visualization_20261118.md)
- [Execution revisions and reproducibility notes](https://github.com/izayang/task-motion-aware-active-grasping/blob/bc0fec95ead8ca9fdd89573b34c315054e074be7/docs/version_changes_20261119.md)
- [External baselines and matched budgets](https://github.com/izayang/task-motion-aware-active-grasping/blob/bc0fec95ead8ca9fdd89573b34c315054e074be7/docs/baseline_plan_20261203.md)
- [Project handover and experimental milestones](https://github.com/izayang/task-motion-aware-active-grasping/blob/bc0fec95ead8ca9fdd89573b34c315054e074be7/docs/Antigravity_Gemini_%E9%A1%B9%E7%9B%AE%E4%BA%A4%E6%8E%A5_20261129.md)

[Original talk and Q&A](https://github.com/izayang/task-motion-aware-active-grasping/blob/bc0fec95ead8ca9fdd89573b34c315054e074be7/demos/ME4670J_20261203/%E8%AE%B2%E7%A8%BF%E4%B8%8E%E7%AD%94%E7%96%91.md) · [Original setup guide](https://github.com/izayang/task-motion-aware-active-grasping/blob/bc0fec95ead8ca9fdd89573b34c315054e074be7/docs/setup.md)
