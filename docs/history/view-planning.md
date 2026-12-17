# How the view policy evolved

## From a camera command to a checked trajectory

The original [ActiveGrasp](https://github.com/ethz-asl/active_grasp) workflow integrates depth, predicts grasp quality with VGN and checks stability over time. The first extension kept that loop and replaced a direct Cartesian camera velocity command with a [planned camera trajectory](../../src/active_grasp/planned_camera.py). Each arm of the early ablation evaluated the same candidate paths.

The [ranking helper](../../src/active_grasp/view_objective.py) discards paths that are infeasible or have invalid estimates. For feasible candidates it divides each gain by the sum of gains and each cost by the sum of costs. It subtracts the normalized cost multiplied by the motion weight. An empty feasible set returns no choice. A zero sum uses a small denominator floor. Stable candidate order breaks exact ties.

The early pilot compared the length of the joint-space curve with endpoint distance. The main comparison uses planned trajectory time with weight 0.25. Joint travel sums Euclidean increments of all seven joints along the path. A short camera displacement can still require a long arm movement.

## What a view can reveal

**Geometry** values unknown surface behind the observed object. **Region** gives priority to the requested part. **Focused contact** refines the question to where the fingers could meet the visible object. Its scale comes from the robust middle extent of the visible part. A screwdriver's length should not make the whole shaft equally useful for a handle grasp.

Early [direction weights](../../src/active_grasp/task_motion_score.py) used grasp hypotheses to favor a desired approach. A separate [path-information experiment](../../src/active_grasp/path_information.py) sampled several positions along each trajectory. It counted newly visible voxels once and accumulated evidence for contacts and clearance. An image captured in motion may make the endpoint unnecessary. The cost of scoring every path still matters.

Some repeated views came from a waiting window after a failed plan. Others were triggered by insufficient evidence along the arm corridor or unstable side grasps. These reasons require different fixes. The [workspace prior](../../src/active_grasp/workspace_knowledge.py) experiment declared additional overhead space free. That gives the planner extra information and was excluded from the main method.

## Coupling observation to a future action

The [coupled policy](../../src/active_grasp/observation_action.py) scored a possible observation together with a reference grasp, predicted the likely stopping pose and reused visibility evidence within a finite planning budget. It could prefer the associated grasp downstream. This changes more than the view objective.

In the [older backend run](../../results/development/coupled400_20261126.json), the coupled version lifted 299/400 objects in 18.71 s on its own successes. Geometry lifted 305/400 in 21.67 s. On their 249 shared pickups the coupled version took 13.8% less time. The later [shared-backend comparison](../../results/github_views_new_backend400_20261126/README.md) recorded 321 focused and 301 coupled pickups. The current focused preset leaves coupling and reference-grasp preference off.

## Planning effort

When the [random policy](../../baseline/view_comparison/batch3/README.md) matched G4's success count with less planning, the next experiment ranked endpoints before paying for candidate motion plans. The [lazy policy](../../src/active_grasp/lazy_contact_view.py) reduced solved path calls in the pilot. On [200 fresh layouts](../../baseline/view_comparison/lazy_random_200/report.md), both lazy and random policies completed 145 tasks. The study separates ranking, planning, camera execution and grasp time.

## Design references

The pilot drew on [ActPerMoMa](https://arxiv.org/abs/2310.00433) for reasoning about observation during motion, [active vision for dexterous grasping](https://arxiv.org/abs/1708.04185) for contact-centered sensing and [MoveIt Task Constructor](https://moveit.github.io/moveit_task_constructor/basics.html) for staged feasibility checks. The project uses its own controller and existing MoveIt interfaces.
