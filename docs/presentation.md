# Presenting active grasping under occlusion

These speaking notes follow the original three comparisons. The [current film](media/active-grasping.mp4) shows five representative tasks. Pause the mug sequence to point out the handle in the segmented cloud and the two screens in front of the arm.

## 1. Define a successful grasp

Suppose we ask the robot to pick up a bottle by the cap. One finger lands on the cap, the other lands on the bottle body, and the bottle rises. We give the robot credit for lifting the object. It still misses the requested task. We check each finger because a combined force score could hide that mistake.

## 2. Read the recording

The left panel shows what the wrist camera sees. The center view shows how far the whole arm must travel to get a better angle. On the right, the target points, reconstructed surface and measured obstacles update as the camera moves. Watch the teal region. It shows how much of the requested part the robot has actually observed.

The robot considers what another observation could reveal about the two contacts and how much time it takes to get there. Once a candidate stays reliable, the arm plans the grasp, closes the gripper and lifts. Only after the lift do we use the simulated contact forces to score the result.

## 3. Compare the full systems

On [30 layouts and two seeds](../results/strict_main_20261127/README.md), upstream ActiveGrasp lifted 22 objects and met five part requests. Our G4 configuration met 38. That 55-percentage-point difference includes the generator, task checks and execution. With a common backend, geometry also met 38, and each policy had seven unique successes.

Adding a terminal clearance check blocked 102 of 147 checks. Task successes fell to 25 while clean successes rose from 13 to 17. An extra check can prevent contact but also eliminate a usable route.

## 4. Isolate camera motion

In the [view-only comparison](../baseline/view_comparison/README.md), the stationary camera was free to take repeated frames. It reached 22 successes, compared with 44 for G4. The fixed arc reached 32 with early stopping and 41 with a full sweep. G4 saved 4.86 s on average against the full sweep. The interval for the success difference included zero.

The fixed route had three possible waypoints, while the active policies had up to eight decisions. This motivated a budget-matched control.

## 5. Give random views the same budget

We [matched the candidate pool, planning checks and stop rules](../baseline/view_comparison/batch3/README.md). G4 and random each succeeded 39 times. Both succeeded in 33 cases, and each won six alone. Random traveled about 12 cm less and finished 3.28 s sooner on average.

The [external view module](../baseline/view_comparison/external_summary.json) reached the screwdriver handle in six trials. One direction exceeded the 30° limit by 0.000169°. We selected this subset for semantic alignment, so these six trials say little about other objects.

## 6. Explain where the time went

G4 issued 109 moves and random issued 133. The mean straight-line distance from a decision pose to the selected endpoint was 45.03 cm for G4 and 33.40 cm for random. These differ from camera path length. The mean planning-phase times were 3.47 and 0.49 s. This phase includes scene updates, candidate evaluation and planning. It overlaps several sources of work.

In the earlier view comparison, 27 of 29 G4 successes with extra contact involved a screen during grasp execution. The median peak additional normal force was 33.2 N in simulation. Two cases met the screen-drop proxy. These observations motivate reporting extra contact beside the task score.

## 7. Close with the engineering trade-off

Moving the wrist improved access to hidden parts in this benchmark. The additional cost of exhaustively planning candidate paths was harder to justify. A [follow-up experiment](../baseline/view_comparison/lazy_random_200/report.md) ranked endpoints first and planned only as needed. The lazy policy and the random policy each met 145 of 200 new tasks.

## Discussion notes

**Why does G4 score 38, 44 and 39?** These are separate batches. Seven outcomes changed between the last two runs even with matching process seeds. The logs do not isolate scheduling, rendering or planning as the cause. Use within-batch comparisons.

**Did the random policy prove equivalent?** The matched success difference was zero with a 95% interval from −11.7 to +11.7 percentage points. An equivalence claim would need a prespecified margin and tighter uncertainty.

**What happened to the interrupted run?** The [recovery record](../baseline/view_comparison/batch3/recovery.json) retains four completed attempts and restarts 56. The scored set has 120 unique layout, seed and policy combinations.

**What counts as dropping a screen?** The proxy requires the screen center to move more than 10 cm below the tabletop. The equal-budget comparison recorded one such event for G4 and four for random. The difference interval includes zero.
