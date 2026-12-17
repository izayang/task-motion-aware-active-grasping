# Five systems on 30 layouts and two seeds

[Registration](registration.json) · [SHA-256](registration.sha256) · [First batch](batch1_summary.json) · [Both batches](final_summary.json) · [Trial data](final_trials.json)

Each of two batches contains 30 layouts × five methods. The order is shuffled within each layout. The five arms share a seed within each batch. The second batch uses a new seed. This controls the simulator, Python, NumPy and the development grasp generator where supported. Asynchronous ROS and OMPL can still vary.

The selection excludes nine previously studied layouts and uses scene geometry only. Ten layouts fall in each initial whole-object occlusion band. Two renders from the initial wrist pose, with and without screens, supply reference and visible pixel counts for the target and its requested part.

Eight layout requests constrain direction. The side requests cover the lightly occluded mug body, moderately occluded bottle body, heavily occluded marker cap and heavily occluded spoon handle. The overhead requests cover the heavily occluded mug body, lightly occluded bottle cap, moderately occluded marker body and lightly occluded screwdriver handle. The other 22 have no direction requirement.

## What changed

| Arm | System |
| --- | --- |
| G1 | Upstream ActiveGrasp |
| G2 | Geometry with motion weight 0.25 |
| G3 | Focused contact with zero motion weight |
| G4 | Focused contact with motion weight 0.25 |
| G5 | G4 with an extra terminal approach check |

G2–G5 share a candidate generator and executor. Reason-specific retries are disabled. G1 lifted 22 objects and met five part tasks. G4 completed 38 tasks, as did G2. Each of G2 and G4 had seven successes the other missed. The G1–G4 comparison changes multiple components, so the difference cannot be attributed to view scoring alone.

The terminal check blocked 102 of 147 candidate checks. G5 completed 25 tasks, with 17 clean successes versus G4's 13. Rejecting more approaches trades execution opportunities for clearance. See the [frame diagnostics](frozen_frame_diagnostics.json) and [preflight](preflight_release.json).

Treat layouts as resampling units and average the two seeds within each layout. The [view-only comparison](../../baseline/view_comparison/README.md) is a separate batch.
