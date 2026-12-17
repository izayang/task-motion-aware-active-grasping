# Paired statistics and failure audit

Early failures can lower the overall mean. Conditional times describe successful trials only. Shared-success times appear separately.

| Method | Successful part tasks | Pickup | Mean seconds over attempts | Mean seconds on success | Mean fused frames |
|---|---:|---:|---:|---:|---:|
| VGN Region NBV + same executor | 4/16 | 5/16 | 24.65 | 19.34 | 57.50 |
| Contact verification + same executor | 6/16 | 7/16 | 19.99 | 22.48 | 18.44 |
| Contact NBV + approach feedback | 4/16 | 7/16 | 69.53 | 27.07 | 40.81 |
| GraspGen Region NBV + same executor | 6/16 | 8/16 | 20.92 | 24.17 | 19.56 |
| GraspGen Contact NBV + no grasp scene | 7/16 | 9/16 | 20.86 | 23.42 | 19.69 |

## By task

| Method | Task | Strict part success | Pickup |
|---|---|---:|---:|
| VGN Region NBV + same executor | Mug/Mug handle only | 0/4 | 0/4 |
| VGN Region NBV + same executor | Mug/Outer and inner walls | 0/4 | 1/4 |
| VGN Region NBV + same executor | Screwdriver/Handle only | 4/4 | 4/4 |
| VGN Region NBV + same executor | Screwdriver/Metal shaft and tip | 0/4 | 0/4 |
| Contact verification + same executor | Mug/Mug handle only | 3/4 | 4/4 |
| Contact verification + same executor | Mug/Outer and inner walls | 2/4 | 2/4 |
| Contact verification + same executor | Screwdriver/Handle only | 0/4 | 0/4 |
| Contact verification + same executor | Screwdriver/Metal shaft and tip | 1/4 | 1/4 |
| Contact NBV + approach feedback | Mug/Mug handle only | 2/4 | 2/4 |
| Contact NBV + approach feedback | Mug/Outer and inner walls | 1/4 | 4/4 |
| Contact NBV + approach feedback | Screwdriver/Handle only | 1/4 | 1/4 |
| Contact NBV + approach feedback | Screwdriver/Metal shaft and tip | 0/4 | 0/4 |
| GraspGen Region NBV + same executor | Mug/Mug handle only | 3/4 | 3/4 |
| GraspGen Region NBV + same executor | Mug/Outer and inner walls | 2/4 | 4/4 |
| GraspGen Region NBV + same executor | Screwdriver/Handle only | 0/4 | 0/4 |
| GraspGen Region NBV + same executor | Screwdriver/Metal shaft and tip | 1/4 | 1/4 |
| GraspGen Contact NBV + no grasp scene | Mug/Mug handle only | 2/4 | 2/4 |
| GraspGen Contact NBV + no grasp scene | Mug/Outer and inner walls | 2/4 | 4/4 |
| GraspGen Contact NBV + no grasp scene | Screwdriver/Handle only | 1/4 | 1/4 |
| GraspGen Contact NBV + no grasp scene | Screwdriver/Metal shaft and tip | 2/4 | 2/4 |

## Paired success and time

A negative right-minus-left value favors the right policy. Few matching successes limit the speed comparison.

| Left | Right | Pairs | Left only | Right only | Both succeeded | Right minus left on shared successes (s) |
|---|---|---:|---:|---:|---:|---:|
| VGN Region NBV + same executor | Contact verification + same executor | 16 | 4 | 6 | 0 | — |
| VGN Region NBV + same executor | Contact NBV + approach feedback | 16 | 3 | 3 | 1 | 17.57 |
| VGN Region NBV + same executor | GraspGen Region NBV + same executor | 16 | 4 | 6 | 0 | — |
| VGN Region NBV + same executor | GraspGen Contact NBV + no grasp scene | 16 | 3 | 6 | 1 | -2.13 |
| Contact verification + same executor | Contact NBV + approach feedback | 16 | 4 | 2 | 2 | 4.24 |
| Contact verification + same executor | GraspGen Region NBV + same executor | 16 | 1 | 1 | 5 | 2.06 |
| Contact verification + same executor | GraspGen Contact NBV + no grasp scene | 16 | 4 | 5 | 2 | 2.48 |
| Contact NBV + approach feedback | GraspGen Region NBV + same executor | 16 | 1 | 3 | 3 | -0.82 |
| Contact NBV + approach feedback | GraspGen Contact NBV + no grasp scene | 16 | 2 | 5 | 2 | 3.56 |
| GraspGen Region NBV + same executor | GraspGen Contact NBV + no grasp scene | 16 | 3 | 4 | 3 | 2.04 |

## Contact logs

Grasp planning used relaxed settings. Counts represent trials with contact, with phase and duration recorded separately. No improvement in collision avoidance is claimed.

| Method | Trials with non-target contact | Trials with table contact |
|---|---:|---:|
| VGN Region NBV + same executor | 0/16 | 0/16 |
| Contact verification + same executor | 9/16 | 8/16 |
| Contact NBV + approach feedback | 2/16 | 3/16 |
| GraspGen Region NBV + same executor | 7/16 | 5/16 |
| GraspGen Contact NBV + no grasp scene | 9/16 | 6/16 |

## Scope

- Trials match on object orientation and repetition. See paired_statistics.json for measured initial joint and object pose differences.
- Frames are fused throughout camera motion. See report.md for the number of view decisions.
- Preannotated meshes render visible labels. Hidden geometry is available for post-execution audits only.
- Upstream ActiveGrasp remains unchanged. These VGN/GraspGen rows compare development variants for part-conditioned grasping.
- The two objects and two orientations form a development set. Generalization requires new objects and layouts.
