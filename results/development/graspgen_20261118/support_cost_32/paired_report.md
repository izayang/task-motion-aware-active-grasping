# Paired statistics and failure audit

Early failures can lower the overall mean. Conditional times describe successful trials only. Shared-success times appear separately.

| Method | Successful part tasks | Pickup | Mean seconds over attempts | Mean seconds on success | Mean fused frames |
|---|---:|---:|---:|---:|---:|
| GraspGen Contact NBV + no grasp scene | 8/16 | 9/16 | 21.48 | 23.43 | 19.81 |
| Contact NBV + observed table penalty | 10/16 | 11/16 | 21.39 | 21.69 | 18.81 |

## By task

| Method | Task | Strict part success | Pickup |
|---|---|---:|---:|
| GraspGen Contact NBV + no grasp scene | Mug/Mug handle only | 3/4 | 3/4 |
| GraspGen Contact NBV + no grasp scene | Mug/Outer and inner walls | 3/4 | 4/4 |
| GraspGen Contact NBV + no grasp scene | Screwdriver/Handle only | 0/4 | 0/4 |
| GraspGen Contact NBV + no grasp scene | Screwdriver/Metal shaft and tip | 2/4 | 2/4 |
| Contact NBV + observed table penalty | Mug/Mug handle only | 3/4 | 3/4 |
| Contact NBV + observed table penalty | Mug/Outer and inner walls | 3/4 | 4/4 |
| Contact NBV + observed table penalty | Screwdriver/Handle only | 3/4 | 3/4 |
| Contact NBV + observed table penalty | Screwdriver/Metal shaft and tip | 1/4 | 1/4 |

## Paired success and time

A negative right-minus-left value favors the right policy. Few matching successes limit the speed comparison.

| Left | Right | Pairs | Left only | Right only | Both succeeded | Right minus left on shared successes (s) |
|---|---|---:|---:|---:|---:|---:|
| GraspGen Contact NBV + no grasp scene | Contact NBV + observed table penalty | 16 | 4 | 6 | 4 | -1.23 |

## Contact logs

Grasp planning used relaxed settings. Counts represent trials with contact, with phase and duration recorded separately. No improvement in collision avoidance is claimed.

| Method | Trials with non-target contact | Trials with table contact |
|---|---:|---:|
| GraspGen Contact NBV + no grasp scene | 8/16 | 6/16 |
| Contact NBV + observed table penalty | 11/16 | 4/16 |

## Scope

- Trials match on object orientation and repetition. See paired_statistics.json for measured initial joint and object pose differences.
- Frames are fused throughout camera motion. See report.md for the number of view decisions.
- Preannotated meshes render visible labels. Hidden geometry is available for post-execution audits only.
- Upstream ActiveGrasp remains unchanged. These VGN/GraspGen rows compare development variants for part-conditioned grasping.
- The two objects and two orientations form a development set. Generalization requires new objects and layouts.
