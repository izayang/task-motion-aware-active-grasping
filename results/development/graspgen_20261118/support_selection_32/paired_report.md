# Paired statistics and failure audit

Early failures can lower the overall mean. Conditional times describe successful trials only. Shared-success times appear separately.

| Method | Successful part tasks | Pickup | Mean seconds over attempts | Mean seconds on success | Mean fused frames |
|---|---:|---:|---:|---:|---:|
| Contact NBV + table penalty + stable selection | 11/16 | 15/16 | 27.94 | 27.42 | 23.81 |
| Contact NBV + observed table penalty | 8/16 | 12/16 | 21.95 | 23.18 | 19.12 |

## By task

| Method | Task | Strict part success | Pickup |
|---|---|---:|---:|
| Contact NBV + table penalty + stable selection | Mug/Mug handle only | 2/4 | 3/4 |
| Contact NBV + table penalty + stable selection | Mug/Outer and inner walls | 1/4 | 4/4 |
| Contact NBV + table penalty + stable selection | Screwdriver/Handle only | 4/4 | 4/4 |
| Contact NBV + table penalty + stable selection | Screwdriver/Metal shaft and tip | 4/4 | 4/4 |
| Contact NBV + observed table penalty | Mug/Mug handle only | 1/4 | 3/4 |
| Contact NBV + observed table penalty | Mug/Outer and inner walls | 2/4 | 4/4 |
| Contact NBV + observed table penalty | Screwdriver/Handle only | 3/4 | 3/4 |
| Contact NBV + observed table penalty | Screwdriver/Metal shaft and tip | 2/4 | 2/4 |

## Paired success and time

A negative right-minus-left value favors the right policy. Few matching successes limit the speed comparison.

| Left | Right | Pairs | Left only | Right only | Both succeeded | Right minus left on shared successes (s) |
|---|---|---:|---:|---:|---:|---:|
| Contact NBV + table penalty + stable selection | Contact NBV + observed table penalty | 16 | 5 | 2 | 6 | -4.86 |

## Contact logs

Grasp planning used relaxed settings. Counts represent trials with contact, with phase and duration recorded separately. No improvement in collision avoidance is claimed.

| Method | Trials with non-target contact | Trials with table contact |
|---|---:|---:|
| Contact NBV + table penalty + stable selection | 11/16 | 1/16 |
| Contact NBV + observed table penalty | 9/16 | 4/16 |

## Scope

- Trials match on object orientation and repetition. See paired_statistics.json for measured initial joint and object pose differences.
- Frames are fused throughout camera motion. See report.md for the number of view decisions.
- Preannotated meshes render visible labels. Hidden geometry is available for post-execution audits only.
- Upstream ActiveGrasp remains unchanged. These VGN/GraspGen rows compare development variants for part-conditioned grasping.
- The two objects and two orientations form a development set. Generalization requires new objects and layouts.
