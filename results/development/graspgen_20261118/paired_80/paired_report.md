# Paired statistics and failure audit

Early failures can lower the overall mean. Conditional times describe successful trials only. Shared-success times appear separately.

| Method | Successful part tasks | Pickup | Mean seconds over attempts | Mean seconds on success | Mean fused frames |
|---|---:|---:|---:|---:|---:|
| GraspGen + contact evidence NBV | 4/16 | 7/16 | 16.64 | 18.85 | 20.19 |
| GraspGen part-guided sampling + region NBV | 3/16 | 5/16 | 16.29 | 19.63 | 19.69 |
| GraspGen + geometry NBV | 1/16 | 3/16 | 14.67 | 19.06 | 19.00 |
| GraspGen standard sampling + region NBV | 2/16 | 5/16 | 18.02 | 17.67 | 28.81 |
| VGN + Part region NBV | 4/16 | 5/16 | 24.12 | 18.63 | 56.94 |

## By task

| Method | Task | Strict part success | Pickup |
|---|---|---:|---:|
| GraspGen + contact evidence NBV | Mug/Mug handle only | 0/4 | 2/4 |
| GraspGen + contact evidence NBV | Mug/Outer and inner walls | 3/4 | 4/4 |
| GraspGen + contact evidence NBV | Screwdriver/Handle only | 1/4 | 1/4 |
| GraspGen + contact evidence NBV | Screwdriver/Metal shaft and tip | 0/4 | 0/4 |
| GraspGen part-guided sampling + region NBV | Mug/Mug handle only | 0/4 | 1/4 |
| GraspGen part-guided sampling + region NBV | Mug/Outer and inner walls | 1/4 | 2/4 |
| GraspGen part-guided sampling + region NBV | Screwdriver/Handle only | 2/4 | 2/4 |
| GraspGen part-guided sampling + region NBV | Screwdriver/Metal shaft and tip | 0/4 | 0/4 |
| GraspGen + geometry NBV | Mug/Mug handle only | 0/4 | 0/4 |
| GraspGen + geometry NBV | Mug/Outer and inner walls | 0/4 | 2/4 |
| GraspGen + geometry NBV | Screwdriver/Handle only | 1/4 | 1/4 |
| GraspGen + geometry NBV | Screwdriver/Metal shaft and tip | 0/4 | 0/4 |
| GraspGen standard sampling + region NBV | Mug/Mug handle only | 0/4 | 1/4 |
| GraspGen standard sampling + region NBV | Mug/Outer and inner walls | 1/4 | 3/4 |
| GraspGen standard sampling + region NBV | Screwdriver/Handle only | 1/4 | 1/4 |
| GraspGen standard sampling + region NBV | Screwdriver/Metal shaft and tip | 0/4 | 0/4 |
| VGN + Part region NBV | Mug/Mug handle only | 0/4 | 0/4 |
| VGN + Part region NBV | Mug/Outer and inner walls | 0/4 | 1/4 |
| VGN + Part region NBV | Screwdriver/Handle only | 4/4 | 4/4 |
| VGN + Part region NBV | Screwdriver/Metal shaft and tip | 0/4 | 0/4 |

## Paired success and time

A negative right-minus-left value favors the right policy. Few matching successes limit the speed comparison.

| Left | Right | Pairs | Left only | Right only | Both succeeded | Right minus left on shared successes (s) |
|---|---|---:|---:|---:|---:|---:|
| GraspGen + contact evidence NBV | GraspGen part-guided sampling + region NBV | 16 | 3 | 2 | 1 | 3.31 |
| GraspGen + contact evidence NBV | GraspGen + geometry NBV | 16 | 3 | 0 | 1 | -1.49 |
| GraspGen + contact evidence NBV | GraspGen standard sampling + region NBV | 16 | 3 | 1 | 1 | -1.99 |
| GraspGen + contact evidence NBV | VGN + Part region NBV | 16 | 3 | 3 | 1 | -2.68 |
| GraspGen part-guided sampling + region NBV | GraspGen + geometry NBV | 16 | 3 | 1 | 0 | — |
| GraspGen part-guided sampling + region NBV | GraspGen standard sampling + region NBV | 16 | 1 | 0 | 2 | -2.11 |
| GraspGen part-guided sampling + region NBV | VGN + Part region NBV | 16 | 1 | 2 | 2 | 1.20 |
| GraspGen + geometry NBV | GraspGen standard sampling + region NBV | 16 | 1 | 2 | 0 | — |
| GraspGen + geometry NBV | VGN + Part region NBV | 16 | 0 | 3 | 1 | -1.19 |
| GraspGen standard sampling + region NBV | VGN + Part region NBV | 16 | 1 | 3 | 1 | 0.27 |

## Contact logs

Grasp planning used relaxed settings. Counts represent trials with contact, with phase and duration recorded separately. No improvement in collision avoidance is claimed.

| Method | Trials with non-target contact | Trials with table contact |
|---|---:|---:|
| GraspGen + contact evidence NBV | 3/16 | 2/16 |
| GraspGen part-guided sampling + region NBV | 2/16 | 4/16 |
| GraspGen + geometry NBV | 2/16 | 2/16 |
| GraspGen standard sampling + region NBV | 4/16 | 3/16 |
| VGN + Part region NBV | 2/16 | 0/16 |

## Scope

- Trials match on object orientation and repetition. See paired_statistics.json for measured initial joint and object pose differences.
- Frames are fused throughout camera motion. See report.md for the number of view decisions.
- Preannotated meshes render visible labels. Hidden geometry is available for post-execution audits only.
- Upstream ActiveGrasp remains unchanged. These VGN/GraspGen rows compare development variants for part-conditioned grasping.
- The two objects and two orientations form a development set. Generalization requires new objects and layouts.
