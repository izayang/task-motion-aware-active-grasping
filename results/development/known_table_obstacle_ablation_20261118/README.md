# Adding observed obstacles with a known table

Both policies use the same calibrated support height, contact evidence and observation budget. Only the execution map changes. Physics remains active in both groups.

## Controls

| Setting | Control `off` | Obstacle arm `obstacles` |
| --- | --- | --- |
| Known table | Shared base-frame setup z=0.2 m | Same |
| Table score | Soft cost, Weight 10 | Same |
| Non-target points | Synchronized depth, Target mask and joint angles at exposure, Accumulated in both | Same |
| Execution map | Empty, Self-collision and physics active | Visible occluders only |
| Camera planning and NBV | Shared focused score and camera map | Same |
| Motion weight | 0.25 | Same |
| Candidates and stopping | GraspGen Score 0.8, 12 stable frames, Near-best margin 0.02, At most four qualifying candidates per cycle | Same |
| Full action precheck | Transit to pregrasp, 6 cm Approach, 5 cm Lift | Same |
| Table/Target collision mesh | None | None |
| Hard palm rejection, Low-score fallback | None | None |

## Paired outcomes

| Metric | Known table control | Add observed obstacles only |
| --- | ---: | ---: |
| Compliant pickup | 13/24 (54.2%) | 18/24 (75.0%) |
| Execution started | 24/24 | 21/24 |
| Mean total time, including failures | 17.15 s | 29.42 s |
| Median total time | 16.95 s | 20.54 s |
| Mean fused frames | 17.88 | 27.96 |
| Planning attempts | 24 | 59 |
| Mean planning checks per trial | 1.14 s | 6.42 s |
| Mean point fusion time | 0.117 s | 0.188 s |
| Robot–screen contact | 12/24 | 0/24 |
| Palm/Arm–table contact | 4/24 | 4/24 |
| Fingertip–table contact | 9/24 | 8/24 |
| Object–screen contact | 2/24 | 0/24 |

## Object breakdown

| Deadline for part success | Control | Obstacle arm |
| --- | ---: | ---: |
| 20 s | 10/24 | 9/24 |
| 30 s | 13/24 | 14/24 |
| 45 s | 13/24 | 17/24 |
| 60 s | 13/24 | 17/24 |

## Failure cases

| Object | Control part success | Obstacle part success | Control mean time | Obstacle mean time |
| --- | ---: | ---: | ---: | ---: |
| Mug | 5/6 | 5/6 | 19.07 s | 26.13 s |
| Screwdriver | 3/4 | 2/4 | 19.60 s | 36.05 s |
| Spatula | 2/6 | 4/6 | 15.27 s | 30.08 s |
| Spoon | 1/4 | 3/4 | 16.23 s | 38.84 s |
| Bottle | 2/4 | 4/4 | 15.54 s | 17.32 s |

The obstacle map raised correct pickups from 13 to 18 and reduced robot–screen contacts from 12 to zero. It required 59 planning attempts instead of 24. Three trials never entered execution. The mean time includes those failures.

This comparison isolates the input to the grasp planner for the registered conditions. The known table is a shared prior. The robot still has no access to unobserved screen geometry.
