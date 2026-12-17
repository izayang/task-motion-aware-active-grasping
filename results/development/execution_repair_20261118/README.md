# Table estimates, obstacle maps and execution

The combined update fixed a height filter that discarded the table, removed the robot from depth observations using its pose at exposure, and checked the approach against observed geometry. These changes were tested together on 26 tasks.

## Task outcomes

| Same 26 scenes/Task | Earlier build | Combined fixes |
| --- | ---: | ---: |
| Pickup with correct part | 15/26 (57.7%) | 16/26 (61.5%) |
| Execution started | 26/26 | 16/26 |
| Mean search and execution time, including failures | 17.46 s | 67.11 s |
| Mean frames | 16.85 | 40.08 |
| Trials with screen contact | 14/26 | 0/26 |
| During observation | 0/26 | 0/26 |

## By object

| Object | Previous successes | Revised successes |
| --- | ---: | ---: |
| Mug | 5/6 | 5/6 |
| Screwdriver | 1/4 | 2/4 |
| Spatula | 2/6 | 3/6 |
| Spoon (Frozen three-part labels) | 3/6 | 3/6 |
| Bottle | 4/4 | 3/4 |

The gain was one task. No screen contact was logged with the combined update, but ten attempts never entered execution and the mean duration nearly quadrupled. The team separated [support estimation](../table_only_ablation_20261118/README.md) from [obstacle handling](../known_table_obstacle_ablation_20261118/README.md) in follow-up experiments.

Two distinct maps matter here. A camera path can use accumulated geometry while a grasp planner still receives a permissive scene. An available plan does not guarantee clearance in the simulator. The historical spoon also used a different label split. See the [scope of earlier successes](historical_success_scope.md).
