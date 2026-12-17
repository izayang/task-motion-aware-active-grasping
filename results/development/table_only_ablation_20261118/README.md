# Isolating the table estimate

The support-only update removes the erroneous height window, uses the joint pose at exposure and retries a failed estimate. It clears stale zero costs after recovery. Both arms use a soft penalty of weight 10, palm and finger margins of 3 and 5 mm, the same auxiliary map and an unchanged executor.

## Paired outcomes

| Metric | Previous build | Table fix only |
| --- | ---: | ---: |
| Stable pickups | 16/24 | 15/24 |
| Correct pickup | 16/24 (66.7%) | 14/24 (58.3%) |
| Mean search and execution time, including failures | 17.34 s | 17.45 s |
| Median time | 17.34 s | 17.61 s |
| Mean fused frames | 17.38 | 16.83 |
| Missing table estimate | 3/24 | 0/24 |
| Mean table estimation | 2.00 ms | 3.89 ms |
| Planning attempts | 24 | 24 |
| Mean candidate planning time | 1.149 s | 1.153 s |
| Screen contacts | 9/24 | 13/24 |
| Palm/Arm–table contacts | 6/24 | 4/24 |
| Finger–table contacts | 10/24 | 8/24 |

## By object

| Object | Earlier part successes | Table fix part successes |
| --- | ---: | ---: |
| Mug · Handle, Outer wall only, Both walls | 5/6 | 5/6 |
| Screwdriver · Handle, Metal shaft | 2/4 | 2/4 |
| Spatula · Handle, Blade, Handle and stem | 2/6 | 2/6 |
| Spoon · Handle, Bowl | 3/4 | 2/4 |
| Bottle · Body, Cap | 4/4 | 3/4 |

The two arms alternate within pairs. They share the 0.8 quality threshold, 12-frame stability rule and motion weight of 0.25. Collision physics stays active. The spoon uses the revised two-region labels.

Repairing estimation alone did not improve task success on these 24 conditions. The [next study](../known_table_obstacle_ablation_20261118/README.md) pins the table height to isolate observed obstacle handling.
