# What does moving the wrist camera buy?

[Registration](registration.json) · [First seed](batch1_summary.json) · [Paired summary](final_summary.json) · [All 360 trials](final_trials.json) · [Plotting code](report.py)

The six policies use the same grasp backend, 30 layouts and two seeds per layout. The stationary wrist can repeatedly observe the scene to meet the 12-frame stability requirement. The two fixed routes use up to three arc waypoints. The active policies have up to eight decisions. All share the frame budget.

![Task success and camera travel across six policies](final.png)

## Paired differences

The contact policy (G4) gained 24 successes and lost two against the stationary wrist. The difference was 36.7 percentage points with a layout-bootstrap 95% interval of 20.0 to 53.3 points. Average travel rose from 0.2 to 73.4 cm, including failures.

Early stopping on the fixed arc saved 44.1 cm but reduced success from 41 to 32 out of 60. G4 had three more successes than a full sweep. G4 and geometry (G2) differed on seven trials, four favoring G4 and three favoring G2. Their success difference interval spans −3.3 to +6.7 percentage points.

![Paired intervals for task success and camera travel](paired_differences.png)

The [five-system experiment](../../results/strict_main_20261127/README.md) recorded G4 at 38/60. Its separate run cannot replace the matched reference here. For equal observation budgets, see the [random comparison](batch3/README.md), the [four-policy pilot](g4_v2/protocol.md) and the [200-layout follow-up](lazy_random_200/report.md).

## Transfer to an external view module

[GCNGrasp-VP](../observation_preflight.md) uses an object category, verb and visible points. G4 uses visible part labels. We shared the feasible viewpoints and grasp backend on three selected screwdriver layouts. The external module reached the handle six times. One direction measured 30.000169°, just beyond the 30° limit. The sample is too small for a cross-object ranking.

[External summary](external_summary.json) · [Trial records](external_trials.json) · [Comparison plot](external.png) · [Replay sources](replay_sources.json)
