# ActiveGrasp results across 80 distinct layouts

The first 30 layouts informed the v3.2 changes. Pairs 31–80 provide the held-out comparison of the frozen v3.2 policy with a contemporaneous random baseline. The cohorts used different VOI revisions, so each has its own paired estimate.

## Dev-Iter1 · pairs 1–30

Revision `85fa80b` ran 90 trials over 30 layouts. [Full cohort report](../voi_v3_formal_30/report.md)

| Arm | Strict task success | Clean task success | Mean task time (s) | Median task time (s) |
|---|---:|---:|---:|---:|
| voi_g4_full | 23/30 | 9/30 | 22.19 | 17.57 |
| voi_g4 | 19/30 | 12/30 | 23.42 | 19.94 |
| random_nbv | 21/30 | 13/30 | 20.35 | 18.95 |

Full VOI minus random NBV strict success was +6.7 percentage points (paired 95% CI -10.0 to +26.7).

## Untouched-HeldOut-50 · pairs 31–80

Revision `19ce90a` ran 100 trials over 50 layouts. [Full cohort report](report.md)

| Arm | Strict task success | Clean task success | Mean task time (s) | Median task time (s) |
|---|---:|---:|---:|---:|
| voi_g4_full | 37/50 | 12/50 | 18.72 | 16.44 |
| random_nbv | 35/50 | 12/50 | 18.85 | 17.88 |

Full VOI minus random NBV strict success was +4.0 percentage points (paired 95% CI -10.0 to +18.0).
