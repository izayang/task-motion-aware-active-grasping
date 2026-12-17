# G4 and random reachable views

[Protocol](../random_nbv_plan.md) · [Registration](registration.json) · [Paired results](final_summary.json) · [Recovery record](recovery.json)

Both policies completed 39 of 60 tasks. They succeeded together 33 times, failed together 15 times and each won six pairs. The 95% layout-bootstrap interval for the success difference spans −11.7 to +11.7 percentage points. Equal observed totals leave substantial uncertainty.

![Comparison of task outcomes, time and camera motion](final.png)

| Measure over all attempts | G4 | Random-NBV | G4 minus random, 95% interval |
| --- | ---: | ---: | ---: |
| Clean successes | 15/60 | 13/60 | −5.0 to +11.7 percentage points |
| Mean camera path | 76.4 cm | 64.4 cm | +1.3 to +24.8 cm |
| Mean time | 22.31 s | 19.03 s | +1.74 to +4.89 s |

On the 33 shared successes, G4 traveled 4.7 cm farther on average and took 2.12 s longer. Planning every candidate consumes time even when only one view is executed. The [200-layout follow-up](../lazy_random_200/report.md) evaluates a lazy variant.

## Run continuity

The second process terminated during attempt five with exit code 143. Four completed attempts passed audit. The remaining 56, including the interrupted attempt, restarted in the original order with matching source hashes and seeds. Each scored layout, seed and method appears once.

[First seed](1_trials.json) · [Second seed](2_trials.json) · [Earlier contact audit](previous_audit.json)
