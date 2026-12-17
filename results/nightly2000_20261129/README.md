# Audited part grasps on 400 matched scenes

[Interactive report](results/index.html) · [Per-trial measurements](results/cases.json) · [Summary](results/summary.json) · [Paired comparisons](results/paired.json) · [Configuration audit](configuration_audit.json)

Each run used the same 400 scene IDs, order, geometry, seeds and part annotations. A task succeeds when the robot stably lifts the object, both fingers meet the contact rule and the approach meets any direction requirement. Extra contact is tracked independently. Time is the sum of search and grasp time on each policy's own task successes, excluding resets.

| View policy | Backend | Task successes | Wilson 95% interval | Mean time | Pickups |
| --- | --- | ---: | ---: | ---: | ---: |
| VOI-TAMP v3.3 | `0084d3b` | 315/400 | 74.48–82.48% | 17.600 s | 317 |
| Focused contact | `0084d3b` | 323/400 | 76.60–84.31% | 17.884 s | 325 |
| Geometry | `0084d3b` | 325/400 | 77.13–84.77% | 18.497 s | 327 |
| Part region | `0084d3b` | 316/400 | 74.74–82.71% | 17.842 s | 323 |
| Ported VOI score | `3bc7cfc` | 314/400 | 74.21–82.24% | 19.850 s | 318 |

The first four arms vary view ranking on a shared controller. The last arm ports the value-of-information (VOI) score to the reference backend. Several control and execution decisions change with that backend. Among the 278 cases where both VOI implementations met the task, mean times were 17.213 and 19.483 s respectively. The two estimates answer a different question from the unconditional success counts.

## What the controller actually ran

The [audit](configuration_audit.json) checks registered and executed plans, records and [frozen code](configuration_sources/). The shared controller used `observation_protocol=voi_g4`, `voi_early_stop=true` and `approach_occluder_soft_rank=true`. These select the observation and recovery branch, permit an early readiness test, and rank approaches for clearance. The last setting is a soft preference. The reference controller omits all three fields and retains its own recovery behavior.

| Policy on the shared controller | Clearance deferrals | Recorded recoveries |
| --- | ---: | ---: |
| VOI | 58 | 58 |
| Focused | 60 | 60 |
| Geometry | 60 | 60 |
| Region | 64 | 64 |

All 242 deferrals returned to observation via `voi_early_defer_to_full_window`. Recovery waits until `max(frame + 2, 12)`, so frame 11 defers to frame 13. Enabling early stopping without the `voi_g4` protocol would take a different branch. None of these five groups used that combination.

## Reading the data

- [Scene order](case_order.json) and [plans](plans/) fix 80 scenes per object, 40 per requested part and 200 per obstacle count. This is one pass over development layouts.
- [Execution funnel](results/execution_funnel.json), [contacts](results/contacts.json), [failures](results/failures.json) and [strict audits](results/strict_audits.json) separate entry, motion, pickup and contact failures.
- [Metric acceptance](results/metric_acceptance.json), [validation](results/validation.json) and [coverage checks](results/coverage_errors.json) document the offline audit. The [reporting policy](reporting_policy_amendment_20261130.json) gives the endpoint revision.
- The [records](records/) contain full trial summaries. The large [view-decision file](results/view_decisions.json.download.json) is split into three ordered gzip parts. The verifier joins them in memory. Frame-level RGB-D and physics recordings remain outside Git.
- [VOI v3.3](../voi_v3_3_20261129/multi400/report.md) reported 326 pickups on its original run. The reproduction above recorded 317. Identical layout IDs cannot remove asynchronous planning and simulation variability.

## Verify both publications

Run from the repository root with a standard Python 3 installation. The verifier decompresses full records in memory.

```bash
python3 tools/reporting/verify_experiment_publication.py
```

It checks the 2,000 trials here and the [earlier 1,600](../github_views_new_backend400_20261126/archive/README.md), including source hashes, trial IDs, switches, success counts, timings, compressed parts and local links. The [original publication manifest](publication_manifest.json) still describes the exact original bytes. For the 87 files translated into English, [the language index](provenance/english_files.json) checks the English files and [the source archive](provenance/original_publication.zip) retains the originals for byte verification. The underlying recording archives are unchanged. Historical absolute paths identify the recording machine.

[All experiments](../README.md) · [Evaluation rules](../../docs/method.md)
