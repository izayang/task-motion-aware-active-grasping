# Experiment index

Pick a comparison by the question it answers. A layout can appear in multiple studies. Each row has its own controls, so adding the denominators would double count scenes.

| Question | Study | Unit of comparison |
| --- | --- | --- |
| Did both fingers hold the requested part? | [Audited evaluation](nightly2000_20261129/README.md) | Five configurations × 400 saved scenes |
| What did the default focused backend lift? | [Reference backend](github_views_new_backend400_20261126/README.md) | Four policies × 400 scenes, physical pickup |
| Does moving the camera help? | [View policies](../baseline/view_comparison/README.md) | Six policies × 30 layouts × two seeds |
| What if a reachable view is chosen at random? | [Equal budgets](../baseline/view_comparison/batch3/README.md) · [New layouts](../baseline/view_comparison/lazy_random_200/report.md) | 60 matched pairs, then 200 fresh pairs with lazy planning |
| How does the full system compare with upstream? | [Registered comparison](strict_main_20261127/README.md) | Five systems × 30 layouts × two seeds |
| What motivated the final approach check? | [Proposal pilot](proposal_pilot_20261127/README.md) | Seven variants × six layouts |
| How did VOI change between runs? | [v3.2](voi_v3_2_20261129/multi400/report.md) · [v3.3](voi_v3_3_20261129/multi400/report.md) | Separate runs with their own audit scopes |

## Reading a result

**Pickup** measures a sustained lift. **Task success** also checks the requested part and any direction constraint. **Clean success** further excludes the extra contacts defined by that experiment. Check each table's time denominator. Means over successful attempts can favor policies that fail on difficult scenes.

The [benchmark](../benchmarks/occlusion/README.md) documents the saved inputs. See [development experiments](development/README.md) for earlier task definitions and ablations. Original absolute paths and commit IDs in machine-readable logs identify their producing runs.

To validate the two largest publications, run `python3 tools/reporting/verify_experiment_publication.py` from the repository root. The [verification notes](nightly2000_20261129/README.md#verify-both-publications) explain the archive and hash checks.
