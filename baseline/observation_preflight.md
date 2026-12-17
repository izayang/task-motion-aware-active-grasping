# Observation preflight

The preflight joins [recorded outcomes](../results/strict_main_20261127/final_trials.json) by layout, seed and method. A move counts when an observation trajectory enters execution, even if it stops early. An IK check alone contributes no move. Frame counts include exposures in transit.

| Policy | 1 move | 2 | 3 | 4 | 5 | 6 | 7 | 8 | Mean |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| G4 contact | 23 | 28 | 4 | 1 | 3 | 1 | 0 | 0 | 1.93 |
| G2 geometry | 24 | 25 | 6 | 2 | 0 | 2 | 0 | 1 | 2.00 |

Both medians and 75th percentiles were two. Some successful runs used more than three moves, so the comparison retained eight decisions, 80 frames and 180 seconds of search. Truncating logs would miss changes to the stopping policy.

## Aligning external task semantics

The GCNGrasp-VP development check compares the share of high-response points on the handle against the handle fraction among visible points. It uses nine development layouts.

| Object and verb | Initial hotspot / visible share | Later hotspot / visible share |
| --- | ---: | ---: |
| Screwdriver, screw | 94.3% / 73.0% | 80.7% / 74.9% |
| Mug, pour | 0.0% / 0.5% | 24.3% / 16.1% |
| Spoon, scoop | 36.7% / 55.5% | 32.1% / 41.7% |

The screwdriver was selected before the closed-loop comparison. The mug tests severe initial occlusion. The spoon exposes ambiguous verb-to-part alignment. The selected subset cannot estimate performance across all objects.

[Measurements](observation_preflight.json) · [Live check](observation_preflight_live.json) · [Schedule](observation_schedule.json)
