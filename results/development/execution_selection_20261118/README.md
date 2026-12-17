# Choosing a feasible execution candidate

The three policies share observations, scoring and physical execution. Recovery adds diverse stable alternatives and memory of recent failures. The timing variant compares the cost of feasible plans within a budget. The 54 trials exclude the spatula and hammer.

## Policy comparison

|Method|Only policy change|Requested part success|Mean over all attempts|Median|30 s to success|
|---|---|---:|---:|---:|---:|
|Development baseline|First feasible plan|13/18|31.11 s|24.44 s|9/18|
|Recovery|Stable alternatives, Diversity ranking, Short-term failure memory|13/18|39.95 s|20.58 s|11/18|
|Time-based choice|After a feasible plan, Bounded timing comparison|13/18|36.01 s|23.56 s|9/18|

## Breakdown by object

|Object|Attempts per method|Baseline success|Recovery success|Timing success|
|---|---:|---:|---:|---:|
|Mug|6|5|5|5|
|Screwdriver|4|2|3|2|
|Wooden spoon|4|3|2|3|
|Bottle|4|3|3|3|

All three policies passed 13 of 18 tasks. A few long failures substantially increased mean time, so the recovery and timing variants remained experimental.

[All 54 attempts](detailed_results.md) · [Separate eight-trial marker study](marker_active_vision.md)
