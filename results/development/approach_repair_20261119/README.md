# Approach and closure repairs

These 154 development attempts come from three separate paired studies. Each study has its own seed and controls. Keep the denominators separate.

## Study design

| Directory | Design | Attempts | Report |
|---|---|---:|---|
| `round1` | Recovery, Add approach score, Add full-arm score, Matched seed | 66 | [Trial report](round1/controlled_report.md), [Summary](round1/controlled_summary.json) |
| `round2` | Shared gripper score, Add table-aware proposals only, Second seed | 44 | [Trial report](round2/proposal_report.md), [Summary](round2/proposal_comparison.json) |
| `round3` | Both use proposals and path scoring, Vary table tolerance only | 44 | [Trial report](round3/combined_report.md), [Summary](round3/combined_summary.json) |

The final combination lifted 19 of 22 objects, passed 18 part checks and passed 17 after excluding clear pre-closure displacement. It took 20.81 s on average across all attempts. The matched table-score control completed 14 of 22 in 20.88 s.

Each round includes a compact record, stage and target-motion audits, a plan, evaluation settings and an archive of the registered source. The disturbance reviews distinguish contact success from displacement before closing. The export retains failures. Repeating the frame-level audit requires the original local recordings.
