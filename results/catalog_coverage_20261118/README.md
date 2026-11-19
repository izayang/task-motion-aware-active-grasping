# Six-object catalog coverage, 2026-11-18

Development commit: `e1bd94aa1b09baca5f74eccd63a4cbaf76058fe6` (`speedup`). No online algorithm source changed during this experiment. This compares two development scoring modes on the same accelerated backend; neither row is original ActiveGrasp.

Read `catalog_report.md` for all fifteen tasks, paired outcomes, timings, failures and interpretation. `records_compact.json` retains the 119 normally completed records. The remaining registered attempt (26) was interrupted by a camera-action timeout and is retained in `suite_status.json` and the report. It was not rerun or removed from the scheduled success denominator. Timing and complete-pair statistics explicitly exclude its unavailable measurements.

`catalog_failure_diagnosis.json` contains the contact-mapping distance audit and candidate-to-stability intervals. Cup outer-wall outcomes are automatic metric outcomes: contacts near the rim can be almost equidistant from inner and outer labels, including in passing trials. They are not reliable proof of exclusive outer-wall contact. All original frozen labels remain unchanged.

Raw observations, physics states, block logs and the registered source archive remain under `outputs/catalog_coverage_20261118/`. Ten wall-time-aligned example videos are under `outputs/catalog_coverage_20261118/combined/videos/`; `videos_manifest.json` gives their hashes and trial IDs. All videos were fully decoded as a verification step. They are explanatory examples, not the aggregate evidence.

## Run a new full batch

Use a new output directory. The following runs the same task coverage and two scoring modes; environment and model setup are the repository's existing setup.

```bash
source tools/env.sh
python scripts/part_grasp/prepare_catalog.py --output outputs/catalog_reproduction --repeats 2 --seed 2026111819
bash scripts/part_grasp/run.sh outputs/catalog_reproduction 11649
"$AG_ANALYSIS_PYTHON" scripts/part_grasp/analyze_graspgen.py outputs/catalog_reproduction
"$AG_ANALYSIS_PYTHON" scripts/part_grasp/audit_failure_phases.py outputs/catalog_reproduction
"$AG_ANALYSIS_PYTHON" scripts/part_grasp/summarize_catalog.py outputs/catalog_reproduction
```

The final command requires a complete batch and fails on an incomplete one. Do not silently remove interrupted attempts. The `continue_catalog.py` and `analyze_catalog_suite.py` scripts document this particular run's interruption recovery and block aggregation; they are tied to its recorded schedule, not generic retry commands. Source hashes in `protocol.json` preserve the original pre-run registration; `analysis_source_sha256.json` records the added analysis scripts.

Inputs are visible depth/part labels with past observations retained, not complete model geometry. Simulator-provided visible labels assume the segmentation/alignment problem is solved for this experiment. The scene screen is adjusted before registration only to avoid initial mesh intersection; that geometry is never supplied as a hidden online map. The 0.25 motion-cost weight, stopping rule, grasp backend, execution settings and evaluation thresholds are shared by both methods.

Wall times include system scheduling and recorded compute pauses; these are not isolated hardware microbenchmarks. Two fixed orientations and two repeats per orientation are a capability screen, not a claim of broad scene or object generalization.
