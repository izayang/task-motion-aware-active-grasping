#!/usr/bin/env bash
set -eo pipefail
root="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$root"
source tools/env.sh
run="$root/outputs/strict_main_20261127"
test -s "$run/preflight_release.json"
for stage in 1 2; do
    bash scripts/part_grasp/run.sh "$run/batch$stage" "$((11961 + stage))"
    OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 "$AG_ANALYSIS_PYTHON" -B tools/reporting/strict_metrics.py "$run/batch$stage"
    if [[ "$stage" = 1 ]]; then tag=batch1; else tag=final; fi
    OPENBLAS_NUM_THREADS=1 "$AG_ANALYSIS_PYTHON" -B tools/reporting/report_strict_main.py "$tag"
done
