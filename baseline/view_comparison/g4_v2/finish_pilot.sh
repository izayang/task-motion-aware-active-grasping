#!/usr/bin/env bash
# Continue the registered 240-run pilot after the first block reaches its final shutdown.
set -eo pipefail
cd "$(dirname "$0")/../../.."
source tools/env.sh
base="$PWD/outputs/g4_v2_20261128"
report="$PWD/baseline/view_comparison/g4_v2"
runs=()
for stage in short60_balanced short60_remainder short120_seed2; do
    run="$base/$stage"
    if [[ "$stage" == short60_balanced ]]; then
        while [[ ! -f "$run/server.log" ]] || ! rg -q 'done .*shutting down|done\s*$|shutting down processing monitor complete' "$run/server.log"; do
            sleep 10
        done
    elif [[ ! -s "$run/completed_trials.txt" ]]; then
        bash scripts/part_grasp/run.sh "$run" 12453 > "$run/launch_console.log" 2>&1
    fi
    python - "$run" <<'PY'
import json,sys
from pathlib import Path
p=Path(sys.argv[1])
assert len(json.loads((p/'experiment_plan.json').read_text())['trials'])==len(json.loads((p/'trial_records.json').read_text()))
PY
    if [[ ! -s "$run/strict_results.json" ]]; then
        python tools/reporting/strict_metrics.py "$run" > "$run/physical_audit.log"
    fi
    runs+=("$run")
    python "$report/summarize.py" "${runs[@]}" > "$base/$stage.paired.json"
done
cp "$base/short120_seed2.paired.json" "$report/pilot_summary.json"
