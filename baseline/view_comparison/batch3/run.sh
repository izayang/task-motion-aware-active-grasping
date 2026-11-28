#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/../../.."
source tools/env.sh
raw="$PWD/outputs/random_nbv_20261128"
report="$PWD/baseline/view_comparison/batch3"
python "$report/audit.py" dev
for stage in 1 2; do
    run="$raw/$stage"
    if [[ "$stage" == 2 && -f "$report/recovery.json" ]]; then
        run="$raw/2_resume"
    fi
    if [[ ! -f "$run/strict_results.json" ]]; then
        (
            while true; do
                date -Is
                uptime
                nvidia-smi --query-compute-apps=pid,process_name,used_gpu_memory --format=csv
                sleep 30
            done
        ) > "$run/host_load.txt" 2>&1 &
        monitor=$!
        trap 'kill "$monitor" 2>/dev/null || true' EXIT
        bash scripts/part_grasp/run.sh "$run" 12442 > "$run/launch_console.log" 2>&1
        kill "$monitor" 2>/dev/null || true
        wait "$monitor" 2>/dev/null || true
        trap - EXIT
        python tools/reporting/strict_metrics.py "$run" > "$run/physical_audit.log" 2>&1
    fi
    python "$report/audit.py" "$stage"
    python "$report/report.py" "$stage"
done
