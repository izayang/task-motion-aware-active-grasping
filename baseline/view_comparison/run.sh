#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/../.."
source tools/env.sh
raw="$PWD/outputs/view_comparison_20261127/formal"
for stage in preflight external_dev 1 2 external; do
    run="$raw/$stage"
    if [[ ! -e "$run/protocol.json" ]]; then
        python benchmarks/occlusion/observation_comparison.py "$stage" "$run"
    fi
    if [[ ! -e "$run/strict_results.json" ]]; then
        bash scripts/part_grasp/run.sh "$run" 12440 > "$run/launch_console.log" 2>&1
        python tools/reporting/strict_metrics.py "$run" > "$run/physical_audit.log" 2>&1
    fi
    if [[ "$stage" == preflight || "$stage" == external_dev ]]; then
        python - "$run" <<'PY'
import json, sys
from pathlib import Path
run = Path(sys.argv[1])
for r in json.loads((run/'trial_records.json').read_text()):
    arm = r['ablation_arm']
    ds = r['path_decisions']
    if arm == 'stationary':
        assert not ds and r['official']['view_count'] >= 12
    else:
        assert ds and any(d['chosen'] is not None for d in ds), (arm, r['official'])
        for d in ds:
            if d['chosen'] is not None:
                assert not d['paths'][d['chosen']]['camera_safety']['blocked']
            if arm == 'gcn':
                assert d['field']['hotspot_points'] > 0 and d['field']['losses']
                assert d['view_objective']['config']['weight'] == 0
PY
    else
        python baseline/view_comparison/report.py "$stage"
    fi
done
