#!/usr/bin/env bash
# Replayable experiment entry point. Optional arguments: fresh output path, ROS port.
set -eo pipefail
PART_REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
PART_ROOT="$PART_REPO"
source "$PART_REPO/tools/env.sh"
PART_OUTPUT="${1:-$PART_ROOT/outputs/graspgen_demo_$(date +%Y%m%d_%H%M%S)}"
PART_PORT="${2:-11515}"
PART_PYTHON="$AG_ANALYSIS_PYTHON"
PART_CONFIG="$PART_REPO/cfg/contact_regions/graspgen_recommended.json"
cd "$PART_ROOT"
# Use the analysis environment without inheriting ROS Python 3.12 packages.
env -u PYTHONPATH -u PYTHONHOME OPENBLAS_NUM_THREADS=1 "$PART_PYTHON" - "$PART_CONFIG" "$PART_OUTPUT" <<'PY'
import json,pathlib,subprocess,sys
config=json.loads(pathlib.Path(sys.argv[1]).read_text())
demo=config['default_demo']
args=[sys.executable,'scripts/part_grasp/prepare_graspgen.py',
      '--output',str(pathlib.Path(sys.argv[2]).resolve()),'--methods',config['method'],
      '--objects',demo['object'],'--tasks',demo['task'],'--yaw',str(demo['yaw']),
      '--occlusion',*config['occlusion'],'--repeats','1','--seed',str(config['seed'])]
if config['finger_contact_guard']:args.append('--finger-contact-guard')
subprocess.run(args,check=True)
PY
PART_OUTPUT="$(cd "$PART_OUTPUT" && pwd)"
bash "$PART_REPO/scripts/part_grasp/run.sh" "$PART_OUTPUT" "$PART_PORT"
for PART_ANALYSIS in analyze_graspgen.py summarize_graspgen.py audit_failure_phases.py; do
  env -u PYTHONPATH -u PYTHONHOME OPENBLAS_NUM_THREADS=1 "$PART_PYTHON" "$PART_REPO/scripts/part_grasp/$PART_ANALYSIS" "$PART_OUTPUT"
done
env -u PYTHONHOME OPENBLAS_NUM_THREADS=1 PYTHONPATH="$PART_ROOT/third_party/robot_helpers" \
  "$PART_PYTHON" "$PART_REPO/scripts/part_grasp/render_graspgen.py" "$PART_OUTPUT" --trials 1
