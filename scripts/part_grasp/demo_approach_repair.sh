#!/usr/bin/env bash
# Current tested configuration. Optional arguments: fresh output directory, ROS port.
set -eo pipefail
PART_REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source "$PART_REPO/tools/env.sh"
PART_OUTPUT="${1:-$PART_REPO/outputs/approach_repair_demo_$(date +%Y%m%d_%H%M%S)}"
PART_PORT="${2:-11636}"
cd "$PART_REPO"
env -u PYTHONPATH -u PYTHONHOME OPENBLAS_NUM_THREADS=1 "$AG_ANALYSIS_PYTHON" \
  scripts/part_grasp/prepare_approach_repair.py --output "$PART_OUTPUT" --demo
PART_OUTPUT="$(cd "$PART_OUTPUT" && pwd)"
bash scripts/part_grasp/run.sh "$PART_OUTPUT" "$PART_PORT"
env -u PYTHONPATH -u PYTHONHOME OPENBLAS_NUM_THREADS=1 "$AG_ANALYSIS_PYTHON" \
  scripts/part_grasp/analyze_graspgen.py "$PART_OUTPUT"
python tools/diagnostics/audit_target_motion.py "$PART_OUTPUT"
python tools/diagnostics/audit_execution_stages.py "$PART_OUTPUT"
env -u PYTHONHOME OPENBLAS_NUM_THREADS=1 PYTHONPATH="$PART_REPO/third_party/robot_helpers" \
  "$AG_ANALYSIS_PYTHON" tools/visualization/render_motion_review.py "$PART_OUTPUT" --trials 1
printf 'Results and video: %s\n' "$PART_OUTPUT"
