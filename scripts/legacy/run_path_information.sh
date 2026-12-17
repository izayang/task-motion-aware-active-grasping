#!/usr/bin/env bash
set -eo pipefail
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
source "$PROJECT_ROOT/runtime/baseline/env.sh"
export BASELINE_ROOT
export BASELINE_OUTPUT="$1"
export ROS_MASTER_URI="http://127.0.0.1:${2:-11427}"
export ROS_LOG_DIR="$BASELINE_OUTPUT/ros_logs"
mkdir -p "$ROS_LOG_DIR"
if [ -f "$BASELINE_OUTPUT/trial_records.json" ]; then
  echo 'Existing results; refuse overwrite.' >&2
  exit 2
fi
python - <<'PY'
import hashlib,json,os,pathlib
root=pathlib.Path(os.environ['BASELINE_ROOT']);out=pathlib.Path(os.environ['BASELINE_OUTPUT'])
protocol=json.loads((out/'protocol.json').read_text())
assert hashlib.sha256((out/'experiment_plan.json').read_bytes()).hexdigest()==protocol['plan_sha256']
for name,digest in protocol['source_sha256'].items():
    assert hashlib.sha256((root/name).read_bytes()).hexdigest()==digest,name
PY
roslaunch "$BASELINE_OUTPUT/environment.launch" sim:=true launch_rviz:=false > "$BASELINE_OUTPUT/server.log" 2>&1 &
LAUNCH_PID=$!
cleanup() {
  kill -INT "$LAUNCH_PID" 2>/dev/null || true
  wait "$LAUNCH_PID" || true
}
trap cleanup EXIT
python - <<'PY'
import os,json,pathlib,rospy
rospy.init_node('path_information_readiness',anonymous=True)
rospy.wait_for_service('/baseline/audit',timeout=90)
rospy.wait_for_service('/reset',timeout=90)
rospy.sleep(3)
out=pathlib.Path(os.environ['BASELINE_OUTPUT'])
(out/'effective_parameters.json').write_text(json.dumps({k:rospy.get_param('/'+k) for k in
    ['policy','vgn','nbv_grasp','bt_sim','grasp_controller']},indent=2))
PY
python "$PROJECT_ROOT/active_grasp_project/scripts/legacy/run_path_information.py" 2>&1 | tee "$BASELINE_OUTPUT/controller.log"
