#!/usr/bin/env bash
set -eo pipefail
CONTACT_REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source "$CONTACT_REPO/tools/env.sh"
export BASELINE_ROOT BASELINE_OUTPUT="$1"
export ROS_MASTER_URI="http://127.0.0.1:${2:-11461}"
export ROS_LOG_DIR="$BASELINE_OUTPUT/ros_logs"
mkdir -p "$ROS_LOG_DIR"
test ! -f "$BASELINE_OUTPUT/trial_records.json"
python - <<'PY'
import hashlib,json,os,pathlib
root=pathlib.Path(os.environ['BASELINE_ROOT']);out=pathlib.Path(os.environ['BASELINE_OUTPUT'])
p=json.loads((out/'protocol.json').read_text())
assert hashlib.sha256((out/'experiment_plan.json').read_bytes()).hexdigest()==p['plan_sha256']
for name,digest in p['source_sha256'].items():
 assert hashlib.sha256((root/name).read_bytes()).hexdigest()==digest,name
PY
roslaunch "$BASELINE_OUTPUT/environment.launch" sim:=true launch_rviz:=false > "$BASELINE_OUTPUT/server.log" 2>&1 &
CONTACT_LAUNCH_PID=$!
cleanup() { kill -INT "$CONTACT_LAUNCH_PID" 2>/dev/null || true; wait "$CONTACT_LAUNCH_PID" || true; }
trap cleanup EXIT
python - <<'PY'
import os,json,pathlib,rospy,torch
rospy.init_node('contact_asset_readiness',anonymous=True)
rospy.wait_for_service('/baseline/audit',timeout=90);rospy.wait_for_service('/reset',timeout=90)
rospy.sleep(3)
out=pathlib.Path(os.environ['BASELINE_OUTPUT'])
(out/'effective_parameters.json').write_text(json.dumps({k:rospy.get_param('/'+k) for k in ['policy','vgn','nbv_grasp','bt_sim','grasp_controller']},indent=2))
(out/'compute.json').write_text(json.dumps(dict(torch=torch.__version__,cuda_available=torch.cuda.is_available()),indent=2))
PY
python "$CONTACT_REPO/scripts/contact_smoke/run_trials.py" 2>&1 | tee "$BASELINE_OUTPUT/controller.log"
