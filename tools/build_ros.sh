#!/usr/bin/env bash
set -eo pipefail
AG_REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$AG_REPO/tools/env.sh"
# Build against the environment itself, never an old author's workspace.
unset CMAKE_PREFIX_PATH ROS_PACKAGE_PATH PYTHONPATH
source "$CONDA_PREFIX/setup.bash"
AG_WS="$AG_REPO/.local/ros_ws"
mkdir -p "$AG_WS/src"
ln -sfn "$AG_REPO" "$AG_WS/src/active_grasp"
for AG_DEP in robot_helpers vgn franka_gripper; do
  ln -sfn "$AG_REPO/third_party/$AG_DEP" "$AG_WS/src/$AG_DEP"
done
ln -sfn "$AG_REPO/third_party/trac_ik" "$AG_WS/src/trac_ik"
cd "$AG_WS"
catkin config --extend "$CONDA_PREFIX" --cmake-args \
  -DCMAKE_POLICY_VERSION_MINIMUM=3.5 -DCMAKE_BUILD_TYPE=Release \
  -DFRANKA_GRIPPER_MESSAGES_ONLY=ON
catkin build active_grasp trac_ik_python franka_gripper --no-status --summarize -j 4
