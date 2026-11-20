#!/usr/bin/env bash
set -eo pipefail

repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
unset ROS_DISTRO
source "$repo/tools/env.sh"

unset CMAKE_PREFIX_PATH ROS_PACKAGE_PATH PYTHONPATH ROS_DISTRO
source "$CONDA_PREFIX/setup.bash"

workspace="$repo/.local/baseline/active_grasp_ros"
export ROS_HOME="$workspace/ros"
mkdir -p "$workspace/src" "$ROS_HOME"
ln -sfn "$repo/baseline/active_grasp" "$workspace/src/active_grasp"
for dependency in robot_helpers vgn trac_ik franka_gripper; do
  ln -sfn "$repo/third_party/$dependency" "$workspace/src/$dependency"
done

cd "$workspace"
catkin config --extend "$CONDA_PREFIX" --cmake-args \
  -DCMAKE_POLICY_VERSION_MINIMUM=3.5 -DCMAKE_BUILD_TYPE=Release \
  -DFRANKA_GRIPPER_MESSAGES_ONLY=ON
catkin build active_grasp trac_ik_python franka_gripper --no-status --summarize -j 4
