#!/usr/bin/env bash
# Source this file. cfg/local.sh may point to already installed environments.
AG_REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [ -f "$AG_REPO/cfg/local.sh" ]; then source "$AG_REPO/cfg/local.sh"; fi
export AG_ENV_ROOT="${AG_ENV_ROOT:-$AG_REPO/.local/envs}"
AG_CONDA_BIN="${CONDA_EXE:-$(command -v conda || true)}"
AG_CONDA_BIN="${AG_CONDA_BIN:-$HOME/miniconda3/bin/conda}"
source "$(dirname "$(dirname "$AG_CONDA_BIN")")/etc/profile.d/conda.sh"
conda activate "$AG_ENV_ROOT/active-grasp-ros"
export AG_ANALYSIS_PYTHON="$AG_ENV_ROOT/occlusion-demo/bin/python"
export GRASPGEN_PYTHON="$AG_ENV_ROOT/graspgen/bin/python"
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
export OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=4
export ROS_HOME="$AG_REPO/.local/ros" ROS_IP=127.0.0.1
export BASELINE_ROOT="$AG_REPO"
if [ -f "$AG_REPO/.local/ros_ws/devel/setup.bash" ]; then
  source "$AG_REPO/.local/ros_ws/devel/setup.bash"
fi
# Prefer checkout sources, while allowing generated ROS messages on the package path.
export PYTHONPATH="$AG_REPO/src${PYTHONPATH:+:$PYTHONPATH}"
