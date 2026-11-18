#!/usr/bin/env bash
# Linux x86_64; NVIDIA driver with CUDA 12.8 support; Conda and system compiler.
set -eo pipefail
AG_REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [ -f "$AG_REPO/cfg/local.sh" ]; then source "$AG_REPO/cfg/local.sh"; fi
AG_ENV_ROOT="${AG_ENV_ROOT:-$AG_REPO/.local/envs}"
AG_CONDA_BIN="${CONDA_EXE:-$(command -v conda || true)}"
AG_CONDA_BIN="${AG_CONDA_BIN:-$HOME/miniconda3/bin/conda}"
for AG_SPEC in 'active-grasp-ros ros' 'occlusion-demo analysis'; do
  read -r AG_NAME AG_LOCK <<< "$AG_SPEC"
  if [ ! -x "$AG_ENV_ROOT/$AG_NAME/bin/python" ]; then
    "$AG_CONDA_BIN" create -y -p "$AG_ENV_ROOT/$AG_NAME" --file "$AG_REPO/environment/$AG_LOCK-linux-64.explicit.txt"
    "$AG_ENV_ROOT/$AG_NAME/bin/python" -m pip install --no-deps -r "$AG_REPO/environment/$AG_LOCK-pip.txt"
  fi
done
if [ ! -x "$AG_ENV_ROOT/graspgen/bin/python" ]; then
  "$AG_ENV_ROOT/active-grasp-ros/bin/python" -m venv --system-site-packages "$AG_ENV_ROOT/graspgen"
  "$AG_ENV_ROOT/graspgen/bin/python" -m pip install --no-deps -r "$AG_REPO/environment/graspgen-pip.txt"
  "$AG_ENV_ROOT/graspgen/bin/python" -m pip install --no-deps "$AG_REPO/.local/wheels/spconv_cu126-2.3.8-cp312-cp312-manylinux_2_28_x86_64.whl"
fi
export AG_ENV_ROOT
bash "$AG_REPO/tools/build_ros.sh"
