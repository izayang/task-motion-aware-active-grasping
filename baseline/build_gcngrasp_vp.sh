#!/usr/bin/env bash
set -eo pipefail

repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
upstream="$repo/baseline/GCNGrasp-VP"
build_dir="$repo/.local/baseline"
venv="$build_dir/gcngrasp-venv"

unset ROS_DISTRO
source "$repo/tools/env.sh"
unset PYTHONPATH PYTHONHOME

# Reuse the project's PyTorch/CUDA binaries. Install baseline-specific
# dependencies in the virtual environment.
if [[ ! -x "$venv/bin/python" ]]; then
  python -m venv --system-site-packages "$venv"
fi
python="$venv/bin/python"
export PIP_CACHE_DIR="$repo/.local/cache/pip"
export PYTHONPYCACHEPREFIX="$build_dir/gcngrasp-pycache"

"$python" -m pip install \
  --find-links 'https://data.pyg.org/whl/torch-2.7.0+cu128.html' \
  'torch==2.7.1+cu128' 'torch-cluster==1.6.3+pt27cu128' \
  'numpy==1.26.4' 'opencv-python==4.11.0.86' \
  -r "$upstream/gcngrasp/requirements.txt"

cd "$upstream"
"$python" -m compileall -q gcngrasp demo.py demo_nbv.py main.py main_nbv.py
"$python" - <<'PY'
import torch
import torch_cluster
from gcngrasp.model.gcngrasp_v2 import GCNGraspV2

device = "cuda" if torch.cuda.is_available() else "cpu"
points = torch.rand(256, 3, device=device)
indices = torch_cluster.fps(points, ratio=0.125, random_start=False)
assert indices.numel() == 32
print(f"{GCNGraspV2.__name__}, torch {torch.__version__}, torch-cluster "
      f"{torch_cluster.__version__}: point sampling passed on {device}")
PY
