#!/usr/bin/env bash
# Four pinned ROS simulations, followed by a five-way paired physics audit.
set -eo pipefail
cd "$(dirname "$0")/../.."
out="$(realpath "$1")"
unset ROS_DISTRO
source tools/env.sh
python scripts/part_grasp/formal_config_a.py register "$out"
uname -a > "$out/kernel.txt"
lscpu > "$out/cpu.txt"
nvidia-smi -q > "$out/gpu.txt"
for env_name in active-grasp-ros graspgen occlusion-demo; do
  if [[ -d "$AG_ENV_ROOT/$env_name/conda-meta" ]]; then
    env -u PYTHONPATH CONDA_NO_PLUGINS=true "$CONDA_EXE" list -p "$AG_ENV_ROOT/$env_name" --explicit > "$out/packages-$env_name.txt"
  else
    cp "$AG_ENV_ROOT/$env_name/pyvenv.cfg" "$out/venv-$env_name.txt"
  fi
  "$AG_ENV_ROOT/$env_name/bin/python" -I -m pip freeze > "$out/python-$env_name.txt"
done
mapfile -t masks < <(python -c 'import json,sys; print(*json.load(open(sys.argv[1]))["cpu_affinity"].values(),sep="\n")' "$out/experiment_group.json")
jobs=()
for i in 0 1 2 3; do
  shard="$out/shard-$((i+1))"
  taskset -c "${masks[i]}" bash scripts/part_grasp/run.sh "$shard" "$((11891+i))" > "$shard/launcher.log" 2>&1 &
  jobs+=("$!")
done
echo running > "$out/status.txt"
failed=0
for job in "${jobs[@]}"; do wait "$job" || failed=1; done
if (( failed )); then echo simulation_failed > "$out/status.txt"; exit 1; fi
echo analyzing > "$out/status.txt"
if python scripts/part_grasp/formal_config_a.py analyze "$out"; then
  echo complete > "$out/status.txt"
else
  echo analysis_failed > "$out/status.txt"
  exit 1
fi
