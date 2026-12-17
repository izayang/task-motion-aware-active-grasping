# Installation and replay

The 3D viewer, saved scene checks and experiment archive can be inspected without a simulator. The full grasp pipeline targets Linux x86-64 with a GPU and a graphical session. Commands below assume a shell at the repository root.

## Check the saved data

The [contact viewer](../README.md#explore-the-contact-regions) has an embedded copy of the five active models. For a fast release check, run the following with Python 3.

```bash
python3 tools/check_release.py
```

With PyYAML installed, `python3 benchmarks/occlusion/prepare.py --suite multi400 --check-only` verifies the registered assets. To audit the two large result sets including compressed records, see the [publication verifier](../results/nightly2000_20261129/README.md#verify-both-publications).

## Prepare a simulation machine

The reference environment used an NVIDIA RTX 5080 with CUDA 12.8 PyTorch, Conda and Linux package locks. Use a compatible driver. Install a C/C++ toolchain, CMake, SWIG, pkg-config, FFmpeg and DejaVu Sans. On Ubuntu the corresponding packages are `build-essential cmake swig pkg-config ffmpeg fonts-dejavu-core`. Keep ROS dependencies in the project environments. Use Bash for the commands below.

1. **Fetch the two GraspGen weights.** The installer checks size and SHA-256 against the [asset manifest](../environment/release_assets.json) before installing. The upstream revision is `ec1ccbb5eec0680db669246ac312a3636f16ee43`. The small VGN model is already tracked.

   ```bash
   python3 tools/install_release_assets.py
   ```

   If the checkpoints are already on disk, use `python3 tools/install_release_assets.py --from-dir /path/to/downloaded-weights`. See the [third-party terms](../THIRD_PARTY.md).

2. **Create the environments and build the ROS workspace.**

   ```bash
   bash tools/setup_envs.sh
   ```

   The [environment manifests](../environment/) pin Python 3.12 for ROS and Python 3.10 for analysis. GraspGen runs in a separate virtual environment based on the ROS interpreter. Installation needs network access to the pinned package sources. The script creates `.local/envs/` and builds in `.local/ros_ws/`.

3. **Run the mug-handle demo.**

   ```bash
   bash scripts/part_grasp/demo_approach_repair.sh
   ```

   This registers one case, runs the simulator, analyzes the grasp, audits target motion and execution stages, and renders trial 1. The last line prints the output directory. For an explicit fresh directory and unused localhost ROS port, run `bash scripts/part_grasp/demo_approach_repair.sh "$PWD/outputs/my_demo" 11515`. The default port is 11636.

## Reuse an existing installation

To use a different environment parent, set `export AG_ENV_ROOT=/absolute/path/to/environment-parent` in the untracked file `cfg/local.sh`. Its children must be `active-grasp-ros/`, `occlusion-demo/` and `graspgen/`. Run `bash tools/build_ros.sh` after moving a workspace. Use `source tools/env.sh` in each Bash shell that calls the Python tools directly.

## Run the catalog and inspect failures

Choose a new output path for each run. The following registers the catalog with the [current preset](../cfg/contact_regions/approach_repair.json). The [occlusion benchmark](../benchmarks/occlusion/README.md) has separate commands for fixed scenes.

```bash
source tools/env.sh
run_dir="$PWD/outputs/catalog_01"
python scripts/part_grasp/prepare_approach_repair.py --output "$run_dir"
bash scripts/part_grasp/run.sh "$run_dir" 11636
env -u PYTHONPATH -u PYTHONHOME OPENBLAS_NUM_THREADS=1 "$AG_ANALYSIS_PYTHON" \
  scripts/part_grasp/analyze_graspgen.py "$run_dir"
python tools/diagnostics/audit_target_motion.py "$run_dir"
python tools/diagnostics/audit_execution_stages.py "$run_dir"
```

- If the plan cannot find a Panda planner configuration, check `AG_ENV_ROOT` and the ROS build before registration.
- If generated message imports fail, rebuild and source the workspace. The simulation tests require ROS messages, MoveIt, PyBullet, Open3D and mesh processing dependencies.
- If a trial fails, keep its plan and records. A blocked approach, an unstable lift and an incorrect contact are different outcomes. [The method guide](method.md) defines them.

The root ROS package contains the main system. Only the [external comparisons](../baseline/README.md) require optional baseline sources. Earlier scripts in [scripts/legacy](../scripts/legacy/) expect the original research workspace.
