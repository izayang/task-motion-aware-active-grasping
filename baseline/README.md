# Baselines and controlled comparisons

The [full-system comparison](../results/strict_main_20261127/README.md) changes the perception and execution pipeline. The [view-policy comparison](view_comparison/README.md) keeps the task backend fixed. The latter better isolates what the camera policy contributes.

| Implementation | Input to view selection | Scope in this repository |
| --- | --- | --- |
| [ActiveGrasp](https://github.com/ethz-asl/active_grasp) | Target region and occlusion geometry | Upstream NBV, VGN and executor, scored offline for the requested part and direction |
| [GCNGrasp-VP](https://github.com/Instinct323/GCNGrasp-VP) | Visible points, object category and action verb | View module on three selected screwdriver layouts with two seeds and a shared grasp backend |
| [ActiveNGF](https://github.com/mahaoxiang822/ActiveNGF) | Disagreement between predicted grasp fields | Reference code for comparison design. No matched result is claimed here. |

![Upstream and development system comparison](breyer_vs_ours.png)

## Optional setup

After the [main installation](../docs/setup.md), run from the repository root. The two submodules below pin ActiveGrasp at `f48c5e7` and GCNGrasp-VP at `cda6a78`. The [ActiveNGF source](ActiveNGF/) is included separately.

```bash
git submodule update --init -- baseline/active_grasp baseline/GCNGrasp-VP
bash baseline/build_active_grasp.sh
bash baseline/build_gcngrasp_vp.sh
```

The builders use `.local/baseline/` for build products, environments and weights. In a dedicated Bash shell, launch the upstream ROS overlay separately from the project overlay. Both expose the package name `active_grasp`.

```bash
source tools/env.sh
source .local/baseline/active_grasp_ros/devel/setup.bash
export ROS_HOME="$PWD/.local/baseline/active_grasp_ros/ros"
export ROS_MASTER_URI=http://127.0.0.1:11642
roslaunch -p 11642 active_grasp env.launch sim:=true launch_rviz:=false
```

[Preflight and semantic alignment](observation_preflight.md) · [View-policy results](view_comparison/README.md) · [Source credits](../THIRD_PARTY.md)
