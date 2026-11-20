# ActiveGrasp 和 GCNGrasp-VP 基线

两套作者代码通过 Git 子模块固定到下列提交。项目自己的抓取策略继续使用根目录的 ROS 包。编译产物、环境和模型权重放在项目的 `.local/baseline/`。

- [ActiveGrasp](https://github.com/ethz-asl/active_grasp) · `f48c5e76f16951f92881fa23b4fa94867afaf664`
- [GCNGrasp-VP](https://github.com/Instinct323/GCNGrasp-VP) · `cda6a7849c4b2342e9651d299261061a59029bc2`

首次克隆后，在仓库根目录初始化两个子模块。两个构建脚本使用[项目现有的隔离环境](../docs/setup.md)。

```bash
git submodule update --init -- baseline/active_grasp baseline/GCNGrasp-VP
bash baseline/build_active_grasp.sh
bash baseline/build_gcngrasp_vp.sh
```

## ActiveGrasp 仿真

构建使用独立的 Catkin 工作区 `.local/baseline/active_grasp_ros/`，复用项目的 VGN、TRAC-IK、robot_helpers 和 Franka ROS 消息依赖。

从[作者的资产链接](https://drive.google.com/file/d/1xJF9Cd82ybCH3nCdXtQRktTr4swDcNFD/view)下载 `assets_v1.zip`，解压得到 `baseline/active_grasp/assets/`。本机验证使用的压缩包 SHA-256 为 `4f074a5f7a7aa7b066d03aca0b48d62db16787a829b0ec2d39fe791c2ee65d80`。

在两个终端均从项目根目录切到原版工作区环境。

```bash
source tools/env.sh
unset CMAKE_PREFIX_PATH ROS_PACKAGE_PATH PYTHONPATH ROS_DISTRO
source .local/baseline/active_grasp_ros/devel/setup.bash
export ROS_HOME="$PWD/.local/baseline/active_grasp_ros/ros"
export ROS_MASTER_URI=http://127.0.0.1:11642
```

第一个终端启动仿真。

```bash
roslaunch -p 11642 active_grasp env.launch sim:=true launch_rviz:=false
```

第二个终端运行原版 NBV。

```bash
python baseline/active_grasp/scripts/run.py nbv --runs 1 --seed 1 \
  --logdir "$PWD/.local/baseline/active_grasp_smoke"
```

## GCNGrasp-VP 模型构建

构建脚本在 `.local/baseline/gcngrasp-venv/` 安装核心依赖，复用项目的 Python 3.12、PyTorch 2.7.1 和 CUDA 12.8。脚本检查 Python 源码及 PyG 的原生采样扩展。作者完整 RGB-D demo 的 Grounded SAM2 等依赖另见[上游说明](https://github.com/Instinct323/GCNGrasp-VP#-environment-setup)。

预训练权重来自[作者权重仓库的固定版本](https://huggingface.co/TongZJ/GCNGrasp-v2/tree/3fefe9a977a3b566c086a3f75fbea406f0eedaee)。本机缓存目录是 `.local/baseline/models/gcngrasp-v2/`，包含模型和训练配置、`hparams.yaml` 及 `checkpoints/best.ckpt`。该权重的 SHA-256 为 `9bbb1773e1419346278c3b08e4d52f0d4b65299d1ef6f72917bba915774e4503`。

## 本机验证

- ActiveGrasp 的 Catkin 构建通过。作者的仿真资产和 `nbv` 策略以种子 1 运行一次，结果为 `succeeded`。
- GCNGrasp-VP 的 Python 源码编译和 CUDA 采样通过。在 RTX 2000 Ada 上加载原作者权重，对程序生成的点云及 8 个抓姿计算了 8 个抓姿分数和 256 个功能区域分数。完整 RGB-D 演示和共同场景评测待验证。
