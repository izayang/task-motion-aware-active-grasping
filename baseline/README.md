# 用于课程汇报的外部抓取基线

本目录收录三套外部作者代码，按 Git 子模块固定版本。项目自己的抓取策略使用根目录的 ROS 包。编译产物、环境和下载的权重放在项目的 `.local/baseline/`。

- [ActiveGrasp](https://github.com/ethz-asl/active_grasp) · `f48c5e76f16951f92881fa23b4fa94867afaf664`
- [GCNGrasp-VP](https://github.com/Instinct323/GCNGrasp-VP) · `cda6a7849c4b2342e9651d299261061a59029bc2`
- [ActiveNGF](https://github.com/mahaoxiang822/ActiveNGF) · `2c64df657d50c4a68fe81dfe6ce2a32fb08b70bd`

## 汇报选哪几组

1. **Breyer 等，IROS 2022。已取得端到端对照数据。** 该方法根据遮挡几何选位，目标是抓起给定物体。项目严格实验中的 G1 走 Breyer 的 NBV、VGN 和执行路径。它运行时接收目标框，事后按同一部位与方向核验。和本组 G4 比较能回答在指定任务上两套系统各完成多少次。[原论文](https://arxiv.org/abs/2207.10543) · [本地运行分支](../runtime/efficiency/run_trials.py)
2. **Tong 等，GCNGrasp-VP，IROS 2026。已完成螺丝刀柄子集闭环对照。** 它用“物体类别＋功能动词”预测可供性，直接用该场选择视角，最贴近本组的指定部位目标。开发布局 203 的腕部可见点云已经过作者网络验证。九个开发布局的热点核验支持先实测螺丝刀柄与 screw，杯柄与 pour 另列遮挡挑战，勺柄与 scoop 保留为诊断。详见[开跑前预检](observation_preflight.md)。在完全相同的布局和种子上比较作者视角模块与本组 G4，共用抓取后端、可行机位、预算及停止条件。图例写“GCNGrasp-VP 视角模块＋共用后端”，注明其视角输入是预测场，本组视角输入含可见部位标签。两组的成功率都用该子集的全部尝试计算。[作者论文](https://arxiv.org/html/2606.19091v1) · [作者规划器](GCNGrasp-VP/gcngrasp/system/planner.py)
3. **Ma 等，ActiveNGF，NeurIPS 2024。第三个外部对手。** 它根据多视角下抓取场预测的不一致性选位，可检验通用可抓性信息与本组指定接触信息的差别。作者代码已固定到本目录。官方示例使用 GraspNet 场景序列，需要预训练 graspness 权重和 PointNet2 扩展，本版本扩展位于 `GraspNet/pointnet2/`。接入时先用开发场景验证腕部相机内外参、米制深度、随实际运动逐帧更新及候选机位排序，再用共享后端计分。额外记录实际规划耗时，以反映在线拟合成本。[作者论文](https://proceedings.neurips.cc/paper_files/paper/2024/file/4364fef031fdf7bfd9d1c9c56b287084-Paper-Conference.pdf) · [官方入口及权重下载](ActiveNGF/README.md) · [示例配置](ActiveNGF/configs/GraspNet/scene_0100.yaml)

六组观察协议、外部视角模块的评测口径、生成图表的程序及 G4/G2 正反例回放集中在[课堂比较材料](view_comparison/README.md)。

## 可直接用于 PPT 的配对结果

![Breyer 原版与本组 G4 的稳定抓起、指定任务及干净任务成功率](breyer_vs_ours.png)

两组均有 30 个布局 × 2 个种子。指定任务要求稳定抓起、双指接触受力满足指定部位、实际接近方向符合指令。干净成功再要求全程核验阶段无超过记录阈值的碰桌、碰遮挡物或非手指部件碰目标。两种方法的观察路程均计入全部尝试，G1 平均 0.530 m，G4 平均 0.681 m。这一批体现的优势集中在指定任务成功率。GCNGrasp-VP 视角模块已在螺丝刀柄的三个配对布局上完成 6 次测试，指定任务成功 5/6，G4 与 G2 均为 6/6。ActiveNGF 目前只固定了代码版本。后续新增的共用后端对照用独立图展示，每对方法采用相同试次和分母。[正式汇总](../results/strict_main_20261127/final_summary.json) · [逐次结果](../results/strict_main_20261127/final_trials.json)

在项目根目录运行 `python3 baseline/plot_external_comparison.py` 可从正式汇总重新生成图片，使用 Matplotlib 和 Noto Sans CJK 字体。

## 获取作者代码

首次克隆后，在仓库根目录初始化三个子模块。已有两个构建脚本使用[项目现有的隔离环境](../docs/setup.md)。

```bash
git submodule update --init -- baseline/active_grasp baseline/GCNGrasp-VP baseline/ActiveNGF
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
- GCNGrasp-VP 的 Python 源码编译和 CUDA 采样通过。在 RTX 2000 Ada 上加载原作者权重，对程序生成的点云及 8 个抓姿计算了 8 个抓姿分数和 256 个功能区域分数。螺丝刀柄的共用后端闭环评测已完成，详见[视角模块子集结果](view_comparison/external.png)。作者完整 RGB-D 演示单独保留。
