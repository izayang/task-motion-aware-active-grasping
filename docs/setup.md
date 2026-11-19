# 安装、运行与复现

当前代码为“任务主动观察＋保留不同方向候选”，同批开发测试 17/22 合格成功、平均 20.04 秒。使用原有运行命令即可，无需选择版本。

## 仓库包含什么

算法、运行记录器、仿真接口、机器人网格、物体原始／仿真网格与标注（当前活动物体为五种）、VGN 小权重，以及实际使用的 GraspGen、VGN、robot_helpers、TRAC-IK、Franka gripper 源码均随 Git 保存。GraspGen 的两个大权重不放入普通 Git，安装脚本从作者固定版本 `ec1ccbb5eec0680db669246ac312a3636f16ee43` 下载并校验。GPU 及其他依赖仅保存环境 txt 和安装命令；例如 spconv-cu126==2.3.8 由 pip 从官方包源安装，不需要 Release 安装包。许可见根目录 THIRD_PARTY.md 和各依赖目录。

活动演示入口不再依赖旧的 `active_grasp_original`、父目录 `runtime` 或 `reproduction`。历史顶层分析脚本保留作旧实验资料；当前支持入口是 `scripts/part_grasp/demo_approach_repair.sh` 和本页命令。

## 新电脑安装

本轮环境是 Linux x86_64、Conda、NVIDIA 驱动和 CUDA 12.8 版 PyTorch，显卡 RTX 5080。环境锁是该平台的已安装版本快照，不是跨平台配置。系统需有编译工具、CMake、SWIG、pkg-config、ffmpeg 和 Noto CJK 字体；大部分 ROS 依赖由 Conda 提供。Ubuntu 可安装 `build-essential cmake swig pkg-config ffmpeg fonts-noto-cjk`。先安装 Conda；不要手动向系统 Python 混装 ROS 依赖。

1. 克隆自己的私有仓库。保留 `third_party/`，无需克隆作者 ActiveGrasp 仓库。
2. 下载本项目实际使用的两个权重：

```bash
python3 tools/install_release_assets.py
```

默认通过作者公开下载地址安装，不需要 GitHub CLI 或账号凭据。固定来源、完整大小和 SHA-256 在 `environment/release_assets.json`；下载完成并校验通过后才安装。VGN 小权重已经在 Git 内。

也可按清单中的地址手动下载到同一目录，再运行 `python3 tools/install_release_assets.py --from-dir /path/to/downloaded-weights`。只有本私有仓库 Release 已上传对应镜像时，才使用可选的 `--source release`（需要已登录的 GitHub CLI）。软件依赖安装包无需下载为 Release 附件。

3. 创建隔离环境并编译本仓库的 ROS 工作区：

```bash
bash tools/setup_envs.sh
```

默认环境位置为 `.local/envs/`。ROS/Python 3.12、分析/Python 3.10 为独立 Conda 环境；GraspGen 是以 ROS 环境 Python 创建的隔离 venv，沿用本次实际验证方式。环境文件在 `environment/`，原始 Conda 包 URL 与 pip 版本均保留。安装需要网络；显卡驱动、操作系统及上游包可用性仍是外部条件。本次验证使用已有环境重新编译，不声称已在另一台全新电脑完成全量下载安装。

若要复用已有环境，创建不进入 Git 的 `cfg/local.sh`：

```bash
export AG_ENV_ROOT=/absolute/path/to/environment-parent
```

其下应有 `active-grasp-ros/`、`occlusion-demo/`、`graspgen/`。然后执行 `bash tools/build_ros.sh`。此脚本仅在本仓库 `.local/ros_ws/` 编译，不改动官方或旧工作区。

## 运行推荐演示

```bash
bash scripts/part_grasp/demo_approach_repair.sh
```

默认是一轮指定杯柄、外部遮挡、方向不限的闭环。输出到本仓库新的 `outputs/approach_repair_demo_时间戳/`，包括实际深度输入、接触／运动日志、成功核验和 MP4。不要用旧输出目录重跑。

可指定新输出目录和空闲 ROS 端口：

```bash
bash scripts/part_grasp/demo_approach_repair.sh "$PWD/outputs/my_demo" 11515
```

权重先加载暖机，之后才开始任务计时。`12` 是连续融合帧的候选稳定窗口，不是要求访问十二个观察角度。

## 运行完整 22 个条件

```bash
source tools/env.sh
python scripts/part_grasp/prepare_approach_repair.py --output "$PWD/outputs/grasping_22"
bash scripts/part_grasp/run.sh "$PWD/outputs/grasping_22" 11636
env -u PYTHONPATH -u PYTHONHOME OPENBLAS_NUM_THREADS=1 "$AG_ANALYSIS_PYTHON" \
  scripts/part_grasp/analyze_graspgen.py "$PWD/outputs/grasping_22"
python tools/diagnostics/audit_target_motion.py "$PWD/outputs/grasping_22"
python tools/diagnostics/audit_execution_stages.py "$PWD/outputs/grasping_22"
```

配置位于 `cfg/contact_regions/approach_repair.json`，已开启方向候选保留和接触方向／深度修正。上述 22 条件是已有烟雾测试场景，不等同于本次 100 个分级遮挡场景，不能期待复现相同成功计数。新建输出目录即可运行；异步观测与规划会有波动。位移审查标记提示检查过程，不会仅因碰到遮挡物就判失败。

## 看模型与视频

```bash
python3 -m http.server 8766 --directory data/contact_regions/review
# 浏览器打开 http://127.0.0.1:8766/index.html
```

新录像和播放器位于本次输出目录的 `videos/`，只保存在本机，不提交到 Git。

## 结果口径

成功核验要求稳定抬升与真实双指允许部位接触，不用网络高分代替成功；未知接触归属不算成功。当前暂不把环境地图放入抓取规划，物理碰撞保留，存在执行中碰到遮挡物的成功例，所以不能称为无碰撞任务成功率。任务条件和碰撞开关已写入每次注册计划。
