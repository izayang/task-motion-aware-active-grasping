# 上一版：相对 GitHub speedup 的执行修复整理

当前代码已更新为[方向候选版本](contact_alternatives_20261119.md)。以下是上一提交 `334d1b9` 的历史记录。

比较起点：`e1bd94aa1b09baca5f74eccd63a4cbaf76058fe6`（`speedup`）。继续使用 `codex/task-motion-active-view` 分支和现有开发仓库；官方 `active_grasp_original` 未改动。

本次提交包含当前执行修复、标注资产、实验注册/分析工具、精简结果及必要的历史负结果。**不提交新演示视频**；视频、完整 RGB-D/物理回放、Conda 环境和安装包留在本机。之前已提交的历史媒体不在这次整理中删除。

## 主要文件与作用

| 变化 | 文件入口 | 作用 |
|---|---|---|
| 静止初始化 | `scripts/part_grasp/scene_initialization.py`、`record_adapter.py` | 等全部场景物体持续静止后再开始观测与计时；避免遗留机械臂电机目标，重新取得共享目标框。 |
| 已知桌面 | `src/active_grasp/known_environment.py`、`cfg/contact_regions/known_table.json` | 明确提供 z=0.2 m 的水平桌面，代替不稳定的深度桌面估计；不把未观测空间标为空。 |
| 接近与路径评分 | `observed_sweep_cost.py`、`observed_motion_selection.py`、`part_controller.py` | 用累积的已观测点云，对张开夹爪扫过空间与少量整臂轨迹状态给软代价。 |
| 贴桌候选与排序 | `table_candidates.py`、`support_grasp_cost.py`、`graspgen_policy.py`、`scripts/part_grasp/graspgen_worker.py` | 只从已见部位生成贴桌替代候选，仍由同一判别器评分；可选连续桌面软扣分。 |
| 执行可追溯性 | `src/active_grasp/author_execution.py`、`tools/diagnostics/audit_*` | 分开记录预抓取、接近、闭合、抬升命令与实际接触，区分未闭合、空夹、碰撞和提前推移。 |
| 当前运行入口 | `cfg/contact_regions/approach_repair.json`、`prepare_approach_repair.py`、`demo_approach_repair.sh` | 无需本机历史 outputs，即可注册当前配置的 22 条件或单次演示。 |
| 受控实验入口 | `prepare_observed_motion.py`、`prepare_table_candidates.py`、`prepare_combined_repair.py` | 保留三轮独立开关、网络种子、场景与源文件哈希，能重新做同设计对照。 |
| 部位核验 | `contact_success.py`、`frozen_annotations.py`、`cfg/contact_regions/evaluation.json` | 使用已经约定的手指尺度、主要接触力判据；旧批次按冻结标注核验，不用当前标注悄悄改写历史。 |
| 物体与标注 | `data/contact_regions/`、`scripts/annotate_contact_models.py` | 活动物体改为杯子、螺丝刀、木勺、瓶子、记号笔；木勺仅分勺头/勺柄；保留记号笔来源、原网格、标注与仿真网格。 |
| 结果归档 | `results/approach_repair_20261119/`、`tools/export_approach_repair_release.py` | 保存 154 次精简逐次结果、阶段/位移核查、原注册计划与源代码快照；没有视频。 |
| 文档和检查 | `README.md`、`docs/`、`test/`、`tests/` | 明确当前推荐版本、历史结果适用范围、启动方法及针对性检查。 |

表中的模块文件除注明外位于 `src/active_grasp/`，实验脚本位于 `scripts/part_grasp/`。完整逐文件清单见 [version_changed_files_20261119.txt](version_changed_files_20261119.txt)。

## 当前推荐配置与效果

配置文件的 `runtime_overrides` 实际参与注册，并非只写在说明里：夹爪软代价 0.2、整臂路径排序开启、贴桌候选开启、连续桌面软扣分开启。原观察动作代价 0.25、桌面代价权重 10、质量阈值 0.8、12 帧稳定历史等由原方法入口继承。

最后同批 44 次对照：原桌面评分组 **14/22 合格，20.88 s**；当前组合组 **17/22 合格，20.81 s**。当前组实际抓起 19 次，18 次部位通过，其中 1 次提前推移杯子，最终按用户要求扣除。它不是已经稳定达到 90% 的版本。完整原因与负结果见 [排查报告](approach_closure_diagnosis_20261119.md)。

历史 15/16、20.61 s 仅针对较窄的杯子/螺丝刀条件，不能直接与当前五类物体的结果比较。中间尝试的保守碰撞修复和执行策略保留为历史诊断，已经回退的在线逻辑不会因文档归档而重新启用。新增贴桌候选单独加入曾退步，整臂评分单独的总体增益也未得到证明。

## 运行这一版

环境、权重和 ROS 构建继续使用 [setup.md](setup.md)，没有新的训练权重或依赖安装包。

单次当前配置验证（视频只生成在本机 `outputs/`）：

```bash
bash scripts/part_grasp/demo_approach_repair.sh
```

注册并运行完整 22 条件，目录必须尚不存在：

```bash
source tools/env.sh
python scripts/part_grasp/prepare_approach_repair.py --output "$PWD/outputs/approach_repair_22"
bash scripts/part_grasp/run.sh "$PWD/outputs/approach_repair_22" 11636
env -u PYTHONPATH -u PYTHONHOME OPENBLAS_NUM_THREADS=1 "$AG_ANALYSIS_PYTHON" \
  scripts/part_grasp/analyze_graspgen.py "$PWD/outputs/approach_repair_22"
python tools/diagnostics/audit_target_motion.py "$PWD/outputs/approach_repair_22"
python tools/diagnostics/audit_execution_stages.py "$PWD/outputs/approach_repair_22"
```

位移检查的 `review_required` 只提示复核，不能自动当作碰撞失败；也不能将没有触发提示等同于严格零位移。完整几何与真值接触只用于离线核验，在线仍只收到实际可见标签与历史观测。

## 提交前验证

- 新入口真实运行一次：杯柄稳定抓起、部位通过，20.42 s；闭合前最大平移约 0.02 mm、转动约 0.03°。它是启动核验，**没有计入 154 次方法对照**。
- 22 条件注册后逐项比对：除试验编号及输出路径外，与已测的 `combined_surface_preference` 组参数一致。
- 执行接口、已知桌面、夹爪几何、桌面投影/软代价、部位判据与冻结标注检查通过。
- 当前脚本通过语法/差异检查。正式试验的代码快照继续归档；ROS 异步观测和规划本身存在波动，不承诺每次复跑逐条相同。

本次不声称完成另一台电脑上的全新环境安装验证。原始注册计划里保留的本机绝对路径用于追溯；新机器应运行上述注册入口生成自己的路径。
