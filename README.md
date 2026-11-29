# Task- and Motion-Aware Active Grasping under Occlusion

ME4670J 机器人课程项目研究遮挡条件下的指定部位抓取。在 PyBullet 仿真中，Franka Emika Panda 通过腕部 RGB-D 相机连续观察桌面，由 ROS 与 MoveIt 规划观察和抓取动作。当目标部位被 2–3 个障碍物遮挡时，机器人需要决定往哪里看、何时已有足够证据执行，以及整条手臂能否在接近和抬升时避开障碍。

在固定的 400 个多障碍场景中，ActiveGrasp v3.3（VOI-TAMP）物理抓起 **326/400（81.50%）**，居全部七种对比方法首位；其中 **322/400（80.5%）** 满足指定部位要求，**142/400（35.5%）** 同时做到全程无额外接触。相对共享抓取后端的 Random-NBV，物理抓起（+5.25 个百分点，配对 95% CI [+1.00, +9.50]）、严格部位成功（+4.50 个百分点，[+0.25, +8.75]）和干净成功（+5.25 个百分点，[+1.75, +8.75]）均取得统计显著提升；相对 2026-11-27 Focused 基线（321/400），不仅总抓起数更高，且在双方共同抓起的 290 个场景中平均快 **0.55 s**（[−0.96, −0.15]）。[完整实验报告](results/voi_v3_3_20261129/multi400/report.md)

项目延续 Breyer 等人的持续观测、TSDF 融合与抓取执行闭环，使用上游预训练权重。上游代码、许可证和第三方资产来源分别见 [ActiveGrasp（Breyer et al., IROS 2022）](https://github.com/ethz-asl/active_grasp)、[LICENSE](LICENSE) 和 [THIRD_PARTY.md](THIRD_PARTY.md)。

## 任务、在线观测与离线判据

五种仿真物体各定义两个允许接触的功能部位，共 10 项部位任务。杯子（`025_mug`）分杯柄与杯身，木勺（`polyhaven_wooden_spoon`）分勺头与勺柄，十字螺丝刀（`043_phillips_screwdriver`）分握柄与金属杆，粗记号笔（`040_large_marker`）分笔帽与笔身，芥末瓶（`006_mustard_bottle`）分瓶盖／出料嘴与瓶身。指令可以另加上方或侧方接近约束。杯身包括内外壁、杯口和杯底。[三维部位标注](data/contact_regions/review/index.html)

**在线决策边界。** 选点、抓取就绪判定与运动选择只读取累计 RGB-D 深度（`world_tsdf`、`depth_frames`）、当前可见点的标签（`labels > 0` 为目标部位，`labels == 0` 为非目标障碍）、Panda 的 FK／IK 与 URDF 几何、目标框，以及标定的有限桌面先验（`known_table_prior`）。实验把可见部位标签作为已知输入。隐藏目标网格、未观测部位标注、仿真物体位姿及离线接触力均排除在在线决策之外。

**离线物理审计。** 三项指标以同一批全部尝试为分母，判据逐层收紧。[接触区域标准](cfg/contact_regions/evaluation.json) · [物理日志核验](tools/reporting/strict_metrics.py)

1. **物理抓起（Physical pickup）**要求试次结束时目标已被稳定抬起。
2. **严格任务成功（Strict task success）**要求物理抓起，并在抬升末段 30 个物理步（0.5 s）分别累计每根手指的接触法向力。每指在允许部位及其指垫尺度曲面邻域内的受力占比均须 ≥ 0.5。若任务限定方向，首次双指接触时的实际接近方向还须落在容差内。
3. **干净任务成功（Clean task success）**还要求所有活动阶段均无审计记录的额外接触，包括机器人碰遮挡物或桌面，以及非手指连杆碰目标。

## VOI-TAMP v3.3 如何从观测走到执行

```text
腕部 RGB-D + 可见部位标签
  → TSDF 融合 + 已观测障碍表面图
  → 指定部位抓姿记忆（Part-OBB / GraspGen）
  → 三种信息价值（VoI）选点策略 + 惰性相机路径规划
  → 完整动作净空核验（提前停止观察）/ 全臂软评分与冗余 IK（选择执行路径）
  → PyBullet 执行与记录 → 离线三级物理审计
```

### 1. 跨帧保存抓姿，并核对双指接触

系统把不同帧的抓姿关联为轨迹，常规稳定窗为 `T = 12` 帧，质量阈值为 0.8。`stable_near_best` 在与最高优先级相差 0.02 的窗口内选择稳定候选。`voi_mode` 保留最多 12 个通过 IK 的候选，以 `direction_diversity` 保留不同接近方向。系统分别核对两侧指垫的可见允许部位证据，检查夹指是否侵入禁触部位，并通过 `table_refinement`、`contact_refinement` 修正净空与落点。`nominal_table_conflict` 标记名义夹爪终点与桌面的冲突。第 22 帧起，受阻的稳定候选可重新进入运动验证，由实际规划结果决定能否执行。[候选策略](src/active_grasp/graspgen_policy.py) · [抓姿记忆与几何](src/active_grasp/graspgen_geometry.py) · [指垫几何](src/active_grasp/finger_contact_geometry.py) · [桌面代价](src/active_grasp/support_grasp_cost.py)

### 2. 加速体素射线计算，按运动时间排序后再规划

Numba `@njit` 内核使用三维标记网格，为每个视角去重统计表面后方体素、部位权重与遮挡阴影。在预热的合成微基准中，射线与区域加权部分的中位耗时由 124.21 ms 降至 3.24 ms（38.3×），与原实现的几何和区域得分偏差小于 `1e-10`。[射线内核](src/active_grasp/fast_raycast.py) · [NBV 增益](src/active_grasp/nbv.py) · [数值与耗时测试](tests/test_voi_v3.py)

`last_view_iks` 缓存 `solve_cam_ik` 的关节解。`joint_motion_time_proxy` 按 Panda 关节速度估计到达各机位的时间，随后按排序依次调用 MoveIt，找到第一条通过 `CameraSafety` 全臂检查的轨迹即停止规划。障碍表面包络外扩 6 mm。早期 G4 在工程短测中平均每例调用选点规划 44.5 次（2,670/60），v3.3 在 multi400 中平均 1.857 次。下文另列同批惰性规划对照。[机位规划](src/active_grasp/planned_camera.py) · [惰性规划循环](src/active_grasp/random_nbv.py) · [相机运动安全检查](src/active_grasp/camera_safety.py)

### 3. 根据当前缺少的证据选择视角

- **A · 发现被遮挡部位。** 在非恢复状态下，若可见允许部位点少于 12 个，或尚无可用的兼容抓姿轨迹，策略优先观察实测前景障碍后方。位于半径 2.5 cm 阴影圆柱内的体素计 3 倍权重，归一化后的阴影增益、方位新颖度与关节运动时间分别取权重 0.80、0.20、−0.08。[选点实现](src/active_grasp/voi_view_selector.py)
- **B · 改变视角以解除路径阻挡。** 出现 `observed_transit_unresolved` 或 `known_geometry_blocked` 等验证失败时，系统用 `voi_blocked_tracks` 屏蔽被拒轨迹，并记录受阻接近轴。`escape_gain` 综合偏离受阻轴的方位角和至多 16 个目标探针的视线净空，再与 `corridor_view_gains` 估计的未观测通道增益共同排序。最多恢复 3 轮，每轮不超过 10 s，以 `force_generate_next=True` 触发新候选。纯桌面几何阻挡最多恢复 1 轮。multi400 中，此类通行路径未决失败由 Random-NBV 的 47/400 降至 v3.3 的 10/400、v3.2 的 8/400，相对减少 78.7% 和 83.0%。[恢复与通道证据](src/active_grasp/voi_recovery.py) · [反馈控制](src/active_grasp/feedback_controller.py)
- **C · 核实接触或补充视差。** 有优先级 ≥ 0.80 的未受阻候选时，C1 用“小幅关节移动即可核实什么”来选点。按 `0.55 × 核实增益 + 0.20 × 任务增益 − 0.55 × 运动代价` 评价双指垫与抓姿前方 3–7 cm 接近通道的可见性。`should_stay_and_confirm` 在接触、通道与全臂检查通过时允许原位确认。其余情况下，C2 计算双指接触证据缺口，对初选前 6 个机位合并关节中点 `0.5 × (q + q_target)` 与终点可见的证据，进展停滞时提高新方位权重。各模式共享 SE(3) 重访惩罚，距已下发机位同时在 7.5 cm、22° 内扣 2.0，距已融合帧同时在 4.5 cm、15° 内扣 0.6，优先使用前者。[策略切换与轨迹增益](src/active_grasp/voi_view_selector.py) · [接触证据缺口](src/active_grasp/focused_contact.py)

### 4. 仅对完整动作通过净空检查的候选提前停止观察

对 v3.2 与 Random-NBV 配对批次的 800 次尝试作回溯。在 v3.2 少于 12 帧即执行的子集中，主逆解轨迹通过当时净空检查的 107 例中，106/107（99.1%）稳定抓起、64/107（59.8%）干净成功，平均任务耗时比随机组在相同布局上少 2.16 s。其余 51 例中仅 42/51 抓起，0/51 干净成功。此分组按执行前的轨迹记录事后划定。[v3.2 配对批次](results/voi_v3_2_20261129/multi400/report.md)

v3.3 从第 9 帧起可申请提前验证，要求相对首帧已有至少 6 cm 平移或 15° 转动、双侧接触证据充分且 `free_fraction >= 0.72`。少于 12 帧时，主 IK 规划必须满足 `strictly_clear`：`deep_arm_points`、`pregrasp_deep_hand_points`、通行接触代价 `transit_contact`、`arm_occluder_points` 和 `total_occluder_points` 全为零，且 `table_severity <= 0.15`。检查覆盖预抓取、接近和撤离，依据当时已观测的几何。未通过时记录 `early_stop_deferred_for_clearance`，保留轨迹与恢复次数，要求移动相机继续观察，转入常规 12 帧稳定窗。[提前就绪判据](src/active_grasp/voi_recovery.py) · [完整动作核验](src/active_grasp/observed_motion_selection.py) · [延期后的观测控制](src/active_grasp/feedback_controller.py)

### 5. 用三阶段全臂干涉评分分配冗余 IK 预算

笛卡尔接近的最后 6 cm 会清除 MoveIt 场景中的障碍网格。v3.2 的 17 例接近执行失败中有 16 例在接近阶段记录到机械臂与遮挡板接触。低肘姿态下，前臂和腕部连杆（如 `panda_link4/5/6`）可能压到 18 cm 或 30 cm 遮挡板。v3.3 在预抓取（`pre`）、接近（`approach`）和撤离（`retreat`）三段沿轨迹采样，对外扩 2 mm 的几何包络分别统计臂部（`arm_occluder_points`）及手掌／夹指的障碍重叠点（预筛记为 `hand_occluder_points`，完整轨迹三段合计记为 `total_occluder_points`），并计入接近段深层臂部重叠（`approach_deep_arm_points`）。无重叠候选加 0.06 分。`screen_candidates` 先按相同的全臂几何原则粗筛至多 16 个候选，必要时用 `NEUTRAL_Q` 探测高肘解。[动作评分](src/active_grasp/observed_motion_selection.py) · [候选预筛](src/active_grasp/candidate_screening.py) · [障碍表面图](src/active_grasp/observed_obstacles.py)

当臂部两项干涉计数均为零、仅夹爪与障碍重叠时，改变肘形仍会留下相同的夹爪终点。此时最多 4 次 MoveIt 验证优先留给不同抓姿。臂部受阻或主通行路径规划失败时，7 自由度的 `ArmConfigurations.sample(..., wide=True)` 再尝试 `NEUTRAL_Q` 及 ±1.0、±1.8 rad 零空间种子，按预抓取、中点和目标关节构型评分。备选逆解扣 0.05 分，绕行相对参考轨迹最多增加 3.5 s。[冗余逆解](src/active_grasp/arm_configurations.py) · [执行流程](src/active_grasp/author_execution.py)

## 实验结果与演进

### 1. multi400 · 多障碍部位抓取主基准

各方法在相同的 400 个场景中各尝试一次，每例有 2–3 个障碍物，覆盖 10 项部位任务，接近方向均不限。v3.2 批次交替安排 VOI 与随机组先运行。v3.3 单独运行，再按场景编号与已审计的对照对齐。[固定场景](benchmarks/occlusion/multi400.json) · [v3.3 完整报告](results/voi_v3_3_20261129/multi400/report.md) · [v3.2 两种策略交替运行的配对报告](results/voi_v3_2_20261129/multi400/report.md) · [2026-11-27 四方法基准归档](results/github_views_new_backend400_20261126/README.md)

![multi400 7-method pickup and strict audit](results/voi_v3_3_20261129/multi400/comparison_multi400_v3_3.png)

**表 1　七种方法的物理抓起与执行效率。** 抓起率以各方法全部 400 次尝试为分母，方括号为 95% Wilson 区间。时间（搜索加执行）、相机路程和总关节运动量仅统计各方法自身抓起的试次。最后一列为进入执行后未能抓起的例数。

| 方法 | 物理抓起（95% CI） | 均时 (s) | 中位 (s) | P90 (s) | 相机路程 (m) | 关节运动 (rad) | 进入执行 | 进入后失败 |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| 几何 NBV | 303/400 (75.75%) [71.32%, 79.69%] | 19.656 | 18.679 | 25.120 | 0.447 | 4.196 | 335/400 | 32 |
| 任务区域 NBV | 297/400 (74.25%) [69.75%, 78.29%] | 19.660 | 18.852 | 24.689 | 0.444 | 4.044 | 345/400 | 48 |
| 原耦合评分 | 301/400 (75.25%) [70.79%, 79.23%] | 19.541 | 18.684 | 24.017 | 0.435 | 4.066 | 350/400 | 49 |
| Focused（2026-11-27 针对性评分基线） | 321/400 (80.25%) [76.07%, 83.86%] | 19.403 | 18.678 | 24.514 | 0.429 | 4.155 | 352/400 | 31 |
| Random-NBV（共享后端的随机基线） | 305/400 (76.25%) [71.84%, 80.16%] | 18.639 | 17.864 | 23.276 | 0.486 | 4.393 | 343/400 | 38 |
| ActiveGrasp v3.2（VOI-TAMP，侧重速度） | 321/400 (80.25%) [76.07%, 83.86%] | 17.595 | 16.388 | 24.178 | 0.414 | 3.938 | 374/400 | 53 |
| **ActiveGrasp v3.3（VOI-TAMP，完整动作净空核验）** | 326/400 (81.50%) [77.40%, 85.00%] | 19.059 | 18.167 | 23.864 | 0.491 | 4.224 | 371/400 | 45 |

v3.2 在三障碍场景中抓起 172/200（86.0%）。在与 Focused 共同抓起的 280 例中，其平均任务耗时差为 −2.21 s（配对 95% CI [−2.58, −1.82]），其中 223 例更快、57 例更慢。v3.3 在双障碍场景中抓起 165/200（82.5%），杯柄任务抓起 25/40（62.5%），粗记号笔两项任务合计抓起 75/80（93.8%）。在 v3.3 与 Focused 共同抓起的 290 例中，两者均时为 18.54 与 19.09 s，配对差 −0.55 s [−0.96, −0.15]，172 例更快、118 例更慢。两者在全部场景上的抓起率差为 +1.25 个百分点 [−2.75, +5.25]。

**表 2　全部尝试的物理审计与观测代价。** 每种方法 400 次。差值按 v3.3 减对照计算，方括号为对场景配对重采样 40,000 次所得的逐项 95% 百分位区间。事件率之差用百分点表示，其余差值沿用该行单位。胜／负／平按场景计数，成功为胜，耗时、开销或失败事件较少也为胜。

| 指标 | v3.3 | Random-NBV | v3.2 | 相对 Random 差值 [95% CI] | 对 Random 胜／负／平 | 相对 v3.2 差值 [95% CI] |
|---|---:|---:|---:|---:|---:|---:|
| 物理抓起 | 326/400 (81.5%) | 305/400 (76.2%) | 321/400 (80.2%) | +5.25 [+1.00, +9.50] | 51 / 30 / 319 | +1.25 [-3.00, +5.50] |
| 严格任务／部位成功 | 322/400 (80.5%) | 304/400 (76.0%) | 319/400 (79.8%) | +4.50 [+0.25, +8.75] | 48 / 30 / 322 | +0.75 [-3.50, +5.00] |
| 干净任务成功 | 142/400 (35.5%) | 121/400 (30.2%) | 104/400 (26.0%) | +5.25 [+1.75, +8.75] | 38 / 17 / 345 | +9.50 [+5.50, +13.50] |
| 通行路径未决（`observed_transit_unresolved`） | 10/400 (2.5%) | 47/400 (11.8%) | 8/400 (2.0%) | -9.25 [-12.50, -6.25] | 40 / 3 / 357 | +0.50 [-1.25, +2.25] |
| 遮挡板掉落 | 8/400 (2.0%) | 10/400 (2.5%) | 15/400 (3.8%) | -0.50 [-2.50, +1.50] | 9 / 7 / 384 | -1.75 [-3.75, +0.25] |
| 每例观察换位次数 | 1.815 | 1.930 | 1.643 | -0.12 [-0.22, -0.01] | 128 / 82 / 190 | +0.17 [+0.09, +0.26] |
| 每例选点 MoveIt 调用次数 | 1.857 | 2.030 | 1.702 | -0.17 [-0.29, -0.05] | 139 / 80 / 181 | +0.15 [+0.05, +0.26] |
| 每例观测帧数 | 20.020 | 21.360 | 17.832 | -1.34 [-2.32, -0.39] | 216 / 127 / 57 | +2.19 [+1.42, +2.96] |
| 全尝试平均任务耗时 (s) | 19.511 | 18.447 | 18.149 | +1.06 [+0.52, +1.60] | 190 / 210 / 0 | +1.36 [+0.95, +1.77] |

v3.3 相对 v3.2 的干净成功率提高 9.50 个百分点 [+5.50, +13.50]，全部尝试平均多用 1.36 s [+0.95, +1.77]。遮挡板掉落指活动阶段任一遮挡物中心低于桌面超过 10 cm。全尝试均时包含失败，未进入抓取执行的试次抓取耗时计零。另在 v3.3 与 Random-NBV **共同严格成功的 274 例**中，两者平均任务耗时分别为 **18.30 与 18.39 s**，配对差 −0.10 s [−0.54, +0.35]。这一条件均值与表 1 的物理抓起样本采用不同分母。

### 2. HeldOut-50 · 含接近方向约束的留出验证

从 `lazy_random_200` 取开发时未使用的第 31–80 对，50 个布局各运行两种方法，共 100 次，先后次序平衡。每个布局均指定部位，其中 7 个要求上方接近、3 个要求侧向接近，40 个方向不限。严格任务成功为 v3.2 **37/50（74.0%）**、Random-NBV **35/50（70.0%）**，配对差 +4.0 个百分点 [−10.0, +18.0]，区间包含零。全部尝试的任务耗时中位数分别为 **16.44 s、17.88 s**，v3.2 在 34/50 个布局更快。开发用的 30 个布局另行报告。[HeldOut-50 报告](results/voi_v3_2_20261129/heldout50/report.md) · [布局与方向记录](baseline/view_comparison/lazy_random_200/trials.json) · [盲启动 30 场景消融](results/voi_v3_2_20261129/formal_30/report.md)

### 3. 从端到端系统对照到同预算随机选点

- **原版 ActiveGrasp 与完整系统。** 每种方法运行 30 个布局、每布局两个种子，共 60 次。全部布局指定部位，其中 8 个还限定接近方向。原版 G1 物理抓起 22/60，严格成功 5/60（8.3%），干净成功 3/60。G4 严格成功 38/60（63.3%），配对差 +55.0 个百分点 [+40.0, +68.3]。两组的任务输入、抓取后端和执行都有差异，该差值衡量整套系统。[任务与方向登记](results/strict_main_20261127/README.md) · [系统主对照](results/strict_main_20261127/final_summary.json) · [外部基线与 GCNGrasp-VP 子集](baseline/README.md)
- **共享抓取后端，改变观测协议。** 在独立重跑中，每种方法 60 次。静止多帧、固定路径早停和 G4 主动观察分别严格成功 22/60、32/60 和 44/60，G4 相对静止提高 36.7 个百分点 [+20.0, +53.3]。另一批工程短测中，原 G4 与 Lazy-G4 各运行 60 次，惰性选点将 MoveIt 调用总数从 2,670 降至 124，每次任务平均节省 2.11 s。[观察协议比较](baseline/view_comparison/README.md) · [惰性规划短测](baseline/view_comparison/g4_v2/pilot_decision.json)
- **200 个新布局上的公平随机基线。** Lazy-G4 与 Random-NBV 共享抓取后端、惰性规划预算和沿途早停规则，各 200 次，共 400 次。两组均严格成功 145/200、干净成功 61/200，严格成功率差的配对 95% 区间为 [−6.0, +6.0] 个百分点。逐例诊断指向三处瓶颈：简单初始视角仍需等待 12 帧，通行路径未决时 `unknown_points` 未引导后续换位，前臂与遮挡板的干涉未充分纳入评分。v3.2 据此前移就绪验证、引入恢复视角，v3.3 进一步核验完整动作净空。[200 布局配对报告](baseline/view_comparison/lazy_random_200/report.md)

### 4. 历史结果追溯

2026-11-24 冻结版在同一组 50 个场景两轮均抓起 42/50。随后归档了旧后端的四方法耦合实验，以及 2026-11-27 采用新后端的 Focused 基线。更早的[单遮挡物实验](docs/conditional_candidates_20261119.md)、[动作反馈对照](results/action_feedback_freeze_20261125.json)与[观察执行耦合说明](docs/coupled_observation_action.md)保留了各阶段的任务定义和计分规则。逐例结果与变更记录见 [50 场景复测](results/multi50_repeat_20261124.json)、[旧后端 400 场景对照](results/coupled400_20261126.json)、[Focused 基线说明](docs/focused_new_backend_20261127.md) 和 [项目交接记录](docs/Antigravity_Gemini_项目交接_20261129.md)。

## 仓库导航

| 目录 | 内容与入口 |
|---|---|
| [src/active_grasp/](src/active_grasp/) | 核心 Python／ROS 包，包含感知、抓姿记忆、VoI 选点、全臂碰撞评分与 MoveIt 执行。 |
| [benchmarks/occlusion/](benchmarks/occlusion/) | 冻结的 single100、multi50、multi400 场景，资产核验、试次登记及 v3.2／v3.3 的断点续跑入口。 |
| [baseline/](baseline/) | ActiveGrasp、GCNGrasp-VP、ActiveNGF 外部基线与适配，以及[受控观察实验](baseline/view_comparison/)和[公平随机对照](baseline/view_comparison/lazy_random_200/)。 |
| [results/](results/) | [v3.3](results/voi_v3_3_20261129/)、[v3.2](results/voi_v3_2_20261129/)、[四方法基准](results/github_views_new_backend400_20261126/)与[严格系统对照](results/strict_main_20261127/)的轻量归档。 |
| [tools/reporting/](tools/reporting/) | 独立核验 PyBullet 日志、逐指接触力与额外接触，生成配对 bootstrap 报告。[严格审计](tools/reporting/strict_metrics.py) · [物理记录解析](tools/reporting/audit_proposal_pilot.py) |
| [scripts/part_grasp/](scripts/part_grasp/) | [试次控制](scripts/part_grasp/run_trials.py)、[ROS／PyBullet 启动脚本](scripts/part_grasp/run.sh)、[GraspGen 工作进程](scripts/part_grasp/graspgen_worker.py)与演示脚本。 |
| [runtime/](runtime/) | 仿真入口、逐物理步的状态和接触记录、回放适配器。[状态记录器](runtime/efficiency/record_sim.py) |
| [cfg/](cfg/) | 相机与控制器配置、有限桌面先验、[接触评估标准](cfg/contact_regions/evaluation.json)和[运行预设](cfg/contact_regions/approach_repair.json)。 |
| [data/contact_regions/](data/contact_regions/) | 五种活动物体网格、曲面部位标注、VHACD 碰撞资产及[浏览器三维检查器](data/contact_regions/review/index.html)。 |
| [test/](test/) 与 [tests/](tests/) | 共 233 项单元与回归测试，覆盖射线、选点模式、提前就绪、全臂干涉、冗余逆解和断点续跑。 |
| [demos/](demos/) | 课程展示材料与[讲稿和答疑](demos/ME4670J_20261203/讲稿与答疑.md)。 |
| [docs/](docs/) | 设计笔记、历史消融、[安装说明](docs/setup.md)与[文档索引](docs/README.md)。 |
| [environment/](environment/) 与 [third_party/](third_party/) | 锁定的软件环境、[发布权重 SHA-256 清单](environment/release_assets.json)及随仓库提供的 VGN／GraspGen 接口。 |

**核心源码索引。** 按一个试次的决策顺序查阅。

| 职责 | 模块 |
|---|---|
| 主动观察与 VoI 选点 | [voi_view_selector.py](src/active_grasp/voi_view_selector.py) · [voi_recovery.py](src/active_grasp/voi_recovery.py) · [fast_raycast.py](src/active_grasp/fast_raycast.py) · [focused_contact.py](src/active_grasp/focused_contact.py) · [corridor_observation.py](src/active_grasp/corridor_observation.py) · [nbv.py](src/active_grasp/nbv.py) · [planned_camera.py](src/active_grasp/planned_camera.py) · [random_nbv.py](src/active_grasp/random_nbv.py) · [lazy_contact_view.py](src/active_grasp/lazy_contact_view.py) |
| 指定部位抓姿与就绪判定 | [graspgen_policy.py](src/active_grasp/graspgen_policy.py) · [graspgen_geometry.py](src/active_grasp/graspgen_geometry.py) · [candidate_readiness.py](src/active_grasp/candidate_readiness.py) · [finger_contact_geometry.py](src/active_grasp/finger_contact_geometry.py) · [support_grasp_cost.py](src/active_grasp/support_grasp_cost.py) · [fast_contact.py](src/active_grasp/fast_contact.py) · [direction_diversity.py](src/active_grasp/direction_diversity.py) |
| 运动可行性、全臂干涉与执行 | [observed_motion_selection.py](src/active_grasp/observed_motion_selection.py) · [candidate_screening.py](src/active_grasp/candidate_screening.py) · [arm_configurations.py](src/active_grasp/arm_configurations.py) · [action_feasibility.py](src/active_grasp/action_feasibility.py) · [observed_obstacles.py](src/active_grasp/observed_obstacles.py) · [camera_safety.py](src/active_grasp/camera_safety.py) · [author_execution.py](src/active_grasp/author_execution.py) · [contact_recovery.py](src/active_grasp/contact_recovery.py) · [feedback_controller.py](src/active_grasp/feedback_controller.py) · [part_controller.py](src/active_grasp/part_controller.py) |

## 快速开始与复现

从仓库根目录使用 Bash。先按安装说明配置权重、隔离环境并编译 ROS 工作区，再激活环境运行 233 项测试。[环境安装与校验](docs/setup.md)

```bash
source tools/env.sh
pytest -q test tests
```

**v3.3 物理诊断与正式基准。** 24 场景诊断和正式批次均只运行 v3.3。比较与制表时还需在 `outputs/voi_v3_2_multi400/` 下保留原 v3.2／Random 配对批次的完整已审计检查点和试次记录。当前开发工作站已有这批数据，新检出需先从原实验归档恢复。诊断集从 multi400 选取，单独报告。[诊断集结果](results/voi_v3_3_20261129/gate24/report.md)

```bash
python benchmarks/occlusion/run_voi_v3_3_gate.py
```

首次运行时登记正式批次。运行器按冻结顺序核对检查点并续跑至 400 例。已完成时可直接重建七方法报告。输出的正文、摘要和图分别位于 `outputs/voi_v3_3_multi400/` 下的 `full_report.md`、`summary.json` 和 `comparison_multi400_v3_3.png`。[场景登记](benchmarks/occlusion/register_voi_v3_3_multi400.py) · [运行器](benchmarks/occlusion/run_voi_v3_3_multi400.py) · [完整报告生成器](tools/reporting/generate_v3_3_full_report.py)

```bash
if [ ! -f outputs/voi_v3_3_multi400/registration.json ]; then
    python benchmarks/occlusion/register_voi_v3_3_multi400.py
fi
python benchmarks/occlusion/run_voi_v3_3_multi400.py --until to_400
python tools/reporting/generate_v3_3_full_report.py
```

**2026-11-27 Focused 基线。** 在新的输出目录登记 multi400 的相同场景、任务与种子，显式选择 Focused 评分后运行。[冻结基准说明](benchmarks/occlusion/README.md)

```bash
focused_run="$PWD/outputs/focused400_$(date +%Y%m%d_%H%M%S)"
python benchmarks/occlusion/prepare.py --suite multi400 --method focused --output "$focused_run"
bash scripts/part_grasp/run.sh "$focused_run" 11840
```

**单次杯柄抓取与部位检查。** 第一条命令启动杯柄演示并保存本地录像。第二条可独立运行，无需 ROS。在浏览器打开 `http://127.0.0.1:8766/index.html`，切换物体和部位并旋转查看标注。

```bash
bash scripts/part_grasp/demo_approach_repair.sh
python -m http.server 8766 --directory data/contact_regions/review
```

## 版本与产物

2026-11-29 发布的 v3.3 对应分支 `codex/active-grasp-v3.3`。GraspGen 大权重按固定来源下载并核对 SHA-256。Git 忽略原始轨迹、视频与运行日志所在的 `outputs/`，以及本地依赖与 ROS 工作区所在的 `.local/`。通过核验的轻量摘要、报告和图表随版本保存在 [results/](results/)，权重来源见[发布资产清单](environment/release_assets.json)。
