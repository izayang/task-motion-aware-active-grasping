# GraspGen 与任务信息评分：实际机械臂闭环结果

每次运行都从初始遮挡观测出发，经真实相机运动、历史融合、候选生成、预抓取规划、接近、闭合和抬升。输入为当前及过去可见标签；不读取隐藏网格或目标真值位姿。所有 GraspGen 组共享候选接触代理、12 帧固定姿态复评分、0.8 阈值、IK、执行器、运动代价。VGN 行沿用 0.9 和原体素历史，属于完整抓取后端包比较，不能归因于网络权重一项。

VGN 仍在每帧做旁路推理以保留原 TSDF/记录链，GraspGen 组的候选和停止由 GraspGen 决定；其耗时计入所有组。没有额外关闭物理碰撞或引入更严格的抓取碰撞门槛。

| 方法 | 抓起 | 严格部位任务成功 | 平均总时间 | 平均融合帧 | 平均视角决策 |
|---|---:|---:|---:|---:|---:|
| 同一 GraspGen 后端＋接触信息 NBV | 7/16 | 4/16 | 16.64 s | 20.2 | 1.2 |
| GraspGen 部位引导采样＋部位区域 NBV | 5/16 | 3/16 | 16.29 s | 19.7 | 1.2 |
| 同一 GraspGen 后端＋几何 NBV | 3/16 | 1/16 | 14.67 s | 19.0 | 1.2 |
| GraspGen 普通采样＋部位区域 NBV | 5/16 | 2/16 | 18.02 s | 28.8 | 1.6 |
| VGN＋部位区域 NBV | 5/16 | 4/16 | 24.12 s | 56.9 | 3.0 |

## 逐次结果

| 次数 | 物体/朝向 | 部位 | 方法 | 抓起/部位 | 时间 | 帧数 | 实际接触与失败原因 |
|---:|---|---|---|---|---:|---:|---|
| 1 | 025_mug_yaw000_external | 仅杯柄 | 同一 GraspGen 后端＋接触信息 NBV | False/False | 15.24s | 28 | 无接触 / 无接触；执行阶段：no_motion_plan_found |
| 2 | 025_mug_yaw000_external | 仅杯柄 | GraspGen 部位引导采样＋部位区域 NBV | True/False | 17.96s | 20 | 杯子内壁 / 杯柄；抓起，但接触了不允许部位 |
| 3 | 025_mug_yaw000_external | 仅杯柄 | 同一 GraspGen 后端＋几何 NBV | False/False | 12.71s | 24 | 无接触 / 无接触；执行阶段：no_motion_plan_found |
| 4 | 025_mug_yaw000_external | 仅杯柄 | GraspGen 普通采样＋部位区域 NBV | True/False | 18.58s | 24 | 杯子内壁 / 杯柄、杯身外壁；抓起，但接触了不允许部位 |
| 5 | 025_mug_yaw000_external | 仅杯柄 | VGN＋部位区域 NBV | False/False | 27.66s | 80 | 无接触 / 无接触；未找到稳定且可达的部位候选：maximum_observations |
| 6 | 025_mug_yaw000_external | 杯身外壁＋内壁 | GraspGen 普通采样＋部位区域 NBV | True/False | 17.64s | 20 | 未确定（距视觉表面超过3mm） / 杯身外壁；抓起，但实际部位未确定 |
| 7 | 025_mug_yaw000_external | 杯身外壁＋内壁 | 同一 GraspGen 后端＋几何 NBV | True/False | 21.31s | 20 | 未确定（距视觉表面超过3mm） / 杯身外壁；抓起，但实际部位未确定 |
| 8 | 025_mug_yaw000_external | 杯身外壁＋内壁 | 同一 GraspGen 后端＋接触信息 NBV | True/True | 19.07s | 16 | 杯身外壁 / 杯子内壁；实际抓起且双指部位核验通过 |
| 9 | 025_mug_yaw000_external | 杯身外壁＋内壁 | GraspGen 部位引导采样＋部位区域 NBV | False/False | 15.08s | 20 | 无接触 / 无接触；执行阶段：no_motion_plan_found |
| 10 | 025_mug_yaw000_external | 杯身外壁＋内壁 | VGN＋部位区域 NBV | True/False | 23.46s | 41 | 杯柄 / 杯身外壁；抓起，但接触了不允许部位 |
| 11 | 025_mug_yaw090_external | 仅杯柄 | 同一 GraspGen 后端＋几何 NBV | False/False | 12.72s | 24 | 无接触 / 无接触；执行阶段：no_motion_plan_found |
| 12 | 025_mug_yaw090_external | 仅杯柄 | GraspGen 普通采样＋部位区域 NBV | False/False | 26.55s | 80 | 无接触 / 无接触；未找到稳定且可达的部位候选：maximum_observations |
| 13 | 025_mug_yaw090_external | 仅杯柄 | 同一 GraspGen 后端＋接触信息 NBV | False/False | 16.15s | 32 | 无接触 / 无接触；执行阶段：no_motion_plan_found |
| 14 | 025_mug_yaw090_external | 仅杯柄 | VGN＋部位区域 NBV | False/False | 26.35s | 80 | 无接触 / 无接触；未找到稳定且可达的部位候选：maximum_observations |
| 15 | 025_mug_yaw090_external | 仅杯柄 | GraspGen 部位引导采样＋部位区域 NBV | False/False | 12.53s | 24 | 无接触 / 无接触；执行阶段：no_motion_plan_found |
| 16 | 025_mug_yaw090_external | 杯身外壁＋内壁 | 同一 GraspGen 后端＋接触信息 NBV | True/True | 17.63s | 12 | 杯子内壁 / 杯身外壁；实际抓起且双指部位核验通过 |
| 17 | 025_mug_yaw090_external | 杯身外壁＋内壁 | GraspGen 部位引导采样＋部位区域 NBV | False/False | 10.91s | 12 | 无接触 / 无接触；执行阶段：no_motion_plan_found |
| 18 | 025_mug_yaw090_external | 杯身外壁＋内壁 | 同一 GraspGen 后端＋几何 NBV | False/False | 11.03s | 12 | 无接触 / 无接触；执行阶段：no_motion_plan_found |
| 19 | 025_mug_yaw090_external | 杯身外壁＋内壁 | GraspGen 普通采样＋部位区域 NBV | False/False | 9.62s | 12 | 无接触 / 无接触；执行阶段：no_motion_plan_found |
| 20 | 025_mug_yaw090_external | 杯身外壁＋内壁 | VGN＋部位区域 NBV | False/False | 21.47s | 32 | 无接触 / 未确定（距视觉表面超过3mm）；执行阶段：failed |
| 21 | 043_phillips_screwdriver_yaw000_external | 仅握柄 | 同一 GraspGen 后端＋几何 NBV | False/False | 20.54s | 12 | 握柄 / 无接触；执行阶段：failed |
| 22 | 043_phillips_screwdriver_yaw000_external | 仅握柄 | GraspGen 普通采样＋部位区域 NBV | False/False | 9.84s | 12 | 无接触 / 无接触；执行阶段：no_motion_plan_found |
| 23 | 043_phillips_screwdriver_yaw000_external | 仅握柄 | 同一 GraspGen 后端＋接触信息 NBV | False/False | 13.02s | 16 | 无接触 / 无接触；执行阶段：no_motion_plan_found |
| 24 | 043_phillips_screwdriver_yaw000_external | 仅握柄 | VGN＋部位区域 NBV | True/True | 16.78s | 14 | 握柄 / 握柄；实际抓起且双指部位核验通过 |
| 25 | 043_phillips_screwdriver_yaw000_external | 仅握柄 | GraspGen 部位引导采样＋部位区域 NBV | False/False | 19.44s | 12 | 握柄 / 无接触；执行阶段：failed |
| 26 | 043_phillips_screwdriver_yaw000_external | 握柄以外的金属部分 | GraspGen 部位引导采样＋部位区域 NBV | False/False | 15.40s | 28 | 无接触 / 无接触；执行阶段：no_motion_plan_found |
| 27 | 043_phillips_screwdriver_yaw000_external | 握柄以外的金属部分 | VGN＋部位区域 NBV | False/False | 27.75s | 80 | 无接触 / 无接触；未找到稳定且可达的部位候选：maximum_observations |
| 28 | 043_phillips_screwdriver_yaw000_external | 握柄以外的金属部分 | GraspGen 普通采样＋部位区域 NBV | False/False | 13.86s | 28 | 无接触 / 无接触；执行阶段：no_motion_plan_found |
| 29 | 043_phillips_screwdriver_yaw000_external | 握柄以外的金属部分 | 同一 GraspGen 后端＋几何 NBV | False/False | 17.09s | 28 | 无接触 / 无接触；执行阶段：no_motion_plan_found |
| 30 | 043_phillips_screwdriver_yaw000_external | 握柄以外的金属部分 | 同一 GraspGen 后端＋接触信息 NBV | False/False | 17.21s | 28 | 无接触 / 无接触；执行阶段：no_motion_plan_found |
| 31 | 043_phillips_screwdriver_yaw090_external | 仅握柄 | 同一 GraspGen 后端＋接触信息 NBV | False/False | 13.67s | 20 | 无接触 / 无接触；执行阶段：no_motion_plan_found |
| 32 | 043_phillips_screwdriver_yaw090_external | 仅握柄 | GraspGen 部位引导采样＋部位区域 NBV | True/True | 19.35s | 20 | 握柄 / 握柄；实际抓起且双指部位核验通过 |
| 33 | 043_phillips_screwdriver_yaw090_external | 仅握柄 | VGN＋部位区域 NBV | True/True | 20.40s | 23 | 握柄 / 握柄；实际抓起且双指部位核验通过 |
| 34 | 043_phillips_screwdriver_yaw090_external | 仅握柄 | GraspGen 普通采样＋部位区域 NBV | False/False | 30.13s | 20 | 无接触 / 无接触；执行阶段：succeeded |
| 35 | 043_phillips_screwdriver_yaw090_external | 仅握柄 | 同一 GraspGen 后端＋几何 NBV | False/False | 13.63s | 20 | 无接触 / 无接触；执行阶段：no_motion_plan_found |
| 36 | 043_phillips_screwdriver_yaw090_external | 握柄以外的金属部分 | VGN＋部位区域 NBV | False/False | 27.69s | 80 | 无接触 / 无接触；未找到稳定且可达的部位候选：maximum_observations |
| 37 | 043_phillips_screwdriver_yaw090_external | 握柄以外的金属部分 | 同一 GraspGen 后端＋接触信息 NBV | False/False | 12.55s | 18 | 无接触 / 无接触；执行阶段：no_motion_plan_found |
| 38 | 043_phillips_screwdriver_yaw090_external | 握柄以外的金属部分 | 同一 GraspGen 后端＋几何 NBV | False/False | 11.44s | 12 | 无接触 / 无接触；执行阶段：no_motion_plan_found |
| 39 | 043_phillips_screwdriver_yaw090_external | 握柄以外的金属部分 | GraspGen 普通采样＋部位区域 NBV | False/False | 15.64s | 28 | 无接触 / 无接触；执行阶段：no_motion_plan_found |
| 40 | 043_phillips_screwdriver_yaw090_external | 握柄以外的金属部分 | GraspGen 部位引导采样＋部位区域 NBV | False/False | 10.93s | 12 | 无接触 / 无接触；执行阶段：no_motion_plan_found |
| 41 | 025_mug_yaw000_external | 仅杯柄 | VGN＋部位区域 NBV | False/False | 27.61s | 80 | 无接触 / 无接触；未找到稳定且可达的部位候选：maximum_observations |
| 42 | 025_mug_yaw000_external | 仅杯柄 | GraspGen 部位引导采样＋部位区域 NBV | False/False | 12.33s | 23 | 无接触 / 无接触；执行阶段：no_motion_plan_found |
| 43 | 025_mug_yaw000_external | 仅杯柄 | 同一 GraspGen 后端＋几何 NBV | False/False | 11.82s | 21 | 无接触 / 无接触；执行阶段：no_motion_plan_found |
| 44 | 025_mug_yaw000_external | 仅杯柄 | 同一 GraspGen 后端＋接触信息 NBV | True/False | 16.62s | 12 | 未确定（距视觉表面超过3mm） / 杯身外壁；抓起，但实际部位未确定 |
| 45 | 025_mug_yaw000_external | 仅杯柄 | GraspGen 普通采样＋部位区域 NBV | False/False | 26.10s | 60 | 无接触 / 无接触；执行阶段：no_motion_plan_found |
| 46 | 025_mug_yaw000_external | 杯身外壁＋内壁 | 同一 GraspGen 后端＋几何 NBV | True/False | 21.55s | 20 | 未确定（距视觉表面超过3mm） / 杯身外壁；抓起，但实际部位未确定 |
| 47 | 025_mug_yaw000_external | 杯身外壁＋内壁 | VGN＋部位区域 NBV | False/False | 26.43s | 80 | 无接触 / 无接触；未找到稳定且可达的部位候选：maximum_observations |
| 48 | 025_mug_yaw000_external | 杯身外壁＋内壁 | GraspGen 普通采样＋部位区域 NBV | True/False | 16.80s | 12 | 未确定（距视觉表面超过3mm） / 杯身外壁；抓起，但实际部位未确定 |
| 49 | 025_mug_yaw000_external | 杯身外壁＋内壁 | GraspGen 部位引导采样＋部位区域 NBV | True/False | 21.51s | 20 | 未确定（距视觉表面超过3mm） / 杯身外壁；抓起，但实际部位未确定 |
| 50 | 025_mug_yaw000_external | 杯身外壁＋内壁 | 同一 GraspGen 后端＋接触信息 NBV | True/False | 17.79s | 16 | 未确定（距视觉表面超过3mm） / 杯身外壁；抓起，但实际部位未确定 |
| 51 | 025_mug_yaw090_external | 仅杯柄 | 同一 GraspGen 后端＋几何 NBV | False/False | 13.80s | 27 | 无接触 / 无接触；执行阶段：no_motion_plan_found |
| 52 | 025_mug_yaw090_external | 仅杯柄 | VGN＋部位区域 NBV | False/False | 26.24s | 80 | 无接触 / 无接触；未找到稳定且可达的部位候选：maximum_observations |
| 53 | 025_mug_yaw090_external | 仅杯柄 | 同一 GraspGen 后端＋接触信息 NBV | True/False | 22.21s | 31 | 杯柄、杯身外壁 / 杯柄；抓起，但接触了不允许部位 |
| 54 | 025_mug_yaw090_external | 仅杯柄 | GraspGen 部位引导采样＋部位区域 NBV | False/False | 16.32s | 32 | 无接触 / 无接触；执行阶段：no_motion_plan_found |
| 55 | 025_mug_yaw090_external | 仅杯柄 | GraspGen 普通采样＋部位区域 NBV | False/False | 25.56s | 80 | 无接触 / 无接触；未找到稳定且可达的部位候选：maximum_observations |
| 56 | 025_mug_yaw090_external | 杯身外壁＋内壁 | GraspGen 普通采样＋部位区域 NBV | True/True | 16.15s | 12 | 杯子内壁 / 杯身外壁；实际抓起且双指部位核验通过 |
| 57 | 025_mug_yaw090_external | 杯身外壁＋内壁 | 同一 GraspGen 后端＋几何 NBV | False/False | 10.95s | 12 | 无接触 / 无接触；执行阶段：no_motion_plan_found |
| 58 | 025_mug_yaw090_external | 杯身外壁＋内壁 | VGN＋部位区域 NBV | False/False | 21.24s | 34 | 无接触 / 未确定（距视觉表面超过3mm）、杯身外壁；执行阶段：failed |
| 59 | 025_mug_yaw090_external | 杯身外壁＋内壁 | 同一 GraspGen 后端＋接触信息 NBV | True/True | 18.14s | 14 | 杯子内壁 / 杯身外壁；实际抓起且双指部位核验通过 |
| 60 | 025_mug_yaw090_external | 杯身外壁＋内壁 | GraspGen 部位引导采样＋部位区域 NBV | True/True | 21.45s | 20 | 杯子内壁 / 杯身外壁；实际抓起且双指部位核验通过 |
| 61 | 043_phillips_screwdriver_yaw000_external | 仅握柄 | GraspGen 普通采样＋部位区域 NBV | True/True | 19.19s | 13 | 握柄 / 握柄；实际抓起且双指部位核验通过 |
| 62 | 043_phillips_screwdriver_yaw000_external | 仅握柄 | 同一 GraspGen 后端＋几何 NBV | False/False | 11.13s | 12 | 无接触 / 无接触；执行阶段：no_motion_plan_found |
| 63 | 043_phillips_screwdriver_yaw000_external | 仅握柄 | VGN＋部位区域 NBV | True/True | 19.46s | 26 | 握柄 / 握柄；实际抓起且双指部位核验通过 |
| 64 | 043_phillips_screwdriver_yaw000_external | 仅握柄 | 同一 GraspGen 后端＋接触信息 NBV | False/False | 10.93s | 12 | 无接触 / 无接触；执行阶段：no_motion_plan_found |
| 65 | 043_phillips_screwdriver_yaw000_external | 仅握柄 | GraspGen 部位引导采样＋部位区域 NBV | True/True | 18.10s | 12 | 握柄 / 握柄；实际抓起且双指部位核验通过 |
| 66 | 043_phillips_screwdriver_yaw000_external | 握柄以外的金属部分 | 同一 GraspGen 后端＋几何 NBV | False/False | 14.87s | 28 | 无接触 / 无接触；执行阶段：no_motion_plan_found |
| 67 | 043_phillips_screwdriver_yaw000_external | 握柄以外的金属部分 | GraspGen 普通采样＋部位区域 NBV | False/False | 14.31s | 28 | 无接触 / 无接触；执行阶段：no_motion_plan_found |
| 68 | 043_phillips_screwdriver_yaw000_external | 握柄以外的金属部分 | 同一 GraspGen 后端＋接触信息 NBV | False/False | 15.35s | 28 | 无接触 / 无接触；执行阶段：no_motion_plan_found |
| 69 | 043_phillips_screwdriver_yaw000_external | 握柄以外的金属部分 | VGN＋部位区域 NBV | False/False | 28.02s | 80 | 无接触 / 无接触；未找到稳定且可达的部位候选：maximum_observations |
| 70 | 043_phillips_screwdriver_yaw000_external | 握柄以外的金属部分 | GraspGen 部位引导采样＋部位区域 NBV | False/False | 17.55s | 28 | 无接触 / 无接触；执行阶段：no_motion_plan_found |
| 71 | 043_phillips_screwdriver_yaw090_external | 仅握柄 | VGN＋部位区域 NBV | True/True | 17.87s | 21 | 握柄 / 握柄；实际抓起且双指部位核验通过 |
| 72 | 043_phillips_screwdriver_yaw090_external | 仅握柄 | 同一 GraspGen 后端＋接触信息 NBV | True/True | 20.55s | 20 | 握柄 / 握柄；实际抓起且双指部位核验通过 |
| 73 | 043_phillips_screwdriver_yaw090_external | 仅握柄 | GraspGen 普通采样＋部位区域 NBV | False/False | 18.40s | 20 | 握柄 / 无接触；执行阶段：failed |
| 74 | 043_phillips_screwdriver_yaw090_external | 仅握柄 | 同一 GraspGen 后端＋几何 NBV | True/True | 19.06s | 20 | 握柄 / 握柄；实际抓起且双指部位核验通过 |
| 75 | 043_phillips_screwdriver_yaw090_external | 仅握柄 | GraspGen 部位引导采样＋部位区域 NBV | False/False | 20.42s | 20 | 握柄 / 无接触；执行阶段：failed |
| 76 | 043_phillips_screwdriver_yaw090_external | 握柄以外的金属部分 | GraspGen 普通采样＋部位区域 NBV | False/False | 10.03s | 12 | 无接触 / 无接触；执行阶段：no_motion_plan_found |
| 77 | 043_phillips_screwdriver_yaw090_external | 握柄以外的金属部分 | 同一 GraspGen 后端＋几何 NBV | False/False | 11.12s | 12 | 无接触 / 无接触；执行阶段：no_motion_plan_found |
| 78 | 043_phillips_screwdriver_yaw090_external | 握柄以外的金属部分 | 同一 GraspGen 后端＋接触信息 NBV | False/False | 20.06s | 20 | 无接触 / 无接触；执行阶段：succeeded |
| 79 | 043_phillips_screwdriver_yaw090_external | 握柄以外的金属部分 | GraspGen 部位引导采样＋部位区域 NBV | False/False | 11.33s | 12 | 无接触 / 无接触；执行阶段：no_motion_plan_found |
| 80 | 043_phillips_screwdriver_yaw090_external | 握柄以外的金属部分 | VGN＋部位区域 NBV | False/False | 27.55s | 80 | 无接触 / 无接触；未找到稳定且可达的部位候选：maximum_observations |

## 指标与边界

- 抓起：最终抬升超过 2 cm、最终两指接触、连续保持至少 30 个 60 Hz 物理帧。
- 部位成功：在上述条件上，结束前 0.5 s 的双指真实接触全部属于允许部位。距视觉表面超过 3 mm 的接触记为未确定。完整网格与物体位姿仅供此项离线核验。
- 帧数是融合/推理次数，不是不同相机角度；找到稳定候选即可停止，不要求看满 80 帧。
- 总时间包含观察、两种推理、候选筛选、视角评分/规划与抓取执行；不含重置及模型启动/暖机。
- 固定开发场景与重复运行用于诊断，没有未见实例泛化结论。初始物体状态、非预期接触、每次评分、候选历史和物理过程均保存在原始日志。
- 部位包围盒提议来自可见点云，不代表已经把隐藏部分补全。所有新候选仍必须获得已观察双侧接触证据；不能把预测区域当作已知空域。
