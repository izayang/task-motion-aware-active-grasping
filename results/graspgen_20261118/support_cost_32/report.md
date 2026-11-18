# GraspGen 与任务信息评分：实际机械臂闭环结果

每次运行都从初始遮挡观测出发，经真实相机运动、历史融合、候选生成、预抓取规划、接近、闭合和抬升。输入为当前及过去可见标签；不读取隐藏网格或目标真值位姿。所有 GraspGen 组共享候选接触代理、12 帧固定姿态复评分、0.8 阈值、IK、执行器、运动代价。VGN 行沿用 0.9 和原体素历史，属于完整抓取后端包比较，不能归因于网络权重一项。

VGN 仍在每帧做旁路推理以保留原 TSDF/记录链，GraspGen 组的候选和停止由 GraspGen 决定；其耗时计入所有组。物理碰撞一直开启。后续 complete/feedback 组检查完整接近和实际到位，不增加障碍物膨胀或未知空间门槛。nomap 组只取消抓取规划的环境碰撞地图，相机规划仍用观测地图，不得据此声称避障有效。具体执行与地图开关见 experiment_plan.json。

| 方法 | 抓起 | 严格部位任务成功 | 平均总时间 | 平均融合帧 | 平均视角决策 |
|---|---:|---:|---:|---:|---:|
| GraspGen 接触 NBV＋抓取规划不加环境地图 | 9/16 | 8/16 | 21.48 s | 19.8 | 1.8 |
| 接触 NBV＋观测桌面软代价 | 11/16 | 10/16 | 21.39 s | 18.8 | 1.3 |

## 逐次结果

| 次数 | 物体/朝向 | 部位 | 方法 | 抓起/部位 | 时间 | 帧数 | 实际接触与失败原因 |
|---:|---|---|---|---|---:|---:|---|
| 1 | 025_mug_yaw000_external | 仅杯柄 | GraspGen 接触 NBV＋抓取规划不加环境地图 | True/True | 20.22s | 25 | 杯柄 / 杯柄；实际抓起且双指部位核验通过 |
| 2 | 025_mug_yaw000_external | 仅杯柄 | 接触 NBV＋观测桌面软代价 | True/True | 17.57s | 24 | 杯柄 / 杯柄；实际抓起且双指部位核验通过 |
| 3 | 025_mug_yaw000_external | 杯身外壁＋内壁 | GraspGen 接触 NBV＋抓取规划不加环境地图 | True/False | 23.88s | 16 | 杯身外壁 / 杯柄、杯身外壁；抓起，但接触了不允许部位 |
| 4 | 025_mug_yaw000_external | 杯身外壁＋内壁 | 接触 NBV＋观测桌面软代价 | True/True | 22.22s | 13 | 杯身外壁 / 杯子内壁；实际抓起且双指部位核验通过 |
| 5 | 025_mug_yaw090_external | 仅杯柄 | 接触 NBV＋观测桌面软代价 | False/False | 15.91s | 24 | 无接触 / 无接触；执行阶段：approach_execution_failed |
| 6 | 025_mug_yaw090_external | 仅杯柄 | GraspGen 接触 NBV＋抓取规划不加环境地图 | True/True | 23.10s | 25 | 杯柄 / 杯柄；实际抓起且双指部位核验通过 |
| 7 | 025_mug_yaw090_external | 杯身外壁＋内壁 | 接触 NBV＋观测桌面软代价 | True/True | 21.51s | 12 | 杯身外壁、杯子内壁 / 杯身外壁；实际抓起且双指部位核验通过 |
| 8 | 025_mug_yaw090_external | 杯身外壁＋内壁 | GraspGen 接触 NBV＋抓取规划不加环境地图 | True/True | 20.95s | 12 | 杯子内壁 / 杯身外壁；实际抓起且双指部位核验通过 |
| 9 | 043_phillips_screwdriver_yaw000_external | 仅握柄 | 接触 NBV＋观测桌面软代价 | False/False | 21.56s | 13 | 握柄 / 握柄；执行阶段：grasp_pose_not_reached |
| 10 | 043_phillips_screwdriver_yaw000_external | 仅握柄 | GraspGen 接触 NBV＋抓取规划不加环境地图 | False/False | 15.61s | 12 | 无接触 / 无接触；执行阶段：approach_execution_failed |
| 11 | 043_phillips_screwdriver_yaw000_external | 握柄以外的金属部分 | 接触 NBV＋观测桌面软代价 | False/False | 23.57s | 24 | 无接触 / 无接触；执行阶段：grasp_pose_not_reached |
| 12 | 043_phillips_screwdriver_yaw000_external | 握柄以外的金属部分 | GraspGen 接触 NBV＋抓取规划不加环境地图 | True/True | 29.48s | 24 | 金属杆 / 金属杆；实际抓起且双指部位核验通过 |
| 13 | 043_phillips_screwdriver_yaw090_external | 仅握柄 | 接触 NBV＋观测桌面软代价 | True/True | 25.93s | 20 | 握柄 / 握柄；实际抓起且双指部位核验通过 |
| 14 | 043_phillips_screwdriver_yaw090_external | 仅握柄 | GraspGen 接触 NBV＋抓取规划不加环境地图 | False/False | 23.92s | 24 | 无接触 / 无接触；执行阶段：approach_execution_failed |
| 15 | 043_phillips_screwdriver_yaw090_external | 握柄以外的金属部分 | 接触 NBV＋观测桌面软代价 | True/True | 23.46s | 18 | 金属杆 / 金属杆；实际抓起且双指部位核验通过 |
| 16 | 043_phillips_screwdriver_yaw090_external | 握柄以外的金属部分 | GraspGen 接触 NBV＋抓取规划不加环境地图 | False/False | 14.98s | 12 | 无接触 / 无接触；执行阶段：approach_execution_failed |
| 17 | 025_mug_yaw000_external | 仅杯柄 | GraspGen 接触 NBV＋抓取规划不加环境地图 | True/True | 20.01s | 28 | 杯柄 / 杯柄；实际抓起且双指部位核验通过 |
| 18 | 025_mug_yaw000_external | 仅杯柄 | 接触 NBV＋观测桌面软代价 | True/True | 17.40s | 24 | 杯柄 / 杯柄；实际抓起且双指部位核验通过 |
| 19 | 025_mug_yaw000_external | 杯身外壁＋内壁 | GraspGen 接触 NBV＋抓取规划不加环境地图 | True/True | 25.65s | 16 | 杯身外壁 / 杯子内壁；实际抓起且双指部位核验通过 |
| 20 | 025_mug_yaw000_external | 杯身外壁＋内壁 | 接触 NBV＋观测桌面软代价 | True/False | 19.72s | 12 | 未确定（距视觉表面超过3mm） / 杯身外壁；抓起，但实际部位未确定 |
| 21 | 025_mug_yaw090_external | 仅杯柄 | 接触 NBV＋观测桌面软代价 | True/True | 21.78s | 26 | 杯柄 / 杯柄；实际抓起且双指部位核验通过 |
| 22 | 025_mug_yaw090_external | 仅杯柄 | GraspGen 接触 NBV＋抓取规划不加环境地图 | False/False | 16.77s | 27 | 无接触 / 无接触；执行阶段：approach_execution_failed |
| 23 | 025_mug_yaw090_external | 杯身外壁＋内壁 | 接触 NBV＋观测桌面软代价 | True/True | 19.50s | 12 | 杯子内壁 / 杯身外壁；实际抓起且双指部位核验通过 |
| 24 | 025_mug_yaw090_external | 杯身外壁＋内壁 | GraspGen 接触 NBV＋抓取规划不加环境地图 | True/True | 19.70s | 12 | 杯子内壁 / 杯身外壁；实际抓起且双指部位核验通过 |
| 25 | 043_phillips_screwdriver_yaw000_external | 仅握柄 | GraspGen 接触 NBV＋抓取规划不加环境地图 | False/False | 14.94s | 12 | 无接触 / 无接触；执行阶段：approach_execution_failed |
| 26 | 043_phillips_screwdriver_yaw000_external | 仅握柄 | 接触 NBV＋观测桌面软代价 | True/True | 21.77s | 15 | 握柄 / 握柄；实际抓起且双指部位核验通过 |
| 27 | 043_phillips_screwdriver_yaw000_external | 握柄以外的金属部分 | 接触 NBV＋观测桌面软代价 | False/False | 23.70s | 24 | 无接触 / 无接触；执行阶段：grasp_pose_not_reached |
| 28 | 043_phillips_screwdriver_yaw000_external | 握柄以外的金属部分 | GraspGen 接触 NBV＋抓取规划不加环境地图 | True/True | 28.31s | 28 | 金属杆 / 金属杆；实际抓起且双指部位核验通过 |
| 29 | 043_phillips_screwdriver_yaw090_external | 仅握柄 | GraspGen 接触 NBV＋抓取规划不加环境地图 | False/False | 20.86s | 20 | 握柄 / 无接触；执行阶段：grasp_pose_not_reached |
| 30 | 043_phillips_screwdriver_yaw090_external | 仅握柄 | 接触 NBV＋观测桌面软代价 | True/True | 25.73s | 20 | 握柄 / 握柄；实际抓起且双指部位核验通过 |
| 31 | 043_phillips_screwdriver_yaw090_external | 握柄以外的金属部分 | 接触 NBV＋观测桌面软代价 | False/False | 20.97s | 20 | 无接触 / 无接触；执行阶段：retreat_execution_failed |
| 32 | 043_phillips_screwdriver_yaw090_external | 握柄以外的金属部分 | GraspGen 接触 NBV＋抓取规划不加环境地图 | False/False | 25.26s | 24 | 无接触 / 无接触；执行阶段：approach_execution_failed |

## 指标与边界

- 抓起：最终抬升超过 2 cm、最终两指接触、连续保持至少 30 个 60 Hz 物理帧。
- 部位成功：在上述条件上，结束前 0.5 s 的双指真实接触全部属于允许部位。距视觉表面超过 3 mm 的接触记为未确定。完整网格与物体位姿仅供此项离线核验。
- 帧数是融合/推理次数，不是不同相机角度；找到稳定候选即可停止，不要求看满 80 帧。
- 总时间包含观察、两种推理、候选筛选、视角评分/规划与抓取执行；不含重置及模型启动/暖机。
- 固定开发场景与重复运行用于诊断，没有未见实例泛化结论。初始物体状态、非预期接触、每次评分、候选历史和物理过程均保存在原始日志。
- 部位包围盒提议来自可见点云，不代表已经把隐藏部分补全。所有新候选仍必须获得已观察双侧接触证据；不能把预测区域当作已知空域。
