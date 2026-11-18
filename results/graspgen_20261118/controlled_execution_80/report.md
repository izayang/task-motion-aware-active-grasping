# GraspGen 与任务信息评分：实际机械臂闭环结果

每次运行都从初始遮挡观测出发，经真实相机运动、历史融合、候选生成、预抓取规划、接近、闭合和抬升。输入为当前及过去可见标签；不读取隐藏网格或目标真值位姿。所有 GraspGen 组共享候选接触代理、12 帧固定姿态复评分、0.8 阈值、IK、执行器、运动代价。VGN 行沿用 0.9 和原体素历史，属于完整抓取后端包比较，不能归因于网络权重一项。

VGN 仍在每帧做旁路推理以保留原 TSDF/记录链，GraspGen 组的候选和停止由 GraspGen 决定；其耗时计入所有组。物理碰撞一直开启。后续 complete/feedback 组检查完整接近和实际到位，不增加障碍物膨胀或未知空间门槛。nomap 组只取消抓取规划的环境碰撞地图，相机规划仍用观测地图，不得据此声称避障有效。具体执行与地图开关见 experiment_plan.json。

| 方法 | 抓起 | 严格部位任务成功 | 平均总时间 | 平均融合帧 | 平均视角决策 |
|---|---:|---:|---:|---:|---:|
| VGN 部位区域 NBV＋相同执行设置 | 5/16 | 4/16 | 24.65 s | 57.5 | 3.1 |
| 接触假设验证 NBV＋相同执行设置 | 7/16 | 6/16 | 19.99 s | 18.4 | 1.5 |
| 接触 NBV＋完整接近规划反馈 | 7/16 | 4/16 | 69.53 s | 40.8 | 4.1 |
| GraspGen 部位区域 NBV＋相同执行设置 | 8/16 | 6/16 | 20.92 s | 19.6 | 1.6 |
| GraspGen 接触 NBV＋抓取规划不加环境地图 | 9/16 | 7/16 | 20.86 s | 19.7 | 1.7 |

## 逐次结果

| 次数 | 物体/朝向 | 部位 | 方法 | 抓起/部位 | 时间 | 帧数 | 实际接触与失败原因 |
|---:|---|---|---|---|---:|---:|---|
| 1 | 025_mug_yaw000_external | 仅杯柄 | VGN 部位区域 NBV＋相同执行设置 | False/False | 29.43s | 80 | 无接触 / 无接触；未找到稳定且可达的部位候选：maximum_observations |
| 2 | 025_mug_yaw000_external | 仅杯柄 | 接触假设验证 NBV＋相同执行设置 | True/True | 21.34s | 29 | 杯柄 / 杯柄；实际抓起且双指部位核验通过 |
| 3 | 025_mug_yaw000_external | 仅杯柄 | 接触 NBV＋完整接近规划反馈 | True/True | 17.83s | 24 | 杯柄 / 杯柄；实际抓起且双指部位核验通过 |
| 4 | 025_mug_yaw000_external | 仅杯柄 | GraspGen 部位区域 NBV＋相同执行设置 | True/True | 20.49s | 28 | 杯柄 / 杯柄；实际抓起且双指部位核验通过 |
| 5 | 025_mug_yaw000_external | 仅杯柄 | GraspGen 接触 NBV＋抓取规划不加环境地图 | True/True | 25.28s | 40 | 杯柄 / 杯柄；实际抓起且双指部位核验通过 |
| 6 | 025_mug_yaw000_external | 杯身外壁＋内壁 | VGN 部位区域 NBV＋相同执行设置 | False/False | 26.52s | 80 | 无接触 / 无接触；未找到稳定且可达的部位候选：maximum_observations |
| 7 | 025_mug_yaw000_external | 杯身外壁＋内壁 | 接触假设验证 NBV＋相同执行设置 | False/False | 22.23s | 12 | 无接触 / 无接触；执行阶段：failed |
| 8 | 025_mug_yaw000_external | 杯身外壁＋内壁 | GraspGen 接触 NBV＋抓取规划不加环境地图 | True/True | 22.02s | 14 | 杯身外壁 / 杯子内壁；实际抓起且双指部位核验通过 |
| 9 | 025_mug_yaw000_external | 杯身外壁＋内壁 | GraspGen 部位区域 NBV＋相同执行设置 | True/False | 24.10s | 16 | 杯柄、杯身外壁 / 杯身外壁、杯子内壁；抓起，但接触了不允许部位 |
| 10 | 025_mug_yaw000_external | 杯身外壁＋内壁 | 接触 NBV＋完整接近规划反馈 | True/False | 28.85s | 20 | 未确定（距视觉表面超过3mm） / 杯身外壁；抓起，但实际部位未确定 |
| 11 | 025_mug_yaw090_external | 仅杯柄 | GraspGen 部位区域 NBV＋相同执行设置 | True/True | 23.71s | 30 | 杯柄 / 杯柄；实际抓起且双指部位核验通过 |
| 12 | 025_mug_yaw090_external | 仅杯柄 | 接触假设验证 NBV＋相同执行设置 | True/True | 22.37s | 32 | 杯柄 / 杯柄；实际抓起且双指部位核验通过 |
| 13 | 025_mug_yaw090_external | 仅杯柄 | GraspGen 接触 NBV＋抓取规划不加环境地图 | False/False | 18.29s | 27 | 无接触 / 无接触；执行阶段：approach_execution_failed |
| 14 | 025_mug_yaw090_external | 仅杯柄 | 接触 NBV＋完整接近规划反馈 | False/False | 40.86s | 80 | 无接触 / 无接触；规划反馈后仍未找到可执行部位候选：maximum_observations |
| 15 | 025_mug_yaw090_external | 仅杯柄 | VGN 部位区域 NBV＋相同执行设置 | False/False | 25.44s | 80 | 无接触 / 无接触；未找到稳定且可达的部位候选：maximum_observations |
| 16 | 025_mug_yaw090_external | 杯身外壁＋内壁 | GraspGen 接触 NBV＋抓取规划不加环境地图 | True/False | 19.39s | 12 | 杯身外壁 / 未确定（距视觉表面超过3mm）；抓起，但实际部位未确定 |
| 17 | 025_mug_yaw090_external | 杯身外壁＋内壁 | 接触 NBV＋完整接近规划反馈 | True/False | 97.80s | 33 | 杯身外壁 / 未确定（距视觉表面超过3mm）、杯身外壁；抓起，但实际部位未确定 |
| 18 | 025_mug_yaw090_external | 杯身外壁＋内壁 | VGN 部位区域 NBV＋相同执行设置 | False/False | 20.99s | 33 | 无接触 / 杯身外壁；执行阶段：failed |
| 19 | 025_mug_yaw090_external | 杯身外壁＋内壁 | GraspGen 部位区域 NBV＋相同执行设置 | True/True | 23.38s | 12 | 杯子内壁 / 杯身外壁；实际抓起且双指部位核验通过 |
| 20 | 025_mug_yaw090_external | 杯身外壁＋内壁 | 接触假设验证 NBV＋相同执行设置 | True/True | 22.09s | 12 | 杯子内壁 / 杯身外壁；实际抓起且双指部位核验通过 |
| 21 | 043_phillips_screwdriver_yaw000_external | 仅握柄 | 接触 NBV＋完整接近规划反馈 | False/False | 15.39s | 12 | 无接触 / 无接触；执行阶段：grasp_pose_not_reached |
| 22 | 043_phillips_screwdriver_yaw000_external | 仅握柄 | GraspGen 接触 NBV＋抓取规划不加环境地图 | False/False | 15.30s | 12 | 无接触 / 无接触；执行阶段：grasp_pose_not_reached |
| 23 | 043_phillips_screwdriver_yaw000_external | 仅握柄 | 接触假设验证 NBV＋相同执行设置 | False/False | 13.98s | 12 | 无接触 / 无接触；执行阶段：approach_execution_failed |
| 24 | 043_phillips_screwdriver_yaw000_external | 仅握柄 | VGN 部位区域 NBV＋相同执行设置 | True/True | 19.76s | 27 | 握柄 / 握柄；实际抓起且双指部位核验通过 |
| 25 | 043_phillips_screwdriver_yaw000_external | 仅握柄 | GraspGen 部位区域 NBV＋相同执行设置 | False/False | 15.59s | 12 | 无接触 / 无接触；执行阶段：approach_execution_failed |
| 26 | 043_phillips_screwdriver_yaw000_external | 握柄以外的金属部分 | GraspGen 接触 NBV＋抓取规划不加环境地图 | True/True | 28.46s | 24 | 金属杆 / 金属杆；实际抓起且双指部位核验通过 |
| 27 | 043_phillips_screwdriver_yaw000_external | 握柄以外的金属部分 | 接触 NBV＋完整接近规划反馈 | False/False | 146.56s | 74 | 无接触 / 无接触；规划反馈后仍未找到可执行部位候选：maximum_decisions |
| 28 | 043_phillips_screwdriver_yaw000_external | 握柄以外的金属部分 | VGN 部位区域 NBV＋相同执行设置 | False/False | 27.87s | 80 | 无接触 / 无接触；未找到稳定且可达的部位候选：maximum_observations |
| 29 | 043_phillips_screwdriver_yaw000_external | 握柄以外的金属部分 | 接触假设验证 NBV＋相同执行设置 | False/False | 16.21s | 18 | 无接触 / 无接触；执行阶段：approach_execution_failed |
| 30 | 043_phillips_screwdriver_yaw000_external | 握柄以外的金属部分 | GraspGen 部位区域 NBV＋相同执行设置 | False/False | 22.60s | 24 | 无接触 / 无接触；执行阶段：grasp_pose_not_reached |
| 31 | 043_phillips_screwdriver_yaw090_external | 仅握柄 | 接触假设验证 NBV＋相同执行设置 | False/False | 22.59s | 20 | 握柄 / 握柄；执行阶段：grasp_pose_not_reached |
| 32 | 043_phillips_screwdriver_yaw090_external | 仅握柄 | VGN 部位区域 NBV＋相同执行设置 | True/True | 17.94s | 21 | 握柄 / 握柄；实际抓起且双指部位核验通过 |
| 33 | 043_phillips_screwdriver_yaw090_external | 仅握柄 | 接触 NBV＋完整接近规划反馈 | True/True | 35.51s | 20 | 握柄 / 握柄；实际抓起且双指部位核验通过 |
| 34 | 043_phillips_screwdriver_yaw090_external | 仅握柄 | GraspGen 部位区域 NBV＋相同执行设置 | False/False | 26.18s | 24 | 金属杆 / 无接触；执行阶段：approach_execution_failed |
| 35 | 043_phillips_screwdriver_yaw090_external | 仅握柄 | GraspGen 接触 NBV＋抓取规划不加环境地图 | False/False | 23.33s | 20 | 无接触 / 无接触；执行阶段：approach_execution_failed |
| 36 | 043_phillips_screwdriver_yaw090_external | 握柄以外的金属部分 | GraspGen 接触 NBV＋抓取规划不加环境地图 | False/False | 15.55s | 12 | 无接触 / 无接触；执行阶段：approach_execution_failed |
| 37 | 043_phillips_screwdriver_yaw090_external | 握柄以外的金属部分 | GraspGen 部位区域 NBV＋相同执行设置 | False/False | 15.59s | 15 | 无接触 / 无接触；执行阶段：approach_execution_failed |
| 38 | 043_phillips_screwdriver_yaw090_external | 握柄以外的金属部分 | 接触 NBV＋完整接近规划反馈 | False/False | 162.89s | 62 | 无接触 / 无接触；规划反馈后仍未找到可执行部位候选：maximum_decisions |
| 39 | 043_phillips_screwdriver_yaw090_external | 握柄以外的金属部分 | VGN 部位区域 NBV＋相同执行设置 | False/False | 29.77s | 80 | 无接触 / 无接触；未找到稳定且可达的部位候选：maximum_observations |
| 40 | 043_phillips_screwdriver_yaw090_external | 握柄以外的金属部分 | 接触假设验证 NBV＋相同执行设置 | False/False | 14.34s | 12 | 无接触 / 无接触；执行阶段：approach_execution_failed |
| 41 | 025_mug_yaw000_external | 仅杯柄 | GraspGen 接触 NBV＋抓取规划不加环境地图 | True/True | 21.47s | 32 | 杯柄 / 杯柄；实际抓起且双指部位核验通过 |
| 42 | 025_mug_yaw000_external | 仅杯柄 | VGN 部位区域 NBV＋相同执行设置 | False/False | 29.26s | 80 | 无接触 / 无接触；未找到稳定且可达的部位候选：maximum_observations |
| 43 | 025_mug_yaw000_external | 仅杯柄 | GraspGen 部位区域 NBV＋相同执行设置 | True/True | 20.64s | 28 | 杯柄 / 杯柄；实际抓起且双指部位核验通过 |
| 44 | 025_mug_yaw000_external | 仅杯柄 | 接触 NBV＋完整接近规划反馈 | True/True | 21.80s | 32 | 杯柄 / 杯柄；实际抓起且双指部位核验通过 |
| 45 | 025_mug_yaw000_external | 仅杯柄 | 接触假设验证 NBV＋相同执行设置 | True/False | 17.79s | 24 | 杯柄、杯身外壁 / 杯柄；抓起，但接触了不允许部位 |
| 46 | 025_mug_yaw000_external | 杯身外壁＋内壁 | GraspGen 接触 NBV＋抓取规划不加环境地图 | True/False | 24.39s | 16 | 未确定（距视觉表面超过3mm）、杯身外壁 / 杯柄、杯身外壁；抓起，但实际部位未确定 |
| 47 | 025_mug_yaw000_external | 杯身外壁＋内壁 | GraspGen 部位区域 NBV＋相同执行设置 | True/True | 29.15s | 20 | 杯身外壁 / 杯子内壁；实际抓起且双指部位核验通过 |
| 48 | 025_mug_yaw000_external | 杯身外壁＋内壁 | 接触假设验证 NBV＋相同执行设置 | True/True | 21.14s | 12 | 杯身外壁 / 杯子内壁；实际抓起且双指部位核验通过 |
| 49 | 025_mug_yaw000_external | 杯身外壁＋内壁 | VGN 部位区域 NBV＋相同执行设置 | False/False | 23.42s | 40 | 无接触 / 杯身外壁；执行阶段：failed |
| 50 | 025_mug_yaw000_external | 杯身外壁＋内壁 | 接触 NBV＋完整接近规划反馈 | True/True | 33.13s | 20 | 杯身外壁 / 杯子内壁；实际抓起且双指部位核验通过 |
| 51 | 025_mug_yaw090_external | 仅杯柄 | GraspGen 部位区域 NBV＋相同执行设置 | False/False | 16.17s | 24 | 无接触 / 无接触；执行阶段：approach_execution_failed |
| 52 | 025_mug_yaw090_external | 仅杯柄 | VGN 部位区域 NBV＋相同执行设置 | False/False | 25.15s | 80 | 无接触 / 无接触；未找到稳定且可达的部位候选：maximum_observations |
| 53 | 025_mug_yaw090_external | 仅杯柄 | GraspGen 接触 NBV＋抓取规划不加环境地图 | False/False | 14.82s | 22 | 无接触 / 无接触；执行阶段：approach_execution_failed |
| 54 | 025_mug_yaw090_external | 仅杯柄 | 接触 NBV＋完整接近规划反馈 | False/False | 65.39s | 80 | 无接触 / 无接触；规划反馈后仍未找到可执行部位候选：maximum_observations |
| 55 | 025_mug_yaw090_external | 仅杯柄 | 接触假设验证 NBV＋相同执行设置 | True/True | 20.81s | 24 | 杯柄 / 杯柄；实际抓起且双指部位核验通过 |
| 56 | 025_mug_yaw090_external | 杯身外壁＋内壁 | 接触假设验证 NBV＋相同执行设置 | False/False | 19.30s | 12 | 无接触 / 无接触；执行阶段：approach_execution_failed |
| 57 | 025_mug_yaw090_external | 杯身外壁＋内壁 | GraspGen 接触 NBV＋抓取规划不加环境地图 | True/True | 19.14s | 12 | 杯子内壁 / 杯身外壁；实际抓起且双指部位核验通过 |
| 58 | 025_mug_yaw090_external | 杯身外壁＋内壁 | VGN 部位区域 NBV＋相同执行设置 | True/False | 21.53s | 32 | 未确定（距视觉表面超过3mm）、杯身外壁 / 杯身外壁；抓起，但实际部位未确定 |
| 59 | 025_mug_yaw090_external | 杯身外壁＋内壁 | GraspGen 部位区域 NBV＋相同执行设置 | True/False | 19.65s | 12 | 杯身外壁 / 未确定（距视觉表面超过3mm）；抓起，但实际部位未确定 |
| 60 | 025_mug_yaw090_external | 杯身外壁＋内壁 | 接触 NBV＋完整接近规划反馈 | True/False | 57.78s | 22 | 杯身外壁 / 未确定（距视觉表面超过3mm）、杯子内壁；抓起，但实际部位未确定 |
| 61 | 043_phillips_screwdriver_yaw000_external | 仅握柄 | 接触假设验证 NBV＋相同执行设置 | False/False | 15.40s | 12 | 无接触 / 无接触；执行阶段：approach_execution_failed |
| 62 | 043_phillips_screwdriver_yaw000_external | 仅握柄 | 接触 NBV＋完整接近规划反馈 | False/False | 25.32s | 12 | 无接触 / 握柄；执行阶段：grasp_pose_not_reached |
| 63 | 043_phillips_screwdriver_yaw000_external | 仅握柄 | GraspGen 接触 NBV＋抓取规划不加环境地图 | True/True | 19.39s | 12 | 握柄 / 握柄；实际抓起且双指部位核验通过 |
| 64 | 043_phillips_screwdriver_yaw000_external | 仅握柄 | VGN 部位区域 NBV＋相同执行设置 | True/True | 21.52s | 26 | 握柄 / 握柄；实际抓起且双指部位核验通过 |
| 65 | 043_phillips_screwdriver_yaw000_external | 仅握柄 | GraspGen 部位区域 NBV＋相同执行设置 | False/False | 15.03s | 12 | 无接触 / 握柄；执行阶段：grasp_pose_not_reached |
| 66 | 043_phillips_screwdriver_yaw000_external | 握柄以外的金属部分 | 接触 NBV＋完整接近规划反馈 | False/False | 185.68s | 80 | 无接触 / 无接触；执行阶段：grasp_pose_not_reached |
| 67 | 043_phillips_screwdriver_yaw000_external | 握柄以外的金属部分 | 接触假设验证 NBV＋相同执行设置 | True/True | 27.15s | 28 | 金属杆 / 金属杆；实际抓起且双指部位核验通过 |
| 68 | 043_phillips_screwdriver_yaw000_external | 握柄以外的金属部分 | GraspGen 接触 NBV＋抓取规划不加环境地图 | True/True | 28.17s | 24 | 金属杆 / 金属杆；实际抓起且双指部位核验通过 |
| 69 | 043_phillips_screwdriver_yaw000_external | 握柄以外的金属部分 | VGN 部位区域 NBV＋相同执行设置 | False/False | 29.72s | 80 | 无接触 / 无接触；未找到稳定且可达的部位候选：maximum_observations |
| 70 | 043_phillips_screwdriver_yaw000_external | 握柄以外的金属部分 | GraspGen 部位区域 NBV＋相同执行设置 | True/True | 27.65s | 24 | 金属杆 / 金属杆；实际抓起且双指部位核验通过 |
| 71 | 043_phillips_screwdriver_yaw090_external | 仅握柄 | GraspGen 部位区域 NBV＋相同执行设置 | False/False | 20.22s | 20 | 无接触 / 无接触；执行阶段：approach_execution_failed |
| 72 | 043_phillips_screwdriver_yaw090_external | 仅握柄 | VGN 部位区域 NBV＋相同执行设置 | True/True | 18.15s | 21 | 握柄 / 握柄；实际抓起且双指部位核验通过 |
| 73 | 043_phillips_screwdriver_yaw090_external | 仅握柄 | 接触假设验证 NBV＋相同执行设置 | False/False | 20.23s | 20 | 无接触 / 无接触；执行阶段：approach_execution_failed |
| 74 | 043_phillips_screwdriver_yaw090_external | 仅握柄 | 接触 NBV＋完整接近规划反馈 | False/False | 30.84s | 20 | 无接触 / 握柄；执行阶段：grasp_pose_not_reached |
| 75 | 043_phillips_screwdriver_yaw090_external | 仅握柄 | GraspGen 接触 NBV＋抓取规划不加环境地图 | False/False | 20.98s | 20 | 握柄 / 无接触；执行阶段：approach_execution_failed |
| 76 | 043_phillips_screwdriver_yaw090_external | 握柄以外的金属部分 | 接触假设验证 NBV＋相同执行设置 | False/False | 22.93s | 16 | 无接触 / 无接触；执行阶段：approach_execution_failed |
| 77 | 043_phillips_screwdriver_yaw090_external | 握柄以外的金属部分 | GraspGen 接触 NBV＋抓取规划不加环境地图 | False/False | 17.72s | 16 | 无接触 / 无接触；执行阶段：approach_execution_failed |
| 78 | 043_phillips_screwdriver_yaw090_external | 握柄以外的金属部分 | 接触 NBV＋完整接近规划反馈 | False/False | 146.84s | 62 | 无接触 / 无接触；规划反馈后仍未找到可执行部位候选：maximum_decisions |
| 79 | 043_phillips_screwdriver_yaw090_external | 握柄以外的金属部分 | VGN 部位区域 NBV＋相同执行设置 | False/False | 27.91s | 80 | 无接触 / 无接触；未找到稳定且可达的部位候选：maximum_observations |
| 80 | 043_phillips_screwdriver_yaw090_external | 握柄以外的金属部分 | GraspGen 部位区域 NBV＋相同执行设置 | False/False | 14.52s | 12 | 无接触 / 无接触；执行阶段：approach_execution_failed |

## 指标与边界

- 抓起：最终抬升超过 2 cm、最终两指接触、连续保持至少 30 个 60 Hz 物理帧。
- 部位成功：在上述条件上，结束前 0.5 s 的双指真实接触全部属于允许部位。距视觉表面超过 3 mm 的接触记为未确定。完整网格与物体位姿仅供此项离线核验。
- 帧数是融合/推理次数，不是不同相机角度；找到稳定候选即可停止，不要求看满 80 帧。
- 总时间包含观察、两种推理、候选筛选、视角评分/规划与抓取执行；不含重置及模型启动/暖机。
- 固定开发场景与重复运行用于诊断，没有未见实例泛化结论。初始物体状态、非预期接触、每次评分、候选历史和物理过程均保存在原始日志。
- 部位包围盒提议来自可见点云，不代表已经把隐藏部分补全。所有新候选仍必须获得已观察双侧接触证据；不能把预测区域当作已知空域。
