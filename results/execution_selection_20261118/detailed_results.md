# 2026-11-18：执行候选选择的 54 次配对对照

三组共享固定桌面先验、累计可见遮挡物地图、部位任务、抓取网络、视角评分、相机运动代价、执行速度和成功规则。这里只比较开发版内部的执行候选选择，不是原版 ActiveGrasp 论文基线对照。

| 方法 | 抓起 | 指定部位成功 | 平均总耗时 | 中位数 | 90%分位 | 平均候选检查时间 |
|---|---:|---:|---:|---:|---:|---:|
| 现有版本：首个可行抓法 | 13/18 | 13/18 | 31.11s | 24.44s | 53.26s | 7.10s |
| 失败后开放稳定备选、减少重复尝试 | 13/18 | 13/18 | 39.95s | 20.58s | 113.13s | 14.79s |
| 同一候选池中选择预计动作更短的抓法 | 13/18 | 13/18 | 36.01s | 23.56s | 61.46s | 10.23s |

总耗时包含失败尝试和额外比较，失败试验也计入均值；不包括重置、模型加载和暖机。融合帧数不是独立观察位置数。

| 方法 | 20秒内完成 | 30秒内完成 | 45秒内完成 | 60秒内完成 | 融合帧均值 | 路径检查总数 |
|---|---:|---:|---:|---:|---:|---:|
| 现有版本：首个可行抓法 | 4 | 9 | 11 | 13 | 33.7 | 51 |
| 失败后开放稳定备选、减少重复尝试 | 8 | 11 | 12 | 13 | 33.2 | 90 |
| 同一候选池中选择预计动作更短的抓法 | 7 | 9 | 11 | 12 | 36.7 | 71 |

## 配对结果

| 相对现有版本 | 双方成功 | 新版独有成功 | 现有独有成功 | 双方成功时平均时间变化 |
|---|---:|---:|---:|---:|
| 失败后开放稳定备选、减少重复尝试 | 11 | 2 | 2 | -5.65s |
| 同一候选池中选择预计动作更短的抓法 | 12 | 1 | 1 | +4.07s |

## 逐次结果

| 编号 | 场景 | 任务 | 组别 | 抓起/部位成功 | 总秒数 | 路径检查次数/秒数 | 结果 |
|---:|---|---|---|---|---:|---|---|
| 1 | 025_mug_yaw000_external | 仅杯柄 | baseline | True/True | 21.30 | 1 / 1.20 | 实际抓起且本批部位核验通过 |
| 2 | 025_mug_yaw000_external | 仅杯柄 | recovery | True/True | 19.70 | 1 / 1.14 | 实际抓起且本批部位核验通过 |
| 3 | 025_mug_yaw000_external | 仅杯柄 | duration | True/True | 19.98 | 1 / 1.15 | 实际抓起且本批部位核验通过 |
| 4 | 025_mug_yaw000_external | 仅杯身外壁 | recovery | True/True | 19.96 | 1 / 1.15 | 实际抓起且本批部位核验通过 |
| 5 | 025_mug_yaw000_external | 仅杯身外壁 | duration | True/True | 19.90 | 1 / 1.15 | 实际抓起且本批部位核验通过 |
| 6 | 025_mug_yaw000_external | 仅杯身外壁 | baseline | True/True | 19.53 | 1 / 1.18 | 实际抓起且本批部位核验通过 |
| 7 | 025_mug_yaw000_external | 杯身外壁＋内壁 | duration | True/True | 20.31 | 3 / 2.25 | 实际抓起且本批部位核验通过 |
| 8 | 025_mug_yaw000_external | 杯身外壁＋内壁 | baseline | True/True | 19.17 | 1 / 1.15 | 实际抓起且本批部位核验通过 |
| 9 | 025_mug_yaw000_external | 杯身外壁＋内壁 | recovery | True/True | 17.36 | 1 / 1.10 | 实际抓起且本批部位核验通过 |
| 10 | 025_mug_yaw090_external | 仅杯柄 | baseline | False/False | 30.50 | 1 / 4.16 | 规划反馈后仍未找到可执行部位候选：maximum_observations |
| 11 | 025_mug_yaw090_external | 仅杯柄 | recovery | False/False | 53.82 | 6 / 24.61 | 规划反馈后仍未找到可执行部位候选：maximum_observations |
| 12 | 025_mug_yaw090_external | 仅杯柄 | duration | False/False | 43.87 | 4 / 16.51 | 规划反馈后仍未找到可执行部位候选：maximum_observations |
| 13 | 025_mug_yaw090_external | 仅杯身外壁 | recovery | True/True | 25.53 | 2 / 5.25 | 实际抓起且本批部位核验通过 |
| 14 | 025_mug_yaw090_external | 仅杯身外壁 | duration | True/True | 16.83 | 1 / 1.14 | 实际抓起且本批部位核验通过 |
| 15 | 025_mug_yaw090_external | 仅杯身外壁 | baseline | True/True | 29.89 | 3 / 9.40 | 实际抓起且本批部位核验通过 |
| 16 | 025_mug_yaw090_external | 杯身外壁＋内壁 | duration | True/True | 18.46 | 1 / 1.15 | 实际抓起且本批部位核验通过 |
| 17 | 025_mug_yaw090_external | 杯身外壁＋内壁 | baseline | True/True | 35.52 | 2 / 5.31 | 实际抓起且本批部位核验通过 |
| 18 | 025_mug_yaw090_external | 杯身外壁＋内壁 | recovery | True/True | 19.80 | 1 / 1.14 | 实际抓起且本批部位核验通过 |
| 19 | 043_phillips_screwdriver_yaw000_external | 仅握柄 | baseline | True/True | 21.23 | 2 / 5.21 | 实际抓起且本批部位核验通过 |
| 20 | 043_phillips_screwdriver_yaw000_external | 仅握柄 | recovery | True/True | 16.86 | 1 / 1.11 | 实际抓起且本批部位核验通过 |
| 21 | 043_phillips_screwdriver_yaw000_external | 仅握柄 | duration | True/True | 16.24 | 1 / 1.10 | 实际抓起且本批部位核验通过 |
| 22 | 043_phillips_screwdriver_yaw000_external | 握柄以外的金属部分 | recovery | True/True | 39.12 | 4 / 4.65 | 实际抓起且本批部位核验通过 |
| 23 | 043_phillips_screwdriver_yaw000_external | 握柄以外的金属部分 | duration | False/False | 47.72 | 10 / 17.51 | 规划反馈后仍未找到可执行部位候选：maximum_observations |
| 24 | 043_phillips_screwdriver_yaw000_external | 握柄以外的金属部分 | baseline | False/False | 53.31 | 11 / 19.09 | 规划反馈后仍未找到可执行部位候选：maximum_observations |
| 25 | 043_phillips_screwdriver_yaw090_external | 仅握柄 | duration | True/True | 26.81 | 3 / 9.38 | 实际抓起且本批部位核验通过 |
| 26 | 043_phillips_screwdriver_yaw090_external | 仅握柄 | baseline | True/True | 27.58 | 1 / 1.11 | 实际抓起且本批部位核验通过 |
| 27 | 043_phillips_screwdriver_yaw090_external | 仅握柄 | recovery | True/True | 22.53 | 3 / 3.44 | 实际抓起且本批部位核验通过 |
| 28 | 043_phillips_screwdriver_yaw090_external | 握柄以外的金属部分 | baseline | False/False | 78.41 | 10 / 41.02 | 规划反馈后仍未找到可执行部位候选：maximum_observations |
| 29 | 043_phillips_screwdriver_yaw090_external | 握柄以外的金属部分 | recovery | False/False | 118.05 | 20 / 82.03 | 规划反馈后仍未找到可执行部位候选：maximum_observations |
| 30 | 043_phillips_screwdriver_yaw090_external | 握柄以外的金属部分 | duration | False/False | 72.94 | 9 / 37.11 | 规划反馈后仍未找到可执行部位候选：maximum_observations |
| 31 | polyhaven_wooden_spoon_yaw000_external | 仅勺柄 | recovery | True/True | 53.27 | 3 / 9.39 | 实际抓起且本批部位核验通过 |
| 32 | polyhaven_wooden_spoon_yaw000_external | 仅勺柄 | duration | True/True | 127.16 | 19 / 63.16 | 实际抓起且本批部位核验通过 |
| 33 | polyhaven_wooden_spoon_yaw000_external | 仅勺柄 | baseline | True/True | 53.24 | 7 / 19.97 | 实际抓起且本批部位核验通过 |
| 34 | polyhaven_wooden_spoon_yaw000_external | 仅勺头 | duration | False/False | 16.25 | 1 / 1.19 | 执行阶段：grasp_pose_not_reached |
| 35 | polyhaven_wooden_spoon_yaw000_external | 仅勺头 | baseline | False/False | 15.00 | 1 / 1.15 | 执行阶段：grasp_pose_not_reached |
| 36 | polyhaven_wooden_spoon_yaw000_external | 仅勺头 | recovery | False/False | 15.69 | 1 / 1.15 | 执行阶段：grasp_pose_not_reached |
| 37 | polyhaven_wooden_spoon_yaw090_external | 仅勺柄 | baseline | True/True | 33.81 | 1 / 1.20 | 实际抓起且本批部位核验通过 |
| 38 | polyhaven_wooden_spoon_yaw090_external | 仅勺柄 | recovery | False/False | 113.07 | 22 / 52.16 | 规划反馈后仍未找到可执行部位候选：maximum_observations |
| 39 | polyhaven_wooden_spoon_yaw090_external | 仅勺柄 | duration | True/True | 31.11 | 1 / 1.15 | 实际抓起且本批部位核验通过 |
| 40 | polyhaven_wooden_spoon_yaw090_external | 仅勺头 | recovery | True/True | 19.17 | 1 / 1.18 | 实际抓起且本批部位核验通过 |
| 41 | polyhaven_wooden_spoon_yaw090_external | 仅勺头 | duration | True/True | 17.76 | 1 / 1.15 | 实际抓起且本批部位核验通过 |
| 42 | polyhaven_wooden_spoon_yaw090_external | 仅勺头 | baseline | True/True | 18.69 | 1 / 1.15 | 实际抓起且本批部位核验通过 |
| 43 | 006_mustard_bottle_yaw000_external | 仅瓶身 | duration | False/False | 56.54 | 5 / 13.66 | 执行阶段：failed |
| 44 | 006_mustard_bottle_yaw000_external | 仅瓶身 | baseline | True/True | 20.63 | 1 / 1.16 | 实际抓起且本批部位核验通过 |
| 45 | 006_mustard_bottle_yaw000_external | 仅瓶身 | recovery | False/False | 113.26 | 19 / 69.25 | 规划反馈后仍未找到可执行部位候选：maximum_observations |
| 46 | 006_mustard_bottle_yaw000_external | 仅瓶盖／出料嘴 | baseline | False/False | 15.28 | 1 / 1.14 | 执行阶段：failed |
| 47 | 006_mustard_bottle_yaw000_external | 仅瓶盖／出料嘴 | recovery | True/True | 15.09 | 1 / 1.14 | 实际抓起且本批部位核验通过 |
| 48 | 006_mustard_bottle_yaw000_external | 仅瓶盖／出料嘴 | duration | True/True | 15.11 | 1 / 1.17 | 实际抓起且本批部位核验通过 |
| 49 | 006_mustard_bottle_yaw090_external | 仅瓶身 | recovery | True/True | 21.21 | 2 / 5.25 | 实际抓起且本批部位核验通过 |
| 50 | 006_mustard_bottle_yaw090_external | 仅瓶身 | duration | True/True | 50.67 | 5 / 10.61 | 实际抓起且本批部位核验通过 |
| 51 | 006_mustard_bottle_yaw090_external | 仅瓶身 | baseline | True/True | 50.12 | 4 / 10.70 | 实际抓起且本批部位核验通过 |
| 52 | 006_mustard_bottle_yaw090_external | 仅瓶盖／出料嘴 | duration | True/True | 30.56 | 4 / 3.63 | 实际抓起且本批部位核验通过 |
| 53 | 006_mustard_bottle_yaw090_external | 仅瓶盖／出料嘴 | baseline | True/True | 16.82 | 2 / 2.39 | 实际抓起且本批部位核验通过 |
| 54 | 006_mustard_bottle_yaw090_external | 仅瓶盖／出料嘴 | recovery | True/True | 15.61 | 1 / 1.18 | 实际抓起且本批部位核验通过 |

## 可复核性和解释边界

- 注册源码与当前源码不一致项：[]。计划、评价规则 SHA256 已核对。
- 每个场景/任务只有一个种子，三组按轮换顺序交错执行。结果是固定开发场景诊断，不是未见物体泛化证明。
- 配对共享初始场景、部位和网络采样种子，但连续相机采样、运动规划和执行仍有时序随机性；单个短时差不能归因到新方法。
- 失败恢复组同时包含稳定备选开放、候选多样化与短期重试记忆，属于一个恢复策略组合，不能据此分别宣称三个组件各自有效。
- 动作时间组只在首个可行轨迹预计超过6秒时继续比较；最多两个可行动作。额外比较预算在调用之间检查，非可中断的硬实时保证。所有开销均进入总时间。
- 碰撞地图只含看见过的非目标遮挡物；已知桌面用于软代价，未变成新的硬障碍。没有把未观测目标几何或隐藏空域作为在线先验。
- 部位成功按批次冻结的双指主要受力接触规则核验，允许指宽尺度的表面边界邻域。与旧3毫米全接触规则分别记录。
- 物理接触单独统计，不把每次碰触自动当作任务失败。完整网格、真值位姿仅用于仿真传感器和离线评价。
