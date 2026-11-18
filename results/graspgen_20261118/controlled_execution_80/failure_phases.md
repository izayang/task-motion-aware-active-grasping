# 失败发生在哪一阶段，实际碰到了什么

只使用已经记录的物理接触解释失败。规划器未找到路径不等同于仿真中发生碰撞；执行失败同时出现环境接触则单独列出。阶段标签没有细分到每个控制周期的接近/闭合动作，避免进一步过度归因。

机器人 link 8 是手掌，9/10 是手指，3–6 是臂段；接触帧只统计原记录中法向力大于 0.01 N 的接触。仿真接触力未做实物标定，本文不以力值作物理性能结论。

| 方法 | 总试验 | 观察期间有环境接触 | 抓取执行期间有环境接触 | 动作失败且执行期间有环境接触 |
|---|---:|---:|---:|---:|
| VGN 部位区域 NBV＋相同执行设置 | 16 | 0 | 0 | 0 |
| 接触假设验证 NBV＋相同执行设置 | 16 | 0 | 14 | 8 |
| 接触 NBV＋完整接近规划反馈 | 16 | 0 | 4 | 4 |
| GraspGen 部位区域 NBV＋相同执行设置 | 16 | 0 | 12 | 8 |
| GraspGen 接触 NBV＋抓取规划不加环境地图 | 16 | 0 | 12 | 7 |

## 逐次失败

| 编号 | 方法 | 场景/部位 | 直接证据 |
|---:|---|---|---|
| 1 | VGN 部位区域 NBV＋相同执行设置 | 025_mug_yaw000_external/handle | 未找到稳定且可达的部位候选：maximum_observations |
| 6 | VGN 部位区域 NBV＋相同执行设置 | 025_mug_yaw000_external/body_inner | 未找到稳定且可达的部位候选：maximum_observations |
| 7 | 接触假设验证 NBV＋相同执行设置 | 025_mug_yaw000_external/body_inner | 执行阶段：failed |
| 9 | GraspGen 部位区域 NBV＋相同执行设置 | 025_mug_yaw000_external/body_inner | 抓起，但接触了不允许部位 |
| 10 | 接触 NBV＋完整接近规划反馈 | 025_mug_yaw000_external/body_inner | 抓起，但实际部位未确定 |
| 13 | GraspGen 接触 NBV＋抓取规划不加环境地图 | 025_mug_yaw090_external/handle | 实际执行未完成；该阶段记录到 非目标遮挡物—机器人 link 8 |
| 14 | 接触 NBV＋完整接近规划反馈 | 025_mug_yaw090_external/handle | 规划反馈后仍未找到可执行部位候选：maximum_observations |
| 15 | VGN 部位区域 NBV＋相同执行设置 | 025_mug_yaw090_external/handle | 未找到稳定且可达的部位候选：maximum_observations |
| 16 | GraspGen 接触 NBV＋抓取规划不加环境地图 | 025_mug_yaw090_external/body_inner | 抓起，但实际部位未确定 |
| 17 | 接触 NBV＋完整接近规划反馈 | 025_mug_yaw090_external/body_inner | 抓起，但实际部位未确定 |
| 18 | VGN 部位区域 NBV＋相同执行设置 | 025_mug_yaw090_external/body_inner | 执行阶段：failed |
| 21 | 接触 NBV＋完整接近规划反馈 | 043_phillips_screwdriver_yaw000_external/handle | 实际执行未完成；该阶段记录到 桌面—机器人 link 8 |
| 22 | GraspGen 接触 NBV＋抓取规划不加环境地图 | 043_phillips_screwdriver_yaw000_external/handle | 实际执行未完成；该阶段记录到 桌面—机器人 link 8 |
| 23 | 接触假设验证 NBV＋相同执行设置 | 043_phillips_screwdriver_yaw000_external/handle | 实际执行未完成；该阶段记录到 桌面—机器人 link 6, 桌面—机器人 link 8 |
| 25 | GraspGen 部位区域 NBV＋相同执行设置 | 043_phillips_screwdriver_yaw000_external/handle | 实际执行未完成；该阶段记录到 非目标遮挡物—机器人 link 4, 非目标遮挡物—机器人 link 5, 非目标遮挡物—机器人 link 6, 非目标遮挡物—机器人 link 8 |
| 27 | 接触 NBV＋完整接近规划反馈 | 043_phillips_screwdriver_yaw000_external/metal | 规划反馈后仍未找到可执行部位候选：maximum_decisions |
| 28 | VGN 部位区域 NBV＋相同执行设置 | 043_phillips_screwdriver_yaw000_external/metal | 未找到稳定且可达的部位候选：maximum_observations |
| 29 | 接触假设验证 NBV＋相同执行设置 | 043_phillips_screwdriver_yaw000_external/metal | 实际执行未完成；该阶段记录到 桌面—机器人 link 6, 桌面—机器人 link 8 |
| 30 | GraspGen 部位区域 NBV＋相同执行设置 | 043_phillips_screwdriver_yaw000_external/metal | 实际执行未完成；该阶段记录到 非目标遮挡物—机器人 link 4, 非目标遮挡物—机器人 link 5, 非目标遮挡物—机器人 link 8 |
| 31 | 接触假设验证 NBV＋相同执行设置 | 043_phillips_screwdriver_yaw090_external/handle | 实际执行未完成；该阶段记录到 桌面—机器人 link 8, 桌面—机器人 link 9 |
| 34 | GraspGen 部位区域 NBV＋相同执行设置 | 043_phillips_screwdriver_yaw090_external/handle | 实际执行未完成；该阶段记录到 桌面—机器人 link 8 |
| 35 | GraspGen 接触 NBV＋抓取规划不加环境地图 | 043_phillips_screwdriver_yaw090_external/handle | 实际执行未完成；该阶段记录到 非目标遮挡物—机器人 link 3, 非目标遮挡物—机器人 link 4, 桌面—机器人 link 4, 桌面—机器人 link 5 |
| 36 | GraspGen 接触 NBV＋抓取规划不加环境地图 | 043_phillips_screwdriver_yaw090_external/metal | 实际执行未完成；该阶段记录到 桌面—机器人 link 8 |
| 37 | GraspGen 部位区域 NBV＋相同执行设置 | 043_phillips_screwdriver_yaw090_external/metal | 实际执行未完成；该阶段记录到 桌面—机器人 link 6, 桌面—机器人 link 8 |
| 38 | 接触 NBV＋完整接近规划反馈 | 043_phillips_screwdriver_yaw090_external/metal | 规划反馈后仍未找到可执行部位候选：maximum_decisions |
| 39 | VGN 部位区域 NBV＋相同执行设置 | 043_phillips_screwdriver_yaw090_external/metal | 未找到稳定且可达的部位候选：maximum_observations |
| 40 | 接触假设验证 NBV＋相同执行设置 | 043_phillips_screwdriver_yaw090_external/metal | 实际执行未完成；该阶段记录到 桌面—机器人 link 6, 桌面—机器人 link 8 |
| 42 | VGN 部位区域 NBV＋相同执行设置 | 025_mug_yaw000_external/handle | 未找到稳定且可达的部位候选：maximum_observations |
| 45 | 接触假设验证 NBV＋相同执行设置 | 025_mug_yaw000_external/handle | 抓起，但接触了不允许部位 |
| 46 | GraspGen 接触 NBV＋抓取规划不加环境地图 | 025_mug_yaw000_external/body_inner | 抓起，但实际部位未确定 |
| 49 | VGN 部位区域 NBV＋相同执行设置 | 025_mug_yaw000_external/body_inner | 执行阶段：failed |
| 51 | GraspGen 部位区域 NBV＋相同执行设置 | 025_mug_yaw090_external/handle | 实际执行未完成；该阶段记录到 非目标遮挡物—机器人 link 8 |
| 52 | VGN 部位区域 NBV＋相同执行设置 | 025_mug_yaw090_external/handle | 未找到稳定且可达的部位候选：maximum_observations |
| 53 | GraspGen 接触 NBV＋抓取规划不加环境地图 | 025_mug_yaw090_external/handle | 实际执行未完成；该阶段记录到 非目标遮挡物—机器人 link 8 |
| 54 | 接触 NBV＋完整接近规划反馈 | 025_mug_yaw090_external/handle | 规划反馈后仍未找到可执行部位候选：maximum_observations |
| 56 | 接触假设验证 NBV＋相同执行设置 | 025_mug_yaw090_external/body_inner | 实际执行未完成；该阶段记录到 非目标遮挡物—机器人 link 8, 非目标遮挡物—机器人 link 9 |
| 58 | VGN 部位区域 NBV＋相同执行设置 | 025_mug_yaw090_external/body_inner | 抓起，但实际部位未确定 |
| 59 | GraspGen 部位区域 NBV＋相同执行设置 | 025_mug_yaw090_external/body_inner | 抓起，但实际部位未确定 |
| 60 | 接触 NBV＋完整接近规划反馈 | 025_mug_yaw090_external/body_inner | 抓起，但实际部位未确定 |
| 61 | 接触假设验证 NBV＋相同执行设置 | 043_phillips_screwdriver_yaw000_external/handle | 实际执行未完成；该阶段记录到 非目标遮挡物—机器人 link 3, 桌面—机器人 link 3, 桌面—机器人 link 4, 桌面—机器人 link 5 |
| 62 | 接触 NBV＋完整接近规划反馈 | 043_phillips_screwdriver_yaw000_external/handle | 实际执行未完成；该阶段记录到 桌面—机器人 link 8, 桌面—机器人 link 10 |
| 65 | GraspGen 部位区域 NBV＋相同执行设置 | 043_phillips_screwdriver_yaw000_external/handle | 实际执行未完成；该阶段记录到 桌面—机器人 link 8 |
| 66 | 接触 NBV＋完整接近规划反馈 | 043_phillips_screwdriver_yaw000_external/metal | 实际执行未完成；该阶段记录到 非目标遮挡物—机器人 link 8, 桌面—机器人 link 8, 桌面—机器人 link 9 |
| 69 | VGN 部位区域 NBV＋相同执行设置 | 043_phillips_screwdriver_yaw000_external/metal | 未找到稳定且可达的部位候选：maximum_observations |
| 71 | GraspGen 部位区域 NBV＋相同执行设置 | 043_phillips_screwdriver_yaw090_external/handle | 实际执行未完成；该阶段记录到 桌面—机器人 link 8 |
| 73 | 接触假设验证 NBV＋相同执行设置 | 043_phillips_screwdriver_yaw090_external/handle | 实际执行未完成；该阶段记录到 桌面—机器人 link 8 |
| 74 | 接触 NBV＋完整接近规划反馈 | 043_phillips_screwdriver_yaw090_external/handle | 实际执行未完成；该阶段记录到 非目标遮挡物—机器人 link 4 |
| 75 | GraspGen 接触 NBV＋抓取规划不加环境地图 | 043_phillips_screwdriver_yaw090_external/handle | 实际执行未完成；该阶段记录到 非目标遮挡物—机器人 link 3, 桌面—机器人 link 4, 桌面—机器人 link 5, 桌面—机器人 link 6, 桌面—机器人 link 8 |
| 76 | 接触假设验证 NBV＋相同执行设置 | 043_phillips_screwdriver_yaw090_external/metal | 实际执行未完成；该阶段记录到 非目标遮挡物—机器人 link 8, 桌面—机器人 link 4 |
| 77 | GraspGen 接触 NBV＋抓取规划不加环境地图 | 043_phillips_screwdriver_yaw090_external/metal | 实际执行未完成；该阶段记录到 桌面—机器人 link 8 |
| 78 | 接触 NBV＋完整接近规划反馈 | 043_phillips_screwdriver_yaw090_external/metal | 规划反馈后仍未找到可执行部位候选：maximum_decisions |
| 79 | VGN 部位区域 NBV＋相同执行设置 | 043_phillips_screwdriver_yaw090_external/metal | 未找到稳定且可达的部位候选：maximum_observations |
| 80 | GraspGen 部位区域 NBV＋相同执行设置 | 043_phillips_screwdriver_yaw090_external/metal | 实际执行未完成；该阶段记录到 桌面—机器人 link 8 |
