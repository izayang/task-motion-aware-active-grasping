# 失败发生在哪一阶段，实际碰到了什么

只使用已经记录的物理接触解释失败。规划器未找到路径不等同于仿真中发生碰撞；执行失败同时出现环境接触则单独列出。阶段标签没有细分到每个控制周期的接近/闭合动作，避免进一步过度归因。

机器人 link 8 是手掌，9/10 是手指，3–6 是臂段；接触帧只统计原记录中法向力大于 0.01 N 的接触。仿真接触力未做实物标定，本文不以力值作物理性能结论。

| 方法 | 总试验 | 观察期间有环境接触 | 抓取执行期间有环境接触 | 动作失败且执行期间有环境接触 |
|---|---:|---:|---:|---:|
| GraspGen 接触 NBV＋抓取规划不加环境地图 | 16 | 0 | 12 | 7 |
| 接触 NBV＋观测桌面软代价 | 16 | 0 | 11 | 5 |

## 逐次失败

| 编号 | 方法 | 场景/部位 | 直接证据 |
|---:|---|---|---|
| 3 | GraspGen 接触 NBV＋抓取规划不加环境地图 | 025_mug_yaw000_external/body_inner | 抓起，但接触了不允许部位 |
| 5 | 接触 NBV＋观测桌面软代价 | 025_mug_yaw090_external/handle | 实际执行未完成；该阶段记录到 非目标遮挡物—机器人 link 8 |
| 9 | 接触 NBV＋观测桌面软代价 | 043_phillips_screwdriver_yaw000_external/handle | 实际执行未完成；该阶段记录到 非目标遮挡物—机器人 link 8, 桌面—机器人 link 8, 桌面—机器人 link 10 |
| 10 | GraspGen 接触 NBV＋抓取规划不加环境地图 | 043_phillips_screwdriver_yaw000_external/handle | 实际执行未完成；该阶段记录到 桌面—机器人 link 3, 桌面—机器人 link 4, 桌面—机器人 link 5, 桌面—机器人 link 6 |
| 11 | 接触 NBV＋观测桌面软代价 | 043_phillips_screwdriver_yaw000_external/metal | 实际执行未完成；该阶段记录到 非目标遮挡物—机器人 link 5, 非目标遮挡物—机器人 link 8 |
| 14 | GraspGen 接触 NBV＋抓取规划不加环境地图 | 043_phillips_screwdriver_yaw090_external/handle | 实际执行未完成；该阶段记录到 桌面—机器人 link 8 |
| 16 | GraspGen 接触 NBV＋抓取规划不加环境地图 | 043_phillips_screwdriver_yaw090_external/metal | 实际执行未完成；该阶段记录到 桌面—机器人 link 8 |
| 20 | 接触 NBV＋观测桌面软代价 | 025_mug_yaw000_external/body_inner | 抓起，但实际部位未确定 |
| 22 | GraspGen 接触 NBV＋抓取规划不加环境地图 | 025_mug_yaw090_external/handle | 实际执行未完成；该阶段记录到 非目标遮挡物—机器人 link 8 |
| 25 | GraspGen 接触 NBV＋抓取规划不加环境地图 | 043_phillips_screwdriver_yaw000_external/handle | 实际执行未完成；该阶段记录到 非目标遮挡物—机器人 link 3, 非目标遮挡物—机器人 link 8, 桌面—机器人 link 4, 桌面—机器人 link 5 |
| 27 | 接触 NBV＋观测桌面软代价 | 043_phillips_screwdriver_yaw000_external/metal | 实际执行未完成；该阶段记录到 非目标遮挡物—机器人 link 4, 非目标遮挡物—机器人 link 5, 非目标遮挡物—机器人 link 8 |
| 29 | GraspGen 接触 NBV＋抓取规划不加环境地图 | 043_phillips_screwdriver_yaw090_external/handle | 实际执行未完成；该阶段记录到 桌面—机器人 link 8, 桌面—机器人 link 9 |
| 31 | 接触 NBV＋观测桌面软代价 | 043_phillips_screwdriver_yaw090_external/metal | 实际执行未完成；该阶段记录到 非目标遮挡物—机器人 link 8, 桌面—机器人 link 9 |
| 32 | GraspGen 接触 NBV＋抓取规划不加环境地图 | 043_phillips_screwdriver_yaw090_external/metal | 实际执行未完成；该阶段记录到 非目标遮挡物—机器人 link 6, 非目标遮挡物—机器人 link 8, 桌面—机器人 link 4, 桌面—机器人 link 5, 桌面—机器人 link 6, 桌面—机器人 link 8, 桌面—机器人 link 9, 桌面—机器人 link 10 |
