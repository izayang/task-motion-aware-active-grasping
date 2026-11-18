# 失败发生在哪一阶段，实际碰到了什么

只使用已经记录的物理接触解释失败。规划器未找到路径不等同于仿真中发生碰撞；执行失败同时出现环境接触则单独列出。阶段标签没有细分到每个控制周期的接近/闭合动作，避免进一步过度归因。

机器人 link 8 是手掌，9/10 是手指，3–6 是臂段；接触帧只统计原记录中法向力大于 0.01 N 的接触。仿真接触力未做实物标定，本文不以力值作物理性能结论。

| 方法 | 总试验 | 观察期间有环境接触 | 抓取执行期间有环境接触 | 动作失败且执行期间有环境接触 |
|---|---:|---:|---:|---:|
| 接触 NBV＋桌面软代价＋一致稳定选择 | 16 | 0 | 11 | 0 |
| 接触 NBV＋观测桌面软代价 | 16 | 0 | 10 | 3 |

## 逐次失败

| 编号 | 方法 | 场景/部位 | 直接证据 |
|---:|---|---|---|
| 2 | 接触 NBV＋观测桌面软代价 | 025_mug_yaw000_external/handle | 抓起，但接触了不允许部位 |
| 3 | 接触 NBV＋桌面软代价＋一致稳定选择 | 025_mug_yaw000_external/body_inner | 抓起，但实际部位未确定 |
| 4 | 接触 NBV＋观测桌面软代价 | 025_mug_yaw000_external/body_inner | 抓起，但实际部位未确定 |
| 5 | 接触 NBV＋观测桌面软代价 | 025_mug_yaw090_external/handle | 实际执行未完成；该阶段记录到 非目标遮挡物—机器人 link 8 |
| 6 | 接触 NBV＋桌面软代价＋一致稳定选择 | 025_mug_yaw090_external/handle | 执行阶段：failed |
| 8 | 接触 NBV＋桌面软代价＋一致稳定选择 | 025_mug_yaw090_external/body_inner | 抓起，但实际部位未确定 |
| 9 | 接触 NBV＋观测桌面软代价 | 043_phillips_screwdriver_yaw000_external/handle | 实际执行未完成；该阶段记录到 桌面—机器人 link 5, 桌面—机器人 link 6 |
| 12 | 接触 NBV＋观测桌面软代价 | 043_phillips_screwdriver_yaw000_external/metal | 实际执行未完成；该阶段记录到 非目标遮挡物—机器人 link 4, 非目标遮挡物—机器人 link 5, 非目标遮挡物—机器人 link 8 |
| 15 | 接触 NBV＋观测桌面软代价 | 043_phillips_screwdriver_yaw090_external/metal | 执行阶段：failed |
| 20 | 接触 NBV＋观测桌面软代价 | 025_mug_yaw000_external/body_inner | 抓起，但实际部位未确定 |
| 21 | 接触 NBV＋桌面软代价＋一致稳定选择 | 025_mug_yaw090_external/handle | 抓起，但接触了不允许部位 |
| 22 | 接触 NBV＋观测桌面软代价 | 025_mug_yaw090_external/handle | 抓起，但接触了不允许部位 |
| 23 | 接触 NBV＋桌面软代价＋一致稳定选择 | 025_mug_yaw090_external/body_inner | 抓起，但实际部位未确定 |
