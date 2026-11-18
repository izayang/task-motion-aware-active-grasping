# 针对性视角评分与提速：同期四组闭环结果

每方法 16 次：两个开发物体，各两种部位任务、两个朝向、两次重复；存在外部遮挡，方向不限。方法顺序按条件随机。四次接口预跑不混入正式统计。

主要部位成功：稳定抬升，末段 0.5 秒每帧每指至少 80% 已记录法向力来自指定部位，5 mm 标注映射容差。允许附带接触；这套操作定义在本批开始前冻结，四组相同。旧 3 mm 全接触指标仍单列。未知部位不强行算成正确；法向力比例不是重力支撑比例。

| 方法 | 稳定拾取 | 主要部位成功 | 旧严格部位成功 | 全部尝试平均秒 | 平均融合帧 | 平均视角决策 |
|---|---:|---:|---:|---:|---:|---:|
| 当前基准 | 12/16 | 10/16 | 9/16 | 26.77 | 22.62 | 2.19 |
| 仅计算提速 | 15/16 | 13/16 | 9/16 | 19.99 | 23.69 | 1.25 |
| 计算提速＋针对性评分 | 15/16 | 15/16 | 13/16 | 20.61 | 24.50 | 1.62 |
| 针对性评分＋沿途信息 | 14/16 | 14/16 | 10/16 | 20.45 | 25.06 | 1.50 |

## 配对速度

仅比较双方都完成主要部位任务的配对；右减左小于零表示右方更快。该子集会受成功条件影响，必须同时看总体成功率和截止时间成功数。

| 左方法 | 右方法 | 仅左成功 | 仅右成功 | 共同成功 | 右减左均值秒 | 中位数秒 | 融合帧差 |
|---|---|---:|---:|---:|---:|---:|---:|
| 当前基准 | 仅计算提速 | 2 | 5 | 8 | -8.24 | -8.34 | 0.25 |
| 当前基准 | 计算提速＋针对性评分 | 0 | 5 | 10 | -6.74 | -7.18 | 0.90 |
| 当前基准 | 针对性评分＋沿途信息 | 1 | 5 | 9 | -6.43 | -6.22 | 2.00 |
| 仅计算提速 | 计算提速＋针对性评分 | 0 | 2 | 13 | 0.91 | 0.64 | 0.69 |
| 仅计算提速 | 针对性评分＋沿途信息 | 1 | 2 | 12 | 0.70 | 0.41 | 1.42 |
| 计算提速＋针对性评分 | 针对性评分＋沿途信息 | 1 | 0 | 14 | -0.20 | -0.14 | 0.79 |

## 给定时间内完成任务

| 方法 | 20 秒内 | 30 秒内 | 45 秒内 | 60 秒内 |
|---|---:|---:|---:|---:|
| 当前基准 | 1/16 | 7/16 | 10/16 | 10/16 |
| 仅计算提速 | 8/16 | 13/16 | 13/16 | 13/16 |
| 计算提速＋针对性评分 | 6/16 | 15/16 | 15/16 | 15/16 |
| 针对性评分＋沿途信息 | 7/16 | 14/16 | 14/16 | 14/16 |

## 时间花在哪里

后端处理包含接触检查、候选池和 GPU worker；不能把父计时和子计时重复相加。运动与感知也重叠。

| 方法 | 后端累计秒/任务 | 指垫检查 | 完整手指检查 | 候选池维护 | 终点评分 | 额外沿途评分 |
|---|---:|---:|---:|---:|---:|---:|
| 当前基准 | 7.32 | 1.21 | 4.06 | 1.05 | 0.31 | 0.00 |
| 仅计算提速 | 1.83 | 0.20 | 0.22 | 0.37 | 0.17 | 0.00 |
| 计算提速＋针对性评分 | 1.97 | 0.23 | 0.22 | 0.41 | 0.23 | 0.00 |
| 针对性评分＋沿途信息 | 2.05 | 0.23 | 0.27 | 0.43 | 0.21 | 0.01 |

| 方法 | 相机路径规划 | 相机运动阶段（含并行感知） | 抓取执行 |
|---|---:|---:|---:|
| 当前基准 | 3.08 | 10.07 | 9.79 |
| 仅计算提速 | 1.75 | 5.81 | 9.39 |
| 计算提速＋针对性评分 | 2.27 | 5.99 | 9.03 |
| 针对性评分＋沿途信息 | 2.08 | 6.23 | 8.93 |

## 评价口径敏感性

| 方法 | 3 mm 全接触 | 5 mm 全接触 | 5 mm / 50% 主接触 | 5 mm / 80%（主指标） | 5 mm / 90% |
|---|---:|---:|---:|---:|---:|
| 当前基准 | 9 | 10 | 11 | 10 | 10 |
| 仅计算提速 | 9 | 12 | 13 | 13 | 13 |
| 计算提速＋针对性评分 | 13 | 15 | 15 | 15 | 15 |
| 针对性评分＋沿途信息 | 10 | 13 | 14 | 14 | 14 |

## 逐次结果

| 编号 | 方法 | 物体/部位/朝向 | 重复 | 抓起 | 主要部位 | 秒 | 融合帧 | 视角决策 | 停止原因 |
|---|---|---|---:|---|---|---:|---:|---:|---|
| 1 | 计算提速＋针对性评分 | 025_mug_yaw000_external/handle | 1 | True | True | 20.29 | 28 | 2 | executable_grasp_found |
| 2 | 当前基准 | 025_mug_yaw000_external/handle | 1 | True | True | 21.79 | 32 | 2 | executable_grasp_found |
| 3 | 针对性评分＋沿途信息 | 025_mug_yaw000_external/handle | 1 | True | True | 20.71 | 29 | 2 | executable_grasp_found |
| 4 | 仅计算提速 | 025_mug_yaw000_external/handle | 1 | True | True | 17.74 | 24 | 1 | executable_grasp_found |
| 5 | 仅计算提速 | 025_mug_yaw000_external/body_inner | 1 | True | True | 18.58 | 20 | 1 | executable_grasp_found |
| 6 | 计算提速＋针对性评分 | 025_mug_yaw000_external/body_inner | 1 | True | True | 20.95 | 24 | 2 | executable_grasp_found |
| 7 | 当前基准 | 025_mug_yaw000_external/body_inner | 1 | True | True | 29.48 | 20 | 3 | executable_grasp_found |
| 8 | 针对性评分＋沿途信息 | 025_mug_yaw000_external/body_inner | 1 | True | True | 18.60 | 21 | 1 | executable_grasp_found |
| 9 | 计算提速＋针对性评分 | 025_mug_yaw090_external/handle | 1 | False | False | 18.05 | 31 | 2 | executable_grasp_found |
| 10 | 仅计算提速 | 025_mug_yaw090_external/handle | 1 | True | False | 21.63 | 28 | 1 | executable_grasp_found |
| 11 | 当前基准 | 025_mug_yaw090_external/handle | 1 | True | False | 23.81 | 25 | 1 | executable_grasp_found |
| 12 | 针对性评分＋沿途信息 | 025_mug_yaw090_external/handle | 1 | False | False | 20.27 | 29 | 1 | executable_grasp_found |
| 13 | 计算提速＋针对性评分 | 025_mug_yaw090_external/body_inner | 1 | True | True | 24.06 | 18 | 1 | executable_grasp_found |
| 14 | 针对性评分＋沿途信息 | 025_mug_yaw090_external/body_inner | 1 | True | True | 19.59 | 20 | 1 | executable_grasp_found |
| 15 | 仅计算提速 | 025_mug_yaw090_external/body_inner | 1 | True | True | 18.10 | 14 | 1 | executable_grasp_found |
| 16 | 当前基准 | 025_mug_yaw090_external/body_inner | 1 | False | False | 40.20 | 20 | 2 | executable_grasp_found |
| 17 | 当前基准 | 043_phillips_screwdriver_yaw000_external/handle | 1 | False | False | 21.37 | 16 | 2 | executable_grasp_found |
| 18 | 仅计算提速 | 043_phillips_screwdriver_yaw000_external/handle | 1 | True | True | 16.61 | 16 | 1 | executable_grasp_found |
| 19 | 计算提速＋针对性评分 | 043_phillips_screwdriver_yaw000_external/handle | 1 | True | True | 17.38 | 15 | 1 | executable_grasp_found |
| 20 | 针对性评分＋沿途信息 | 043_phillips_screwdriver_yaw000_external/handle | 1 | True | True | 18.30 | 18 | 1 | executable_grasp_found |
| 21 | 仅计算提速 | 043_phillips_screwdriver_yaw000_external/metal | 1 | True | True | 22.48 | 28 | 1 | executable_grasp_found |
| 22 | 计算提速＋针对性评分 | 043_phillips_screwdriver_yaw000_external/metal | 1 | True | True | 23.48 | 28 | 2 | executable_grasp_found |
| 23 | 针对性评分＋沿途信息 | 043_phillips_screwdriver_yaw000_external/metal | 1 | True | True | 23.27 | 28 | 2 | executable_grasp_found |
| 24 | 当前基准 | 043_phillips_screwdriver_yaw000_external/metal | 1 | True | True | 28.37 | 28 | 2 | executable_grasp_found |
| 25 | 计算提速＋针对性评分 | 043_phillips_screwdriver_yaw090_external/handle | 1 | True | True | 19.95 | 20 | 2 | executable_grasp_found |
| 26 | 当前基准 | 043_phillips_screwdriver_yaw090_external/handle | 1 | True | True | 24.37 | 20 | 2 | executable_grasp_found |
| 27 | 针对性评分＋沿途信息 | 043_phillips_screwdriver_yaw090_external/handle | 1 | True | True | 19.70 | 20 | 2 | executable_grasp_found |
| 28 | 仅计算提速 | 043_phillips_screwdriver_yaw090_external/handle | 1 | True | True | 20.10 | 21 | 1 | executable_grasp_found |
| 29 | 当前基准 | 043_phillips_screwdriver_yaw090_external/metal | 1 | False | False | 21.16 | 24 | 3 | executable_grasp_found |
| 30 | 仅计算提速 | 043_phillips_screwdriver_yaw090_external/metal | 1 | True | True | 22.96 | 28 | 2 | executable_grasp_found |
| 31 | 针对性评分＋沿途信息 | 043_phillips_screwdriver_yaw090_external/metal | 1 | True | True | 20.21 | 24 | 1 | executable_grasp_found |
| 32 | 计算提速＋针对性评分 | 043_phillips_screwdriver_yaw090_external/metal | 1 | True | True | 22.33 | 28 | 2 | executable_grasp_found |
| 33 | 仅计算提速 | 025_mug_yaw000_external/handle | 2 | True | True | 19.94 | 28 | 2 | executable_grasp_found |
| 34 | 针对性评分＋沿途信息 | 025_mug_yaw000_external/handle | 2 | True | True | 19.72 | 28 | 2 | executable_grasp_found |
| 35 | 当前基准 | 025_mug_yaw000_external/handle | 2 | True | False | 17.52 | 24 | 1 | executable_grasp_found |
| 36 | 计算提速＋针对性评分 | 025_mug_yaw000_external/handle | 2 | True | True | 21.71 | 35 | 2 | executable_grasp_found |
| 37 | 仅计算提速 | 025_mug_yaw000_external/body_inner | 2 | True | True | 20.34 | 24 | 2 | executable_grasp_found |
| 38 | 计算提速＋针对性评分 | 025_mug_yaw000_external/body_inner | 2 | True | True | 18.12 | 20 | 1 | executable_grasp_found |
| 39 | 当前基准 | 025_mug_yaw000_external/body_inner | 2 | True | True | 30.02 | 20 | 3 | executable_grasp_found |
| 40 | 针对性评分＋沿途信息 | 025_mug_yaw000_external/body_inner | 2 | True | True | 19.14 | 24 | 1 | executable_grasp_found |
| 41 | 针对性评分＋沿途信息 | 025_mug_yaw090_external/handle | 2 | True | True | 22.08 | 32 | 2 | executable_grasp_found |
| 42 | 当前基准 | 025_mug_yaw090_external/handle | 2 | True | True | 19.98 | 24 | 1 | executable_grasp_found |
| 43 | 计算提速＋针对性评分 | 025_mug_yaw090_external/handle | 2 | True | True | 22.54 | 32 | 2 | executable_grasp_found |
| 44 | 仅计算提速 | 025_mug_yaw090_external/handle | 2 | True | False | 21.69 | 28 | 1 | executable_grasp_found |
| 45 | 当前基准 | 025_mug_yaw090_external/body_inner | 2 | True | True | 31.77 | 20 | 3 | executable_grasp_found |
| 46 | 针对性评分＋沿途信息 | 025_mug_yaw090_external/body_inner | 2 | True | True | 22.45 | 24 | 2 | executable_grasp_found |
| 47 | 仅计算提速 | 025_mug_yaw090_external/body_inner | 2 | True | True | 19.37 | 21 | 1 | executable_grasp_found |
| 48 | 计算提速＋针对性评分 | 025_mug_yaw090_external/body_inner | 2 | True | True | 19.18 | 20 | 1 | executable_grasp_found |
| 49 | 当前基准 | 043_phillips_screwdriver_yaw000_external/handle | 2 | False | False | 28.62 | 17 | 2 | executable_grasp_found |
| 50 | 仅计算提速 | 043_phillips_screwdriver_yaw000_external/handle | 2 | True | True | 17.23 | 19 | 1 | executable_grasp_found |
| 51 | 计算提速＋针对性评分 | 043_phillips_screwdriver_yaw000_external/handle | 2 | True | True | 17.87 | 20 | 1 | executable_grasp_found |
| 52 | 针对性评分＋沿途信息 | 043_phillips_screwdriver_yaw000_external/handle | 2 | True | True | 20.22 | 24 | 1 | executable_grasp_found |
| 53 | 当前基准 | 043_phillips_screwdriver_yaw000_external/metal | 2 | True | True | 29.46 | 24 | 3 | executable_grasp_found |
| 54 | 计算提速＋针对性评分 | 043_phillips_screwdriver_yaw000_external/metal | 2 | True | True | 22.43 | 28 | 2 | executable_grasp_found |
| 55 | 仅计算提速 | 043_phillips_screwdriver_yaw000_external/metal | 2 | True | True | 22.45 | 28 | 1 | executable_grasp_found |
| 56 | 针对性评分＋沿途信息 | 043_phillips_screwdriver_yaw000_external/metal | 2 | False | False | 20.56 | 28 | 2 | executable_grasp_found |
| 57 | 计算提速＋针对性评分 | 043_phillips_screwdriver_yaw090_external/handle | 2 | True | True | 19.80 | 20 | 2 | executable_grasp_found |
| 58 | 仅计算提速 | 043_phillips_screwdriver_yaw090_external/handle | 2 | True | True | 19.85 | 24 | 1 | executable_grasp_found |
| 59 | 当前基准 | 043_phillips_screwdriver_yaw090_external/handle | 2 | True | True | 31.60 | 24 | 3 | executable_grasp_found |
| 60 | 针对性评分＋沿途信息 | 043_phillips_screwdriver_yaw090_external/handle | 2 | True | True | 19.73 | 24 | 1 | executable_grasp_found |
| 61 | 仅计算提速 | 043_phillips_screwdriver_yaw090_external/metal | 2 | False | False | 20.71 | 28 | 2 | executable_grasp_found |
| 62 | 当前基准 | 043_phillips_screwdriver_yaw090_external/metal | 2 | True | True | 28.86 | 24 | 2 | executable_grasp_found |
| 63 | 计算提速＋针对性评分 | 043_phillips_screwdriver_yaw090_external/metal | 2 | True | True | 21.53 | 25 | 1 | executable_grasp_found |
| 64 | 针对性评分＋沿途信息 | 043_phillips_screwdriver_yaw090_external/metal | 2 | True | True | 22.64 | 28 | 2 | executable_grasp_found |

## 按本轮主要部位指标解释失败

以下只列主指标未通过的案例。旧 failure_phases.md 的失败列表按 3 mm 全接触定义，不应混读。机器人 link 8 为手掌，9/10 为手指，其余列出的 link 5 为臂段。接触与执行失败同时出现是直接记录，不单凭它证明唯一因果。

| 试验 | 方法 | 直接证据 |
|---|---|---|
| 9 | 计算提速＋针对性评分 | 实际执行未完成；该阶段记录到 非目标遮挡物—机器人 link 8 |
| 10 | 仅计算提速 | 抓起成功；末段两指目标部位法向力比例的各自最低值 0.0% / 0.0%，未同时达到本轮 80% 指标。 |
| 11 | 当前基准 | 抓起成功；末段两指目标部位法向力比例的各自最低值 0.0% / 0.0%，未同时达到本轮 80% 指标。 |
| 12 | 针对性评分＋沿途信息 | 实际执行未完成；该阶段记录到 非目标遮挡物—机器人 link 8 |
| 16 | 当前基准 | 执行阶段：failed |
| 17 | 当前基准 | 实际执行未完成；该阶段记录到 非目标遮挡物—机器人 link 5 |
| 29 | 当前基准 | 实际执行未完成；该阶段记录到 非目标遮挡物—机器人 link 8, 非目标遮挡物—机器人 link 10 |
| 35 | 当前基准 | 抓起成功；末段两指目标部位法向力比例的各自最低值 65.3% / 76.8%，未同时达到本轮 80% 指标。 按 50% 主接触定义可通过，属于任务口径敏感案例。 |
| 44 | 仅计算提速 | 抓起成功；末段两指目标部位法向力比例的各自最低值 0.0% / 0.0%，未同时达到本轮 80% 指标。 |
| 49 | 当前基准 | 执行阶段：failed |
| 56 | 针对性评分＋沿途信息 | 实际执行未完成；该阶段记录到 非目标遮挡物—机器人 link 5, 非目标遮挡物—机器人 link 8 |
| 61 | 仅计算提速 | 实际执行未完成；该阶段记录到 非目标遮挡物—机器人 link 5, 非目标遮挡物—机器人 link 8, 非目标遮挡物—机器人 link 10 |

## 解释范围与复核

- 当前基准是同一次实验中运行的 GitHub 推荐算法设置，不是拿历史 15/16 和本轮结果直接拼接。
- 四组共享动作检查、抓取网络、相机候选、稳定规则和 0.25 运动时间代价；原版 ActiveGrasp 没有修改，本轮不是原版完整系统对比。
- 编译提速保持静态输入上的接触判定，但在线采样时刻会变化，因此闭环轨迹不保证逐位相同。
- 源码及配置哈希逐项核验通过；初始关节和物体状态的配对差值见 optimization_summary.json。
- 只用当前及历史可见部位标签和深度；完整物体几何仅参与仿真与离线接触核验。
- 暂不声称避障提升：抓取规划沿用宽松地图设置，物理碰撞保留，环境接触另按阶段报告。
- 两个固定物体和已有布局是开发集；16 次/方法不能替代未见物体和遮挡布局泛化测试，也未证明统计显著。
- 观察帧数是持续融合帧，不是独立拍摄角度。没有强迫看满预算；符合现有稳定与动作检查即执行。
- 图像/录像只用于解释个例，整体结果来自完整批次。
