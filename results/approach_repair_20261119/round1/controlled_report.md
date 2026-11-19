# 接近与闭合失败排查：静止场景配对测试

三组都以 GitHub speedup 开发版为基础，加入同一已知桌面及静止初始化。这里的“恢复版”不是论文原版 ActiveGrasp。

## 控制变量

5 类物体、11 个指定部位任务、每任务两种有遮挡物的摆放，共 22 个条件；三组轮换顺序运行，共 66 次。每条件一个网络种子，是开发集验证，不代表新物体泛化。
同一 GraspGen、可见部位标签与累积观测、任务 NBV、观察运动代价 0.25、12 帧候选稳定条件、0.8 质量阈值、最多 4 个动作候选、规划器和执行速度。
所有物体被动仿真至线速度 <1 mm/s、角速度 <0.01 rad/s 连续 1 秒后，才计算初始目标框并启动观测和计时。机械臂保持重置关节目标，防止继承上次电机命令。没有冻结目标或调整摩擦系数。
已知桌面属于共享输入；目标框及当前可见部位标签作为提供的任务输入。障碍评分只使用已有深度融合点云与已知机器人模型，不访问隐藏场景几何。

## 改动

- 夹爪接近评分：已观测点是否落入张开夹爪及最后 6 cm 接近扫过的实体体积；闭合间隙不算实体。按点数给 0–1 软代价，权重 0.2；不膨胀机器人，不惩罚未知区域。
- 整臂路径评分：对已有稳定候选预规划的到达及接近轨迹，采样机械臂各连杆位置，计量与观测点的干涉，权重 0.3；最多比较 4 个。遇到几乎无干涉候选可提前停止。不会因这一评分直接否决全部动作。
- 所有组保留物理接触，抓取规划环境地图沿用恢复版空地图设置；观察规划使用观测地图。新增评分不是完整碰撞规划器，也不是连续路径安全证明。

## 结果

| 方法 | 稳定抓起 | 指定部位成功 | 全部尝试均时 | 中位数 | P90 | 平均融合帧 |
|---|---:|---:|---:|---:|---:|---:|
| 恢复版＋已知桌面 | 12/22 | 12/22 | 18.16s | 17.99s | 21.60s | 20.5 |
| 再加夹爪接近软评分 | 15/22 | 15/22 | 19.87s | 18.74s | 24.26s | 19.7 |
| 再加整臂路径软评分 | 15/22 | 15/22 | 20.22s | 18.74s | 26.43s | 20.6 |

全部尝试时间含观察、推理、评分、规划和执行；不含环境重置和模型暖机。融合帧不是独立观察位置数量。稳定抓起沿用抬高超过 2 cm、最终双指接触且末段连续保持 0.5 秒；部位指标沿用本批冻结的 evaluation_protocol.json，未为提高数字更改阈值。

## 逐次结果和物理证据

下列位移是从抓取动作开始到闭合命令前的最大位移；用于排查推移，不能仅凭位移或障碍接触自动判失败。闭合和抬升的正常目标运动单独存于 execution_stage_audit.json。

| ID | 条件/部位 | 设置 | 抓起/部位 | 总时间 | 执行结果 | 闭合前目标位移 |
|---:|---|---|---|---:|---|---:|
| 1 | 025_mug_yaw000_external / handle | 恢复版＋已知桌面 | True/True | 20.09s | succeeded | 0.0 mm / 0.0° |
| 2 | 025_mug_yaw000_external / handle | 再加夹爪接近软评分 | True/True | 17.30s | succeeded | 0.0 mm / 0.0° |
| 3 | 025_mug_yaw000_external / handle | 再加整臂路径软评分 | True/True | 18.06s | succeeded | 0.0 mm / 0.0° |
| 4 | 025_mug_yaw000_external / body | 再加夹爪接近软评分 | True/True | 23.03s | succeeded | 0.0 mm / 0.0° |
| 5 | 025_mug_yaw000_external / body | 再加整臂路径软评分 | True/True | 23.03s | succeeded | 0.0 mm / 0.0° |
| 6 | 025_mug_yaw000_external / body | 恢复版＋已知桌面 | True/True | 17.98s | succeeded | 0.0 mm / 0.0° |
| 7 | 025_mug_yaw000_external / body_inner | 再加整臂路径软评分 | True/True | 26.55s | succeeded | 0.0 mm / 0.0° |
| 8 | 025_mug_yaw000_external / body_inner | 恢复版＋已知桌面 | True/True | 18.99s | succeeded | 0.0 mm / 0.0° |
| 9 | 025_mug_yaw000_external / body_inner | 再加夹爪接近软评分 | True/True | 19.39s | succeeded | 0.0 mm / 0.0° |
| 10 | 025_mug_yaw090_external / handle | 恢复版＋已知桌面 | False/False | 17.60s | approach_execution_failed | 0.0 mm / 0.0° |
| 11 | 025_mug_yaw090_external / handle | 再加夹爪接近软评分 | True/True | 21.55s | succeeded | 0.0 mm / 0.0° |
| 12 | 025_mug_yaw090_external / handle | 再加整臂路径软评分 | False/False | 17.48s | approach_execution_failed | 5.9 mm / 3.8° |
| 13 | 025_mug_yaw090_external / body | 再加夹爪接近软评分 | True/True | 18.82s | succeeded | 0.0 mm / 0.0° |
| 14 | 025_mug_yaw090_external / body | 再加整臂路径软评分 | True/True | 18.18s | succeeded | 0.0 mm / 0.0° |
| 15 | 025_mug_yaw090_external / body | 恢复版＋已知桌面 | True/True | 18.68s | succeeded | 0.0 mm / 0.0° |
| 16 | 025_mug_yaw090_external / body_inner | 再加整臂路径软评分 | True/True | 19.52s | succeeded | 0.0 mm / 0.0° |
| 17 | 025_mug_yaw090_external / body_inner | 恢复版＋已知桌面 | True/True | 19.42s | succeeded | 0.0 mm / 0.0° |
| 18 | 025_mug_yaw090_external / body_inner | 再加夹爪接近软评分 | True/True | 19.22s | succeeded | 0.0 mm / 0.0° |
| 19 | 043_phillips_screwdriver_yaw000_external / handle | 恢复版＋已知桌面 | True/True | 17.63s | succeeded | 0.0 mm / 0.0° |
| 20 | 043_phillips_screwdriver_yaw000_external / handle | 再加夹爪接近软评分 | True/True | 18.67s | succeeded | 0.0 mm / 0.0° |
| 21 | 043_phillips_screwdriver_yaw000_external / handle | 再加整臂路径软评分 | True/True | 18.77s | succeeded | 0.0 mm / 0.0° |
| 22 | 043_phillips_screwdriver_yaw000_external / metal | 再加夹爪接近软评分 | False/False | 17.84s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 23 | 043_phillips_screwdriver_yaw000_external / metal | 再加整臂路径软评分 | False/False | 17.60s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 24 | 043_phillips_screwdriver_yaw000_external / metal | 恢复版＋已知桌面 | False/False | 14.79s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 25 | 043_phillips_screwdriver_yaw090_external / handle | 再加整臂路径软评分 | True/True | 21.10s | succeeded | 0.0 mm / 0.0° |
| 26 | 043_phillips_screwdriver_yaw090_external / handle | 恢复版＋已知桌面 | False/False | 16.16s | grasp_pose_not_reached | 0.0 mm / 0.2° |
| 27 | 043_phillips_screwdriver_yaw090_external / handle | 再加夹爪接近软评分 | True/True | 20.43s | succeeded | 0.0 mm / 0.0° |
| 28 | 043_phillips_screwdriver_yaw090_external / metal | 恢复版＋已知桌面 | True/True | 21.76s | succeeded | 0.0 mm / 0.2° |
| 29 | 043_phillips_screwdriver_yaw090_external / metal | 再加夹爪接近软评分 | True/True | 24.40s | succeeded | 0.0 mm / 0.3° |
| 30 | 043_phillips_screwdriver_yaw090_external / metal | 再加整臂路径软评分 | True/True | 21.79s | succeeded | 0.0 mm / 0.3° |
| 31 | polyhaven_wooden_spoon_yaw000_external / handle | 再加夹爪接近软评分 | False/False | 15.32s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 32 | polyhaven_wooden_spoon_yaw000_external / handle | 再加整臂路径软评分 | False/False | 16.40s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 33 | polyhaven_wooden_spoon_yaw000_external / handle | 恢复版＋已知桌面 | True/True | 17.99s | succeeded | 0.0 mm / 0.0° |
| 34 | polyhaven_wooden_spoon_yaw000_external / bowl | 再加整臂路径软评分 | False/False | 17.01s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 35 | polyhaven_wooden_spoon_yaw000_external / bowl | 恢复版＋已知桌面 | False/False | 16.06s | grasp_pose_not_reached | 0.7 mm / 2.6° |
| 36 | polyhaven_wooden_spoon_yaw000_external / bowl | 再加夹爪接近软评分 | False/False | 16.58s | grasp_pose_not_reached | 0.6 mm / 1.6° |
| 37 | polyhaven_wooden_spoon_yaw090_external / handle | 恢复版＋已知桌面 | False/False | 18.77s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 38 | polyhaven_wooden_spoon_yaw090_external / handle | 再加夹爪接近软评分 | True/True | 29.71s | succeeded | 0.0 mm / 0.0° |
| 39 | polyhaven_wooden_spoon_yaw090_external / handle | 再加整臂路径软评分 | True/True | 29.76s | succeeded | 0.0 mm / 0.0° |
| 40 | polyhaven_wooden_spoon_yaw090_external / bowl | 再加夹爪接近软评分 | False/False | 16.92s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 41 | polyhaven_wooden_spoon_yaw090_external / bowl | 再加整臂路径软评分 | False/False | 16.96s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 42 | polyhaven_wooden_spoon_yaw090_external / bowl | 恢复版＋已知桌面 | False/False | 16.12s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 43 | 006_mustard_bottle_yaw000_external / body | 再加整臂路径软评分 | True/True | 20.76s | succeeded | 0.1 mm / 0.1° |
| 44 | 006_mustard_bottle_yaw000_external / body | 恢复版＋已知桌面 | False/False | 19.09s | failed | 37.7 mm / 17.4° |
| 45 | 006_mustard_bottle_yaw000_external / body | 再加夹爪接近软评分 | True/True | 19.94s | succeeded | 0.1 mm / 0.1° |
| 46 | 006_mustard_bottle_yaw000_external / cap | 恢复版＋已知桌面 | True/True | 15.12s | succeeded | 0.1 mm / 0.1° |
| 47 | 006_mustard_bottle_yaw000_external / cap | 再加夹爪接近软评分 | True/True | 15.45s | succeeded | 0.0 mm / 0.1° |
| 48 | 006_mustard_bottle_yaw000_external / cap | 再加整臂路径软评分 | True/True | 15.20s | succeeded | 0.0 mm / 0.1° |
| 49 | 006_mustard_bottle_yaw090_external / body | 再加夹爪接近软评分 | True/True | 18.00s | succeeded | 0.0 mm / 0.0° |
| 50 | 006_mustard_bottle_yaw090_external / body | 再加整臂路径软评分 | True/True | 17.73s | succeeded | 0.0 mm / 0.0° |
| 51 | 006_mustard_bottle_yaw090_external / body | 恢复版＋已知桌面 | True/True | 18.59s | succeeded | 0.0 mm / 0.0° |
| 52 | 006_mustard_bottle_yaw090_external / cap | 再加整臂路径软评分 | True/True | 15.61s | succeeded | 0.0 mm / 0.0° |
| 53 | 006_mustard_bottle_yaw090_external / cap | 恢复版＋已知桌面 | True/True | 15.60s | succeeded | 0.0 mm / 0.0° |
| 54 | 006_mustard_bottle_yaw090_external / cap | 再加夹爪接近软评分 | True/True | 15.74s | succeeded | 0.0 mm / 0.0° |
| 55 | 040_large_marker_yaw000_external / body | 恢复版＋已知桌面 | True/True | 25.00s | succeeded | 0.0 mm / 0.0° |
| 56 | 040_large_marker_yaw000_external / body | 再加夹爪接近软评分 | True/True | 30.57s | succeeded | 0.0 mm / 0.0° |
| 57 | 040_large_marker_yaw000_external / body | 再加整臂路径软评分 | False/False | 28.50s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 58 | 040_large_marker_yaw000_external / cap | 再加夹爪接近软评分 | False/False | 22.27s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 59 | 040_large_marker_yaw000_external / cap | 再加整臂路径软评分 | True/True | 25.36s | succeeded | 0.0 mm / 0.0° |
| 60 | 040_large_marker_yaw000_external / cap | 恢复版＋已知桌面 | False/False | 21.92s | retreat_execution_failed | 0.0 mm / 0.0° |
| 61 | 040_large_marker_yaw090_external / body | 再加整臂路径软评分 | True/True | 20.73s | succeeded | 0.0 mm / 0.0° |
| 62 | 040_large_marker_yaw090_external / body | 恢复版＋已知桌面 | False/False | 15.56s | retreat_execution_failed | 0.0 mm / 0.0° |
| 63 | 040_large_marker_yaw090_external / body | 再加夹爪接近软评分 | False/False | 18.32s | retreat_execution_failed | 0.0 mm / 0.0° |
| 64 | 040_large_marker_yaw090_external / cap | 恢复版＋已知桌面 | False/False | 16.51s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 65 | 040_large_marker_yaw090_external / cap | 再加夹爪接近软评分 | False/False | 17.71s | grasp_pose_not_reached | 4.3 mm / 10.5° |
| 66 | 040_large_marker_yaw090_external / cap | 再加整臂路径软评分 | False/False | 18.70s | grasp_pose_not_reached | 0.0 mm / 0.0° |

## 原始记录

- experiment_plan.json、protocol.json、registered_source.zip：运行前注册及代码快照。
- scene_initialization.jsonl：每次静止检查，场景设置时间单独记录。
- trial_records.json、backend_trace_*.json、physics_trial_*.jsonl：候选、执行、60 Hz 接触与物体运动。
- analysis/records.json：部位离线核验；controlled_summary.json：分组及配对统计。
- analysis/execution_stage_audit.json：按真实动作命令时间分段的接触与位移；target_motion_audit.json：闭合前目标推移审计。
