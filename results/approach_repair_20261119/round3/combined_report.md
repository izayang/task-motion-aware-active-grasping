# 候选、整臂评分与桌面免扣分区：组合验证

两组都启用同一桌面感知候选和整臂路径软评分。组间唯一开关是桌面代价的免扣分区：原设置手掌 3 mm、指尖 5 mm；表面接触优先设置为 0，代价权重仍为 10。触桌不增加硬否决，部位和物理成功判据没有改变。
对已知平面以下 1 mm 的指尖，新设置仅产生约 0.005 的优先级扣分；它不是把 1 mm 误差判成任务失败。

| 设置 | 抓起 | 部位抓起 | 扣除已确认预扰动后 | 全部尝试均时 | 中位数 |
|---|---:|---:|---:|---:|---:|
| 候选修正＋整臂评分 | 16/22 | 14/22 | 14/22 | 20.88s | 19.96s |
| 组合＋表面接触优先评分 | 19/22 | 18/22 | 17/22 | 20.81s | 20.09s |

预扰动审查标记是 10 mm 位移或 15° 旋转，仅用于筛选需人工核查的案例，不代表自动碰撞失败阈值。完整物理/部位结果与连续位移都保留。

| ID | 条件/部位 | 设置 | 部位抓起 | 时间 | 执行结果 | 闭合前位移/转动 |
|---:|---|---|---|---:|---|---:|
| 1 | 025_mug_yaw000_external / handle | 候选修正＋整臂评分 | True | 19.95s | succeeded | 0.0 mm / 0.0° |
| 2 | 025_mug_yaw000_external / handle | 组合＋表面接触优先评分 | True | 17.62s | succeeded | 0.0 mm / 0.0° |
| 3 | 025_mug_yaw000_external / body | 组合＋表面接触优先评分 | True | 19.29s | succeeded | 0.0 mm / 0.0° |
| 4 | 025_mug_yaw000_external / body | 候选修正＋整臂评分 | True | 22.86s | succeeded | 0.0 mm / 0.0° |
| 5 | 025_mug_yaw000_external / body_inner | 候选修正＋整臂评分 | True | 18.87s | succeeded | 0.0 mm / 0.0° |
| 6 | 025_mug_yaw000_external / body_inner | 组合＋表面接触优先评分 | True | 19.60s | succeeded | 0.0 mm / 0.0° |
| 7 | 025_mug_yaw090_external / handle | 组合＋表面接触优先评分 | True | 23.37s | succeeded | 10.1 mm / 17.3° |
| 8 | 025_mug_yaw090_external / handle | 候选修正＋整臂评分 | False | 23.69s | succeeded | 0.0 mm / 0.0° |
| 9 | 025_mug_yaw090_external / body | 候选修正＋整臂评分 | True | 18.10s | succeeded | 0.0 mm / 0.0° |
| 10 | 025_mug_yaw090_external / body | 组合＋表面接触优先评分 | True | 17.54s | succeeded | 0.0 mm / 0.0° |
| 11 | 025_mug_yaw090_external / body_inner | 组合＋表面接触优先评分 | True | 20.57s | succeeded | 0.0 mm / 0.0° |
| 12 | 025_mug_yaw090_external / body_inner | 候选修正＋整臂评分 | True | 17.71s | succeeded | 0.0 mm / 0.0° |
| 13 | 043_phillips_screwdriver_yaw000_external / handle | 候选修正＋整臂评分 | True | 19.12s | succeeded | 0.0 mm / 0.0° |
| 14 | 043_phillips_screwdriver_yaw000_external / handle | 组合＋表面接触优先评分 | True | 21.28s | succeeded | 0.0 mm / 0.0° |
| 15 | 043_phillips_screwdriver_yaw000_external / metal | 组合＋表面接触优先评分 | True | 22.10s | succeeded | 0.0 mm / 0.0° |
| 16 | 043_phillips_screwdriver_yaw000_external / metal | 候选修正＋整臂评分 | False | 18.94s | retreat_execution_failed | 0.4 mm / 3.7° |
| 17 | 043_phillips_screwdriver_yaw090_external / handle | 候选修正＋整臂评分 | True | 19.98s | succeeded | 0.0 mm / 0.0° |
| 18 | 043_phillips_screwdriver_yaw090_external / handle | 组合＋表面接触优先评分 | True | 19.52s | succeeded | 0.0 mm / 0.0° |
| 19 | 043_phillips_screwdriver_yaw090_external / metal | 组合＋表面接触优先评分 | True | 23.57s | succeeded | 0.0 mm / 0.3° |
| 20 | 043_phillips_screwdriver_yaw090_external / metal | 候选修正＋整臂评分 | True | 21.95s | succeeded | 0.0 mm / 0.2° |
| 21 | polyhaven_wooden_spoon_yaw000_external / handle | 候选修正＋整臂评分 | False | 20.18s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 22 | polyhaven_wooden_spoon_yaw000_external / handle | 组合＋表面接触优先评分 | True | 25.48s | succeeded | 0.0 mm / 0.0° |
| 23 | polyhaven_wooden_spoon_yaw000_external / bowl | 组合＋表面接触优先评分 | True | 33.30s | succeeded | 0.0 mm / 0.0° |
| 24 | polyhaven_wooden_spoon_yaw000_external / bowl | 候选修正＋整臂评分 | True | 30.66s | succeeded | 0.0 mm / 0.0° |
| 25 | polyhaven_wooden_spoon_yaw090_external / handle | 候选修正＋整臂评分 | True | 23.14s | succeeded | 0.0 mm / 0.0° |
| 26 | polyhaven_wooden_spoon_yaw090_external / handle | 组合＋表面接触优先评分 | True | 23.47s | succeeded | 0.0 mm / 0.0° |
| 27 | polyhaven_wooden_spoon_yaw090_external / bowl | 组合＋表面接触优先评分 | False | 19.04s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 28 | polyhaven_wooden_spoon_yaw090_external / bowl | 候选修正＋整臂评分 | False | 25.13s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 29 | 006_mustard_bottle_yaw000_external / body | 候选修正＋整臂评分 | False | 18.63s | succeeded | 0.1 mm / 0.1° |
| 30 | 006_mustard_bottle_yaw000_external / body | 组合＋表面接触优先评分 | False | 21.26s | succeeded | 1.1 mm / 0.6° |
| 31 | 006_mustard_bottle_yaw000_external / cap | 组合＋表面接触优先评分 | True | 15.17s | succeeded | 0.1 mm / 0.1° |
| 32 | 006_mustard_bottle_yaw000_external / cap | 候选修正＋整臂评分 | True | 15.27s | succeeded | 0.0 mm / 0.1° |
| 33 | 006_mustard_bottle_yaw090_external / body | 候选修正＋整臂评分 | True | 16.91s | succeeded | 0.0 mm / 0.0° |
| 34 | 006_mustard_bottle_yaw090_external / body | 组合＋表面接触优先评分 | True | 16.57s | succeeded | 0.0 mm / 0.0° |
| 35 | 006_mustard_bottle_yaw090_external / cap | 组合＋表面接触优先评分 | True | 15.34s | succeeded | 0.0 mm / 0.0° |
| 36 | 006_mustard_bottle_yaw090_external / cap | 候选修正＋整臂评分 | True | 16.36s | succeeded | 0.0 mm / 0.0° |
| 37 | 040_large_marker_yaw000_external / body | 候选修正＋整臂评分 | False | 27.95s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 38 | 040_large_marker_yaw000_external / body | 组合＋表面接触优先评分 | False | 22.71s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 39 | 040_large_marker_yaw000_external / cap | 组合＋表面接触优先评分 | True | 27.43s | succeeded | 0.0 mm / 0.0° |
| 40 | 040_large_marker_yaw000_external / cap | 候选修正＋整臂评分 | False | 22.12s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 41 | 040_large_marker_yaw090_external / body | 候选修正＋整臂评分 | True | 24.82s | succeeded | 0.0 mm / 0.0° |
| 42 | 040_large_marker_yaw090_external / body | 组合＋表面接触优先评分 | True | 17.34s | succeeded | 0.0 mm / 0.0° |
| 43 | 040_large_marker_yaw090_external / cap | 组合＋表面接触优先评分 | False | 16.30s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 44 | 040_large_marker_yaw090_external / cap | 候选修正＋整臂评分 | False | 16.90s | grasp_pose_not_reached | 0.0 mm / 0.0° |
