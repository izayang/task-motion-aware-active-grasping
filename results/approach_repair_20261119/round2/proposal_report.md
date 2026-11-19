# 桌面感知候选：第二种子 44 次配对验证

两组共享静止初始化、已知桌面、GraspGen、任务 NBV、夹爪接近软评分、候选稳定与执行规则。只改变是否加入由可见部位点云和已知平面构建的新候选。整臂路径评分均关闭。
新候选仍重新由相同判别器评分，满足原 0.8 阈值、可见双侧部位证据、禁止部位检查和 12 帧稳定历史。没有修改模型尺寸、物理参数或成功判据。

| 设置 | 稳定抓起 | 指定部位成功 | 全部尝试均时 | 30 秒内成功 |
|---|---:|---:|---:|---:|
| 夹爪接近评分 | 15/22 | 15/22 | 20.80s | 15/22 |
| 同一系统＋桌面感知候选 | 14/22 | 14/22 | 20.20s | 14/22 |

同条件初始状态、种子与配置配对核对已完成。不同种子的成功率不能与上一轮直接相减；该轮内部差异也只属于固定开发条件的初步证据。
异步相机/运动闭环即使同一网络种子仍存在运行差异。未实际生成新候选的条件若出现成败翻转，不能归因于新增提议；对应条件列在 proposal_comparison.json 的 nontriggered_outcome_disagreements。

| ID | 条件/部位 | 设置 | 新提议数 | 抓起/部位 | 时间 | 执行结果 | 闭合前最大移动 |
|---:|---|---|---:|---|---:|---|---:|
| 1 | 025_mug_yaw000_external / handle | 夹爪接近评分 | 0 | True/True | 17.90s | succeeded | 0.0 mm / 0.0° |
| 2 | 025_mug_yaw000_external / handle | 同一系统＋桌面感知候选 | 0 | True/True | 17.54s | succeeded | 0.0 mm / 0.0° |
| 3 | 025_mug_yaw000_external / body | 同一系统＋桌面感知候选 | 0 | True/True | 23.21s | succeeded | 0.0 mm / 0.0° |
| 4 | 025_mug_yaw000_external / body | 夹爪接近评分 | 0 | True/True | 18.64s | succeeded | 0.0 mm / 0.0° |
| 5 | 025_mug_yaw000_external / body_inner | 夹爪接近评分 | 0 | True/True | 20.10s | succeeded | 0.0 mm / 0.0° |
| 6 | 025_mug_yaw000_external / body_inner | 同一系统＋桌面感知候选 | 0 | True/True | 19.68s | succeeded | 0.0 mm / 0.0° |
| 7 | 025_mug_yaw090_external / handle | 同一系统＋桌面感知候选 | 0 | False/False | 20.32s | approach_execution_failed | 0.0 mm / 0.0° |
| 8 | 025_mug_yaw090_external / handle | 夹爪接近评分 | 0 | False/False | 17.85s | approach_execution_failed | 0.0 mm / 0.0° |
| 9 | 025_mug_yaw090_external / body | 夹爪接近评分 | 0 | True/True | 17.99s | succeeded | 0.0 mm / 0.0° |
| 10 | 025_mug_yaw090_external / body | 同一系统＋桌面感知候选 | 0 | True/True | 20.05s | succeeded | 0.0 mm / 0.0° |
| 11 | 025_mug_yaw090_external / body_inner | 同一系统＋桌面感知候选 | 0 | True/True | 19.57s | succeeded | 0.0 mm / 0.0° |
| 12 | 025_mug_yaw090_external / body_inner | 夹爪接近评分 | 0 | True/True | 18.01s | succeeded | 0.0 mm / 0.0° |
| 13 | 043_phillips_screwdriver_yaw000_external / handle | 夹爪接近评分 | 0 | True/True | 18.56s | succeeded | 0.0 mm / 0.0° |
| 14 | 043_phillips_screwdriver_yaw000_external / handle | 同一系统＋桌面感知候选 | 1811 | True/True | 18.02s | succeeded | 0.0 mm / 0.0° |
| 15 | 043_phillips_screwdriver_yaw000_external / metal | 同一系统＋桌面感知候选 | 1774 | False/False | 17.34s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 16 | 043_phillips_screwdriver_yaw000_external / metal | 夹爪接近评分 | 0 | True/True | 20.97s | succeeded | 0.0 mm / 0.0° |
| 17 | 043_phillips_screwdriver_yaw090_external / handle | 夹爪接近评分 | 0 | True/True | 20.29s | succeeded | 0.0 mm / 0.1° |
| 18 | 043_phillips_screwdriver_yaw090_external / handle | 同一系统＋桌面感知候选 | 2110 | True/True | 20.43s | succeeded | 0.0 mm / 0.0° |
| 19 | 043_phillips_screwdriver_yaw090_external / metal | 同一系统＋桌面感知候选 | 3016 | True/True | 23.07s | succeeded | 2.2 mm / 30.3° |
| 20 | 043_phillips_screwdriver_yaw090_external / metal | 夹爪接近评分 | 0 | True/True | 22.92s | succeeded | 0.0 mm / 0.3° |
| 21 | polyhaven_wooden_spoon_yaw000_external / handle | 夹爪接近评分 | 0 | False/False | 18.27s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 22 | polyhaven_wooden_spoon_yaw000_external / handle | 同一系统＋桌面感知候选 | 1783 | False/False | 17.84s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 23 | polyhaven_wooden_spoon_yaw000_external / bowl | 同一系统＋桌面感知候选 | 2963 | False/False | 22.60s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 24 | polyhaven_wooden_spoon_yaw000_external / bowl | 夹爪接近评分 | 0 | False/False | 28.55s | retreat_execution_failed | 0.0 mm / 0.0° |
| 25 | polyhaven_wooden_spoon_yaw090_external / handle | 夹爪接近评分 | 0 | True/True | 28.66s | succeeded | 0.0 mm / 0.0° |
| 26 | polyhaven_wooden_spoon_yaw090_external / handle | 同一系统＋桌面感知候选 | 1773 | True/True | 21.73s | succeeded | 0.0 mm / 0.0° |
| 27 | polyhaven_wooden_spoon_yaw090_external / bowl | 同一系统＋桌面感知候选 | 2403 | False/False | 19.01s | grasp_pose_not_reached | 2.4 mm / 10.6° |
| 28 | polyhaven_wooden_spoon_yaw090_external / bowl | 夹爪接近评分 | 0 | False/False | 26.80s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 29 | 006_mustard_bottle_yaw000_external / body | 夹爪接近评分 | 0 | False/False | 20.62s | failed | 143.4 mm / 120.3° |
| 30 | 006_mustard_bottle_yaw000_external / body | 同一系统＋桌面感知候选 | 0 | True/True | 17.56s | succeeded | 0.1 mm / 0.1° |
| 31 | 006_mustard_bottle_yaw000_external / cap | 同一系统＋桌面感知候选 | 0 | True/True | 15.19s | succeeded | 0.0 mm / 0.1° |
| 32 | 006_mustard_bottle_yaw000_external / cap | 夹爪接近评分 | 0 | True/True | 15.32s | succeeded | 0.1 mm / 0.1° |
| 33 | 006_mustard_bottle_yaw090_external / body | 夹爪接近评分 | 0 | True/True | 17.65s | succeeded | 0.0 mm / 0.0° |
| 34 | 006_mustard_bottle_yaw090_external / body | 同一系统＋桌面感知候选 | 0 | True/True | 17.98s | succeeded | 0.0 mm / 0.0° |
| 35 | 006_mustard_bottle_yaw090_external / cap | 同一系统＋桌面感知候选 | 0 | True/True | 16.35s | succeeded | 0.0 mm / 0.0° |
| 36 | 006_mustard_bottle_yaw090_external / cap | 夹爪接近评分 | 0 | True/True | 15.36s | succeeded | 0.0 mm / 0.0° |
| 37 | 040_large_marker_yaw000_external / body | 夹爪接近评分 | 0 | False/False | 29.57s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 38 | 040_large_marker_yaw000_external / body | 同一系统＋桌面感知候选 | 4158 | False/False | 35.71s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 39 | 040_large_marker_yaw000_external / cap | 同一系统＋桌面感知候选 | 1424 | True/True | 26.11s | succeeded | 19.3 mm / 27.1° |
| 40 | 040_large_marker_yaw000_external / cap | 夹爪接近评分 | 0 | True/True | 26.57s | succeeded | 0.0 mm / 0.0° |
| 41 | 040_large_marker_yaw090_external / body | 夹爪接近评分 | 0 | True/True | 20.54s | succeeded | 0.0 mm / 0.0° |
| 42 | 040_large_marker_yaw090_external / body | 同一系统＋桌面感知候选 | 2584 | False/False | 18.81s | retreat_execution_failed | 0.0 mm / 0.0° |
| 43 | 040_large_marker_yaw090_external / cap | 同一系统＋桌面感知候选 | 1388 | False/False | 16.37s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 44 | 040_large_marker_yaw090_external / cap | 夹爪接近评分 | 0 | False/False | 16.49s | grasp_pose_not_reached | 0.0 mm / 0.0° |

## 目标预扰动复核

第 19、39 次虽然抓起并通过部位核验，但闭合前发生明确转动或推移，不计为符合用户要求的无预扰动任务成功。新增候选组从 14/22 部位抓起降为 12/22 未见此类明显预扰动。原物理/部位指标不覆盖，依据见 disturbance_review.json。
