# 当前默认：针对性评分＋登记新后端

2026-11-26启动的1600次实验全部结束后，以其中成功率最高的 **focused** 为默认：321/400（80.25%），成功任务平均19.40秒。此次发布恢复的是实测源码，不按结果修改阈值，也没有运行挑选失败案例的补测。

## 默认配置与对照范围

[`approach_repair.json`](../cfg/contact_regions/approach_repair.json) 的 `runtime_overrides` 是实际运行开关：

| 配置 | 默认值 |
| --- | --- |
| `method` / `information` | `focused` / `focused` |
| `author_grasp_map` | `observed_obstacles` |
| `arm_configurations` / `balanced_search` | `true` / `true` |
| `reuse_view_evidence` | `true` |
| `coupled_observation_action` | `false` |
| `view_action_feedback` / `view_action_lookahead` | `false` / `false` |
| `contact_readiness` | `false` |

配置顶层的旧 `method` 名称只供演示模板选择；生成清单时由 `runtime_overrides.method=focused` 覆盖。常规demo与400场景入口均使用该默认值，不会自动跑其余三组。

四组视角相关源码全部保持 `da3dd2d52dbc5d7d4e3e8df86653031d63a6dcc4`。几何、区域和针对性三组是信息评分对照；耦合组还启用原发布版观察执行配对及合格参考抓法优先。后来的统一耦合评分没有装入这一版本。与旧1600结果比较时，后端也发生变化，属于系统比较。

## 针对性视角评分

在已见任务区域及潜在候选的双指接触附近估计补看收益，更重视证据较弱的手指；参考候选不以当前可执行为入场条件。几何信息、任务区域和接触效用结合后，再按共同的运动时间权重选择视角。已有视角深度证据复用保留。实际停止和执行仍通过原有质量、稳定性、部位约束与完整动作检查。

这使视角目标更接近“获得能形成合适抓法的信息”。本次针对性组进入执行352次，最终抓起321次；最终指定部位覆盖率44.36%，累计新增覆盖率/观察米为0.717。重遮挡与三个遮挡物的收益较明显，但这不是单模块因果消融，也不能保证下一次运行或新物体上的收益。

## 新后端的固定改动

实测登记的六个运行源码和四个测试文件按SHA-256逐文件恢复，校验值见[provenance.json](../results/github_views_new_backend400_20261126/provenance.json)。

- 累计可见深度中的障碍表面，过滤机器人和已知桌面，排除标注目标；未观察空间没有被当成完整已知几何。
- 预抓取移动与抬升使用观测障碍地图，并进行采样的全臂路径检查；末端最后6厘米接近保留实测的放宽地图策略，因此不声称全程无接触。
- 开启备选机械臂逆解与均衡候选搜索，共享原有候选规划次数及时间预算。新观测到来后可重新检查暂时受阻的动作。
- 保留实际位置接触补救，补救后从实际位置重新规划抬升。质量阈值0.8、12帧稳定历史、运动时间权重0.25等保持实测设置。

代码入口：[障碍地图](../src/active_grasp/observed_obstacles.py)、[执行](../src/active_grasp/author_execution.py)、[候选筛选](../src/active_grasp/candidate_screening.py)、[全臂检查](../src/active_grasp/camera_safety.py)。这些是对已有观测的有限检查，不是对未知障碍或连续全路径安全的证明。

## 复跑与结果

[400-case benchmark](../benchmarks/occlusion/README.md) 包含原始场景、顺序、种子、资产及固定标注；准备脚本只迁移本机资源路径，不重新生成几何。默认一次跑focused的400例。可选对照入口保留在同一份源码中。

[完整数据报告](../results/github_views_new_backend400_20261126/README.md) 汇总成功率与区间、成功用时、相机与关节运动、进入执行速度、执行后损失、分组、失败明细及同场景配对。统计定义与原始分析相同；全部1600条指标保留，没有筛除失败。

65项逻辑与接口测试通过；发布准备时四组共1600条参数及场景逐项匹配实测登记。原始运行结束时源码恢复成功，此次发布是用户授权后重新安装该登记后端。完整轨迹、原始日志和源码zip保留在本机，Git保存精简指标及哈希，不上传大模型权重或新视频。
