# 项目文档索引

当前项目入口是根目录 [README](../README.md)。历史实验不自动成为最新默认设置。

| 文档 | 用途与状态 |
|---|---|
| [当前针对性评分＋新后端](focused_new_backend_20261127.md) | 默认focused不耦合；同一400场景321次抓起，完整1600次指标与复跑入口 |
| [历史观察执行耦合版](coupled_observation_action.md) | 旧后端400场景对照、有限预算配对评分和证据复用；当前默认关闭耦合 |
| [历史条件补选版](conditional_candidates_20261119.md) | 100 场景单版本验证：抓起 81/100，成功均时 19.01 秒；默认配置、有限预算与失败分析 |
| [历史接触姿态修正版](contact_refinement_20261119.md) | 100 场景配对结果：抓起 68/100，成功均时 21.19 秒 |
| [方向候选及历史开发实验](contact_alternatives_20261119.md) | 原 22 条件及接触修正探索过程，时间／成功口径需区分 |
| [相关方法与指标对照](task_grasp_comparison_20261119.md) | 部位主动抓取相关工作及可比性 |
| [上一版执行修复](version_changes_20261119.md) | 相对 GitHub speedup 的文件、运行入口、结果和验证清单 |
| [接近与闭合排查](approach_closure_diagnosis_20261119.md) | 当前 154 次受控试验，直接失败原因与修复结果 |
| [针对性评分与速度优化](focused_efficiency_20261118.md) | 后续 64 次四组对照：计算提速、接触证据评分和少量沿途信息；含独立效果与局限 |
| [历史 GraspGen 实验](graspgen_night_experiments_20261118.md) | 历史 224 次闭环实验、当时推荐配置和边界 |
| [GraspGen 接入](graspgen_closed_loop.md) | 后端、坐标变换、评分接口；首轮实现说明 |
| [接触部位任务](part_conditioned_grasping.md) | 可见标注、历史融合、物理部位核验 |
| [部位标注](contact_regions.md) | 五类活动物体、退役记录与交互检查界面 |
| [相关工作](contact_region_related_work.md) | 指定部位抓取的论文与开源线索 |
| [杯柄诊断](mug_handle_diagnosis.md) | VGN 候选与遮挡失败分析 |
| [执行器对齐](execution_alignment.md) | 执行逻辑及碰撞设置的历史对照 |
| [安装与工作区](setup.md) | 本机运行依赖、下载与迁移限制 |

较早的 `task_motion_pilot.md`、`path_information_experiment.md`、`reobservation_diagnosis_20261117.md` 和 `workspace_knowledge_experiment.md` 保留为研究过程。尤其人工已知空域方案已被否决为主方法，不能引用其结果代表当前能力。

文档内标为“本机附件”的历史数据没有上传，路径相对原工作区；它们不是 GitHub 网页链接。当前 2026-11-18 的精简报告已收进 [results](../results/graspgen_20261118/README.md)，演示收进 [demos](../demos/graspgen_20261118/README.md)。
