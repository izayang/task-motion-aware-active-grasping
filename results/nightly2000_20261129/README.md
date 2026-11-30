# 2026-11-29/30：五组 × 400 场景，2000 次实验

2000 次仿真和离线分析均完成。主指标是 **严格任务成功 `task_success`：物理抓起，且实际接触符合指定部位；有方向约束时也须满足方向**。抓起但部位不合格不计主成功。障碍接触不直接扣主成功，干净成功另报。

[完整 HTML 报告（下载后打开）](results/index.html) · [全部逐例指标](results/cases.json) · [汇总](results/summary.json) · [配对比较](results/paired.json) · [独立验收](results/delivery_validation.json) · [三个开关的逐例核对](configuration_audit.json)

## 主要结果

每组分母均为 400。时间为各组**自己的严格任务成功集合**的 `search_time + grasp_time`，不含重置和失败尝试；不能用旧里程碑里的物理成功均时替代。

| 视角评分 | 执行后端 | 严格任务成功 | 95% Wilson 区间 | 严格成功均时 / s | 物理抓起（辅助） |
| --- | --- | ---: | ---: | ---: | ---: |
| 队友 VOI-TAMP v3.3 | 队友 `0084d3b` | 315/400（78.75%） | 74.48–82.48% | 17.600 | 317/400 |
| 针对性信息评分 focused | 队友 `0084d3b` | 323/400（80.75%） | 76.60–84.31% | 17.884 | 325/400 |
| 几何 NBV | 队友 `0084d3b` | 325/400（81.25%） | 77.13–84.77% | 18.497 | 327/400 |
| 任务区域 NBV | 队友 `0084d3b` | 316/400（79.00%） | 74.74–82.71% | 17.842 | 323/400 |
| 队友 VOI v3.3 评分移植 | 用户后端 `3bc7cfc` | 314/400（78.50%） | 74.21–82.24% | 19.850 | 318/400 |

前四组是同一队友控制执行栈上的视角排序比较。后三种历史信息评分通过进程内 adapter 替换 `voi_view_order`；内部 `method=focused`、`information=focused` 用于保持共享控制流程，实际评分由 `view_scoring` 区分。第五组仅移植队友评分，使用用户原候选生成、12 帧稳定要求、完整观察规划、四次相机安全检查、停止、有限恢复和执行。两种后端的反馈、候选、停止和规划均有差异，**不能把五组比较称为单一执行函数消融**。

## 队友要求核对的三个独立开关

以下结论核对了全部 2000 条完成记录、登记计划、实际 attempt 计划以及与登记 SHA256 一致的冻结源码；不是根据方法名称推测。逐事件证据、case ID、触发帧、恢复帧和最终停止原因见 [configuration_audit.json](configuration_audit.json)。

| 组别（每组 400） | `observation_protocol` | `voi_early_stop` | `approach_occluder_soft_rank` | clearance 推迟事件 / 对应恢复 |
| --- | --- | --- | --- | ---: |
| VOI＋队友后端 | `voi_g4` | `true` | `true` | 58 / 58 |
| focused＋队友后端 | `voi_g4` | `true` | `true` | 60 / 60 |
| geometry＋队友后端 | `voi_g4` | `true` | `true` | 60 / 60 |
| region＋队友后端 | `voi_g4` | `true` | `true` | 64 / 64 |
| VOI 评分＋用户后端 | 字段未设置，未实现该协议分支 | 字段未设置；未启用，adapter 拒绝真值 | 字段未设置；未接入队友 soft-rank 分支 | 0 / 0 |

“未设置”是原始记录中不存在字段，并非把不存在的值伪写成显式 `false`。用户冻结版本的配置入口和控制器不实现这三个队友开关；其自身的接近检查、候选排序及有限恢复仍然存在。评分 facade 只读映射 `blocked_until` 与 bounded recovery 为评分输入，不安装队友恢复控制器。

三个开关的职责不同：`observation_protocol=voi_g4` 选择 VOI 观察与恢复分支；`voi_early_stop` 允许额外的早期候选就绪判定；`approach_occluder_soft_rank` 控制接近阶段的遮挡软排序及相关运动预算。不能用其中一个开关推断另外两个。

队友提出的风险确实存在于**另一种配置组合的代码路径**：若在队友代码中开启 `voi_early_stop`，但 `observation_protocol` 不是 `voi_g4`，早期且尚无历史稳定候选的验证可能返回 `early_stop_deferred_for_clearance`；普通 `begin_candidate_recovery` 不接收这个原因，搜索循环可能直接返回失败。不能仅凭该原因名称就声称一定延迟验证。

**本次 2000 没有运行上述混合开关组合。** 前四组全部走 `voi_g4` 分支，242 次推迟均对应 `voi_early_defer_to_full_window`，全部继续观测到指定恢复帧，后续验证没有早于该帧。精确规则是 **`validation_after = max(frame + 2, T)`，`T=12`**：231 次恢复门槛为 12 帧，另 11 次在第 11 帧触发，门槛是第 13 帧。因此“统一推迟到 12 帧”并不精确；达到门槛也不保证立即成功执行。第五组未启用这个提前停止分支，日志中该原因与对应恢复事件均为 0。

源码证据随数据冻结保存：[队友配置赋值](configuration_sources/teammate/scripts/part_grasp/run_trials.py)、[队友恢复与终止分支](configuration_sources/teammate/src/active_grasp/feedback_controller.py)、[clearance 原因的产生条件](configuration_sources/teammate/src/active_grasp/observed_motion_selection.py)、[用户配置入口](configuration_sources/current/scripts/part_grasp/run_trials.py)、[评分移植 adapter](source_snapshots/outputs/lizi_score_current_adapter_20261129.py)。各文件 SHA256 已与原登记核对。本项检查解决该开关疑问，不证明任意配置组合都正确或多轮运行稳定。

## 配对结论与汇报范围

同场景共同严格成功的 VOI＋队友后端与 VOI＋用户后端共有 278 例，均时分别为 17.213 s 与 19.483 s，配对差为 −2.270 s，95% bootstrap 区间为 [−2.626, −1.910] s。严格成功率差仅 +0.25 个百分点，区间 [−4.00, +4.50] 个百分点，不能据此声称成功率显著提高。这是后端系统比较，不是仅替换执行函数的因果结论。

本批固定使用原 400 个开发场景、顺序、种子、资产和部位标注：五物体各 80，十任务各 40，轻/中/重遮挡 133/133/134，2/3 障碍各 200。并非独立留出集，也不是多轮重复实验。前四组每组 8 批 × 50、每批 fresh ROS；第五组在前 1600 验收通过后完成 14 项预检，再单次 fresh ROS 连续 400。不得忽略运行批次差异。

队友既有公开 v3.3 汇总的物理抓起为 326/400、均时 19.059 s；本次复现为 317/400、物理成功均时 17.610 s。公开记录只有汇总，没有同版本逐 case 原始结果，不能报告逐 case 复现一致率或多轮稳定性。该公开结果不计入本次 2000。

## 指标和审计完整性

79 项原指标合同逐项验收通过：[原合同](source_snapshots/outputs/lizi_score_on_current_20261129/metric_contract.json)、[验收清单](results/metric_acceptance.json)、[验证结果](results/validation.json)。原合同的物理主指标展示优先级已被用户授权的 [报告口径修订](reporting_policy_amendment_20261130.json) 覆盖；原指标及原合同均保留。

- [summary.json](results/summary.json)：严格/物理/干净成功、Wilson 区间，各自成功和全尝试时间运动分布，search/grasp 拆分、观察换位、MoveIt 调用、排序耗时、帧数、掉落及物体/部位/遮挡/障碍数分组。
- [paired.json](results/paired.json)：共同物理与共同严格成功配对、胜负平、失败原因配对差。队友统计使用 40000 次 bootstrap；原有运动/碰撞等 5000 次指标及其他保留统计分别标明，不能混称全表统一 40000 次。
- [contacts.json](results/contacts.json)、[execution_funnel.json](results/execution_funnel.json)：交接、实际运动、执行后损失、分阶段/非手指接触、力、穿透、接触时长、遮挡物位移；碰撞分母覆盖全 case、双方进入执行、共同物理成功和共同严格成功，未执行不能作为无碰撞优势。
- [cases.json](results/cases.json)、[failures.json](results/failures.json)、[strict_audits.json](results/strict_audits.json)：全部 2000 例、失败明细、接触力部位审计与覆盖率。[coverage_errors.json](results/coverage_errors.json) 为空，未静默删除缺失指标。
- [recording_inventory.json](results/recording_inventory.json)：本地逐帧深度、标签、相机位姿、关节记录及物理接触文件定位与帧数；[视角决策完整下载索引](results/view_decisions.json.download.json) 保存完整视角评分/轨迹决策导出。

部位评估器保持冻结：最后 30 帧 / 0.5 秒，每根手指的目标物接触力至少 50% 落在指定区域或既有手指尺度沿表面边界邻域。允许偶发跨界接触，不是每个接触点零容差。不得把碰撞率与主任务成功率混为一谈。

首组 `attempt_001` 缺少被 Git 忽略的 GraspGen 权重，完成 0 例后退出；复制同 SHA256 权重并登记基础设施修复，保留原失败记录，`attempt_002` 续跑。分析另有一次离线修订：用户后端 case 264（trial 327）控制器结束时未抓起，录制尾部继续演化后才抬起，原分析错误地要求两时刻一致。修订以已记录的控制器结束物理步核验，不将该例升级为成功。详见 [时刻边界差异](results/outcome_boundary_discrepancies.json)、[分析修订登记](offline_analysis_revision_001.json) 和 [原失败材料](provenance/offline_revision_001)。没有改算法、阈值或已冻结部位评估器，没有为补分析重跑仿真。

## 下载内容与复核

本目录上传完整分析 JSON、全部 2000 条原始汇总运行记录（`records/` 下 gzip 文件或分卷）、完整视角决策导出、登记/实际计划、配置、源码哈希、离线分析源码及修订记录。原始汇总记录中的在线 `task_success` 等字段保留原值；**报告结论以离线 `results/cases.json` 的严格审计为准**。

每份 `.json.gz` 是原 JSON 的逐字节无损压缩。较大的视角决策和用户后端记录压缩后按顺序分卷，每卷不超过 45 MB，旁边的 `.download.json` 给出顺序与校验值；在本目录执行：

```bash
cat results/view_decisions.json.gz.part* | gzip -dc > /tmp/view_decisions.json
cat records/voi_current.json.gz.part* | gzip -dc > /tmp/voi_current_trial_records.json
python ../../tools/reporting/verify_experiment_publication.py
```

**逐帧深度/标签 NPZ、物理 JSONL、逐帧 backend/part trace、模型权重、ROS 日志和缓存没有上传 Git**，完整原件仍在实验工作区。上传的逐例指标和汇总决策不能替代这些原始帧文件；仅凭 GitHub 下载不能重新计算全部深度覆盖与接触审计。内部绝对路径是保留的原始来源定位，不是远端下载地址。[publication_manifest.json](publication_manifest.json) 记录来源及导出 SHA256、压缩方式和本地保存边界。HTML 仅重定位大文件下载链接，数值未改动。

`source_snapshots` 是历史执行/分析源码快照，不是安装入口。完整离线重分析还需原本地帧数据、冻结的两套仓库和原 ROS/Python 环境；发布验证脚本仅需 Python 标准库，不运行仿真。实验分别固定于 `0084d3b54b0315eb3779449222ebe975baea7cfd` 和 `3bc7cfcd273dab02629aeff19af9e4326e5ee7fd`，不是当前 GitHub 分支 HEAD。发布分支只追加结果与文档，未把远端新源码装入实验环境。

## 另行归档的历史 1600

[2026-11-26：针对性评分＋用户后端和其他评分的 1600 次](../github_views_new_backend400_20261126/README.md) 是另一批数据，本次补齐 [完整原始汇总记录、计划和未删字段的分析](../github_views_new_backend400_20261126/archive/README.md)。其物理抓起为 geometry 303、region 297、focused 321、coupled 301（各 400）；原报告没有本批同等的独立严格部位认证，不能把这四个物理数改称严格任务成功，也不合并成一张无后端区分的排名。
