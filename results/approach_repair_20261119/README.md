# 接近/闭合修复的 154 次开发试验

三个批次独立统计，不能混合分母，也不能将它们当作官方 ActiveGrasp 论文基线。

| 目录 | 设计 | 尝试数 | 结果入口 |
|---|---|---:|---|
| `round1` | 恢复版、增加夹爪接近评分、再增加整臂路径评分；同种子 | 66 | [逐次报告](round1/controlled_report.md)、[汇总](round1/controlled_summary.json) |
| `round2` | 同一夹爪评分系统，仅比较新增贴桌候选；第二个种子 | 44 | [逐次报告](round2/proposal_report.md)、[汇总](round2/proposal_comparison.json) |
| `round3` | 两组都含候选与路径评分，仅比较桌面免扣分区 | 44 | [逐次报告](round3/combined_report.md)、[汇总](round3/combined_summary.json) |

最终当前组合：19/22 稳定抓起，18/22 部位通过，扣除确认的目标提前推移后 17/22；全部尝试平均 20.81 s。同批原桌面评分组合为 14/22 合格、20.88 s。失败、退步和提前推移案例均保留。

每轮含 `records_compact.json`（逐次记录字段投影）、`execution_stage_audit.json`、`target_motion_audit.json`、注册计划、评价配置和 `registered_source.zip`。第二/三轮的 `disturbance_review.json` 记录人工复核依据。`export_manifest.json` 提供原完整记录及源代码快照哈希。

**没有视频或完整观测录制文件。** 原始 RGB-D、60 Hz 物理状态和录像留在本机 `outputs/`；此目录足够查看数值证据，重新从物理帧做核验仍需要原始录制。历史计划中的绝对路径不作为跨机器启动入口，使用 [版本说明](../../docs/version_changes_20261119.md) 的注册命令。

本目录由 `tools/export_approach_repair_release.py` 从已完成批次导出，没有重跑或筛除失败。
