# 2026-11-18 实验快照

这是四轮共 224 次正式试验的轻量报告。每个子目录提供逐次结果、配对统计和当时的预登记计划／源码哈希。计划内 `${ORIGINAL_WORKSPACE}` 表示当时本机工作区；这些是历史证据，不是迁移后可直接运行的配置。

- [首轮 80 次后端与信息评分](paired_80/paired_report.md)
- [共享执行器 80 次](controlled_execution_80/paired_report.md)
- [桌面软代价 32 次](support_cost_32/paired_report.md)
- [推荐版本最终 32 次对照](support_selection_32/paired_report.md)

默认运行配置是 [graspgen_recommended.json](../../cfg/contact_regions/graspgen_recommended.json)。推荐组 15/16 抓起、11/16 严格部位成功、27.94 秒；物理碰撞保留但不要求全程无环境接触。当前仓库迁移只改变依赖和路径组织，未重调算法。

原始接触／关节记录、模型原始输出和每批注册源码 ZIP 保留本机，没有因上传清理而删除。视频是解释性样例，不替代统计。
