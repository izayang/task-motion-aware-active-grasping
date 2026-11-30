# 历史 1600 次完整结果归档补充

这批实验是 2026-11-26 的 geometry / region / focused / coupled 各 400 次，包含用户要求的“针对性评分＋我的后端”。原精简报告已经随 `3bc7cfc` 发布；2026-11-30 追加本目录保存当时完整分析字段及原始汇总记录，未重跑或重新选择 case。

| 组别 | 物理抓起 / 400 |
| --- | ---: |
| geometry | 303 |
| region | 297 |
| focused（针对性信息评分，不耦合） | 321 |
| coupled（包含参考抓法优先） | 301 |

[原可读报告](../README.md) · [原完整分析 HTML](analysis/index.html) · [完整逐例分析](analysis/cases.json) · [汇总](analysis/summary.json) · [配对](analysis/paired.json) · [源验证](provenance/source_restoration.json)

`records/{geometry,region,focused,coupled}.json.gz` 是全部 1600 条原始汇总运行记录的逐字节无损压缩，包括候选/验证/执行/视角决策与反馈记录；`plans/` 保存四组计划、协议、有效参数、运行后源码核验及帧文件索引。`analysis/` 原样保存原完整分析结果，补齐原精简导出未包含的字段。原精简文件保留，未覆盖。

这些成功数保持**物理抓起**口径。在线任务部位约束开启，但旧报告没有新增 2000 批次同等的独立严格部位接触认证，不能作为严格任务成功率使用。前三组共享登记用户后端，coupled 另含合格参考抓法优先规则，不是四组纯单公式消融。视角源码 `da3dd2d`，后端登记快照 `9eb394ca3541d23144044fc67f9160513ab91924`；详见登记与公平性文件。旧统计的 bootstrap 次数按其自身字段解读，不冒充新增报告的 40000 次统计。

逐帧深度/标签/相机位姿 NPZ、物理 JSONL、逐帧 backend/part trace、权重及 ROS 日志保留本地，未上传 Git。保留的绝对路径用于来源追溯，不是 GitHub 下载地址。完整汇总记录不等于全部原始帧；下载仓库本身不足以重算全部物理/重建审计。

压缩文件解码示例：`gzip -dc records/focused.json.gz > /tmp/historical_focused400.json`。

与另批 [2000 次五组结果](../../nightly2000_20261129/README.md) 共同的 [发布文件 SHA256 清单](../../nightly2000_20261129/publication_manifest.json) 和标准库验证脚本 `tools/reporting/verify_experiment_publication.py` 检查所有 3600 条记录、计数、压缩完整性及文件链接。两批数据分别保留，不混合后端或成功定义。
