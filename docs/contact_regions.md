# 接触区域标注与临时放宽碰撞限制

当前范围更新（2026-11-23）：杯子、螺丝刀、木勺、瓶子、粗记号笔，共 **5 类物体、10 种部位任务**。杯子仅保留：

| 任务 ID | 允许部位 | 定义 |
|---|---|---|
| `handle` | `[1]` 杯柄 | 杯身不在允许区域内 |
| `body` | `[2]` 杯身 | 全部非杯柄表面：内外壁、杯口和杯底；不要求一指内壁、一指外壁 |

两种任务默认不限接近方向。原内壁及杯底标签合并到杯身，杯柄边界和物理模型不变；`body_inner` 不再是活动任务。标注生成器、可见标签输入、任务配置与交互页面统一使用修订 3。
当前两朝向烟雾测试为 20 条件。保存的 100 个布局仍可复用，但合并后的杯身任务有 13 条、杯柄 7 条；这只是布局回归集，不是重新平衡后的正式实验。旧杯身部位遮挡率已移除，正式对照应重新测量并平衡任务分布。
历史批次保留当时的任务及冻结标注，不用新标签重新解释过去的成功率。

今后的部位成功核验统一使用 [evaluation.json](../cfg/contact_regions/evaluation.json)：
稳定抓起，末段每根手指的主要接触力位于指定部位及手指尺度的边界邻域。
邻域按实际手指宽度的一半沿模型表面扩展；这是一种粗粒度部位归属近似，不是压力接触斑测量。
每指按末段整段接触力累计，至少一半来自上述区域即可；允许附带接触和单帧变化。
撤销上一轮 8 mm 映射／2 mm 距离差的一票否决规则；原始映射距离只保留作诊断。
这些变更只影响离线评价。在线观察、抓取与碰撞设置未改。

以下为 2026-11-17 起各阶段的开发记录，物体数量和指标按当时配置描述。

2026-11-17。本轮在既有开发仓库中修改；干净原版未改动。
当前已有 **六个物体的接触区域标注和交互检查界面**，随后开始无部位约束拾取诊断。
标签已接入在线任务评分、候选筛选和抓取执行；输入仍只包含当前及过去实际可见的标签。历史六物体标注经用户确认，当前范围为五物体。

用户随后完成检查：其他五个物体可以保留，勺头中部有异常鼓包。
核对未修改的 Google 16k 原始网格和页面简化网格后，确认两者都有同一鼓包，
不是标注或页面降面造成。对比图为 `data/contact_regions/review/spoon-mesh-comparison.png`。
检查决定记录于 `data/contact_regions/review_decisions.json`，生成器读取该记录更新目录及界面状态。
经用户同意，现已用 Poly Haven 的 Wooden Spoon（Ronnie Barter，CC0）替换目录和页面中的旧勺子。
旧 `031_spoon` 文件仅保留作问题追溯，不再是六物体目录的一员，也不进入后续实验。
新模型保留原尺寸约 27.8 cm 长、8.7 cm 最大宽度、2.5 cm 整体高度；只做 Y-up 到 Z-up 的刚体坐标转换。
检查了凹面、背面和侧面，没有原先的局部大鼓包。合并 UV 接缝的重合顶点后，网格为一个闭合、法向一致的连通体。
这仅是几何检查，不代表夹爪可以在所有指定部位完成抓取；用户随后确认保留新木勺并要求开始测试。

## 物体与任务

| 物体（资产编号） | 允许接触区域预设 |
|---|---|
| 杯子 `025_mug` | 仅杯柄；仅杯身外壁；杯身外壁＋内壁 |
| 螺丝刀 `043_phillips_screwdriver` | 仅握柄；握柄以外的金属杆＋刀头 |
| 锤子 `048_hammer` | 仅木柄；仅金属锤头（含拔钉爪） |
| 锅铲 `033_spatula` | 仅握柄；仅铲面；握柄＋连接杆 |
| 木勺 `polyhaven_wooden_spoon` | 仅勺柄（全部非勺头区域）；仅勺头 |
| 瓶子 `006_mustard_bottle` | 仅瓶身；仅瓶盖／出料嘴 |

共 15 个任务预设。这里的“＋”表示允许区域的并集；两指接触点都应在并集内，
不要求每个部件都接触。例如“外壁＋内壁”允许一内一外，也允许两个接触点都在外壁。
该定义已用于拾取后的接触核验，尚未作为在线执行条件。
按用户后续要求，杯口不再独立标注：外侧归入杯身外壁，内侧归入杯子内壁；“外壁＋内壁”包含整个杯口。
原杯口面按其到相邻上部内、外壁的距离延伸标签，其他面的标签不变。杯底内侧和杯底外侧仍独立保存。
用户检查时重点看杯柄根部和工具柄与金属部分的分界。

## 交互检查

检查页面位于 `data/contact_regions/review/index.html`，可直接用浏览器打开；
也可在本仓库运行 `python -m http.server 8766 --bind 127.0.0.1 --directory data/contact_regions/review`，
访问 `http://127.0.0.1:8766/index.html`。

支持拖拽旋转、滚轮/滑块缩放、俯视/侧面、物体/任务切换、全部部件显示和仅显示选区。
点击表面可读取部件及其对应的原模型面编号。页面用于检查，不会把标签标为已批准，也不提供刷涂编辑。

## 数据与可复现性

- 原始模型：`data/contact_regions/raw/`，五个在用 YCB Google 16k 模型与 Poly Haven 木勺 glTF；米制、原尺寸未缩放。
- 下载记录：YCB 在 `data/contact_regions/sources.json`；木勺在 `raw/polyhaven_wooden_spoon/provenance.json`，含下载 URL 和 SHA-256。
  木勺转换后的 OBJ 位于 `prepared/polyhaven_wooden_spoon/geometry.obj`，转换记录为同目录 `conversion.json`。
- 原始逐面标签：`data/contact_regions/annotations/<id>.npz` 中的 `face_part_ids`。
  第 i 项对应未处理 OBJ 按原顺序加载后的第 i 个三角面。读取用 `trimesh.load(..., process=False)`。
- 同名 JSON 和 `catalog.json` 保存部件名称、允许区域集合、源文件哈希、面积及检查状态。
- 标注方式为离线人工定义的部件边界加几何分割。杯子通过去除杯口后的表面连通性区分内外壁；
  工具用人工确认的轴向分界，并修正锤头拔钉爪。这些资产标注规则不用于在线选择视角。
- 五个 YCB 模型页面使用按部件分别简化的预览网格；新木勺页面保留全部 6,576 个三角面。
  点击的原始面编号是同部件内最近面映射，不是逐像素精确对应。
  正式标签保存五个 YCB 模型各 16,384 面、木勺 6,576 面，共 88,496 面。
- 木勺是整体木制品，两个部位按功能划分，不声称存在塑料/金属材料分界。
  2026-11-18 按用户要求合并：在转换后的米制坐标中，勺头 `y < 0.030`，其余全部为勺柄。
  原颈部 185 面归入勺柄；勺头 5311 面不变，勺柄共 1265 面。保留 ID 1/3，删除 ID 2 和旧 `handle_stem` 任务。
  以三角面中心判定，标签覆盖正反两面。该数值仅用于离线标注这一个资产。

从本仓库重新生成：

```bash
python scripts/download_replacement_spoon.py
../.conda/occlusion-demo/bin/python scripts/prepare_replacement_spoon.py
../.conda/occlusion-demo/bin/python scripts/annotate_contact_models.py
python scripts/build_contact_review.py
```

已下载的源文件无需反复下载；`download_replacement_spoon.py` 会核对官方文件 MD5 并保存 SHA-256。

`contact-region-review.html` 是内嵌检查视图的源片段；`index.html` 是其独立浏览器包装。
生成脚本会同步更新两者。历史批次分析优先读取 `registered_source.zip` 中的旧标注，避免用新定义改写历史结果。
标注及可视化尚不意味着相应部位一定可被当前夹爪/VGN 稳定抓取。物体未为提高成功率而任意缩放。

## 在线信息边界（后续接入约定）

本阶段不实现物体姿态估计。仿真渲染器可使用完整模型和真值位姿生成当前相机能看到的部件标签，
但在线策略只能接收当前 RGB-D、首个可见表面的部件标签，以及历次实际观测累计的信息。
模型背面标签、遮挡处完整几何和物体真值位姿不传给在线策略。
这属于“提供理想可见部件标注”的实验条件，不应称为自动部件识别；所有同层对照须共享该条件。
过去观测允许保留，并随相机位姿融合。它不等于把未观察空间直接设为空闲。
上述可见标签渲染和融合接口尚待接入。当前新增的是无部位约束拾取及离线实际接触核验。

## 六物体拾取诊断（2026-11-17）

六种物体各两个朝向，对比原版完整闭环与当前开发版，共 24 次。保持原尺度，无额外遮挡、无接近方向或部位约束。
原版抓起 9/12，开发版 4/12。此轮不是部位 NBV 实验，也不是论文原场景成功率复现。
螺丝刀、锅铲在原版中均为 2/2，在开发版中均为 0/2；执行前日志出现目标地图分离失败或地图碰撞拦截。
木勺两法均 0/2，需要单独排查薄几何的候选与执行。不能据这轮声称开发版在新资产上已有提升。

[完整实验报告](../../outputs/contact_regions_20261117/six_objects_v1/analysis/report.md) 包含逐次结果、耗时、实际接触部位与失败日志。
[相关工作与接入建议](contact_region_related_work.md) 说明 ThinkGrasp、GraspMolmo、AffordGrasp 和 Contact-GraspNet 可借鉴的接口。
源码与工具位于 `scripts/contact_smoke/`；原版仓库保持干净，修改继续位于本开发仓库。

## 第一轮放宽：未知区域门槛与障碍膨胀（已完成）

第一轮 `MotionCostFeedbackController` 使用 `observed_geometry_only`，但仍保留完整动作检查：

| 项目 | 历史严格配置 | 本轮放宽配置 |
|---|---|---|
| 动作通道必须有自由空间观测证据的比例 | 至少 90% | 关闭额外门槛，不再为它补看 |
| 环境障碍额外膨胀 | 7.5 mm | 0 mm |
| 已知地图的 MoveIt 碰撞检查、关节限制 | 保留 | 保留 |
| 接近与抬升完整动作检查 | 保留 | 保留 |
| 仿真实体碰撞、接触记录 | 保留 | 保留 |

因此本轮关闭的是造成保守补看的附加检查，不是让物体或机械臂在仿真中互相穿透。
该门槛原本是硬判定，不能仅通过减小评分权重解决。
关闭时记录 `check_enabled=false, samples=0, free_fraction=0`，不伪造空闲观测证据。
配置和逐次验证日志记录所用 profile。未重新引入人工上方空域先验。

恢复旧设置可传 `collision_profile="strict_depth_evidence"`，或对控制器调用
`controller.configure_collision_profile("strict_depth_evidence")`。
基础 `FeedbackGraspController` 的历史缺省值未改变，修改限定在当前运动代价开发控制器。
本轮 JSON 配置 `cfg/contact_regions/development.json` 记录开发设置；它是配置说明，
不是已实现的六物体实验启动器。运动代价保留选定的 0.25 / trajectory_time / normalized_difference，
启动现有实验仍需显式加载相应运动目标。

## 第二轮放宽：抓取阶段对齐原版 ActiveGrasp

用户指出第一轮仍过于保守，因此当前开发控制器新增并默认采用
`grasp_execution_profile="activegrasp"`。这是替换抓取检查与执行分支，
**不是简单把某个碰撞距离阈值调小**。

| 阶段 | 旧开发版 `checked` | 新开发版 `activegrasp` |
|---|---|---|
| 相机运动 | 观测地图上的规划与碰撞检查 | 相同，保留 |
| 稳定抓取候选 | 在线 VGN、12 帧历史 | 相同，保留 |
| 执行前目标分离 | 必须从地图中分出可授予手指接触许可的目标 | 不以此作为门槛 |
| 接近、闭合后抬升 | 先完成整段动作预检查 | 采用原版执行顺序 |
| 预抓取规划地图 | 扩展观测地图 | 原版局部 TSDF 凸包 |
| 预抓取规划之后 | 保留环境地图，处理目标接触与附着 | 原版流程清除规划地图，再接近、闭合、抬升 |
| 仿真实体碰撞 | 开启 | 开启 |

实现位于 `src/active_grasp/author_execution.py`，直接调用原版类的抓取函数；
专门使用原版实例承载共享连接，避免动态继承误调用开发版地图构建方法。
先同步移除相机阶段留下的地图，再由原版生成局部抓取地图。
抓取预测、任务评分、相机视角库与 0.25 运动代价均不在这次修改中调整。
新开发版仍使用 RRTConnect；参照原版完整系统使用作者 RRTstar。
因此只能说抓取流程对齐，不能说整个开发系统等同原版。

恢复旧执行分支：`controller.configure_grasp_execution("checked")`。
如需连同第一轮之前的严格证据门槛一起恢复，还需单独设置
`controller.configure_collision_profile("strict_depth_evidence")`。
`scripts/contact_smoke/run_trials.py` 对旧实验计划缺失的执行字段默认为 `checked`，
防止旧计划在复测时无声切换。新实验计划逐次明确记录执行配置。

正式对照：`outputs/contact_regions_20261117/execution_alignment_v1`，
六物体、每件两个朝向，原版 / 旧开发版 / 新开发版各 12 次。
没有部位或方向约束，也没有额外遮挡物。预跑独立存放在
`execution_alignment_pilot`，不混入正式结果。

正式结果：旧开发版 **3/12**、新开发版 **9/12**、原版 **10/12**；新开发版平均搜索加执行
时间 **19.2 秒**（旧版 27.6 秒）。新版有 3 次手指碰桌；若另要求未碰桌，成功为 **6/12**。
[修改细节、逐物体结果、失败原因与对照视频](execution_alignment.md)；杯子仍是失败点，不能把抓起成功称为无碰撞成功。

复测命令（输出路径必须为空；从项目工作区运行）：

```bash
.conda/occlusion-demo/bin/python active_grasp_project/scripts/contact_smoke/prepare.py --output OUTPUT --execution-ablation
bash active_grasp_project/scripts/contact_smoke/run.sh OUTPUT 11461
.conda/occlusion-demo/bin/python active_grasp_project/scripts/contact_smoke/verify.py OUTPUT
.conda/occlusion-demo/bin/python active_grasp_project/scripts/contact_smoke/analyze.py OUTPUT
```

## 验证及限制

28 项相关测试通过：3 项原版执行分支测试、2 项碰撞 profile 测试、9 项反馈测试、
10 项运动代价测试、4 项接触信息测试。原版仓库仍未修改。
历史 19/24 不能套用到这六个新物体或指定接触部位的任务上。

模型来源及署名见 `data/contact_regions/ATTRIBUTION.txt`。
