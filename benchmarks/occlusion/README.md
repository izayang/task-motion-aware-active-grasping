# 已保存的遮挡测试场景：100、50、400例

这里保存固定场景，不重新采样，不按抓取结果筛选。杯子任务统一成杯柄和杯身。`multi400`是两次400场景四组对照共同使用的原始清单，保留先前多遮挡物100例并新增300例。当前默认运行新后端实验中成功率最高的 **focused 针对性评分＋新后端（321/400）**，只运行这一组。

| 场景集 | 遮挡物数量 | 轻度 20%–40% | 中度 40%–60% | 重度 60%–80% |
| --- | --- | --- | --- | --- |
| `single100.json` | 1 | 33 | 33 | 34 |
| `multi50.json` | 2–3 | 16 | 17 | 17 |
| `multi400.json` | 2–3 | 133 | 133 | 134 |

区间左闭右开，分级依据是初始视角下**整个目标的遮挡率**。每例另有指定部位遮挡率 `calibration_part_occlusion`，两者不要混用。50 例是 2026-11-22 的原始那批，不是后来扩充的多遮挡物 100 例。

每份 JSON 包含原始物体和遮挡板位置、旋转、缩放、初始关节配置、目标部位、允许标签、神经网络随机种子和执行顺序。五种物体为杯子、瓶子、螺丝刀、木勺和粗记号笔。100 例每类物体 20 例，50 例每类 10 例；各类内部保留原始部位分配。

`annotations/` 固定了这些清单使用的五套部位标注。杯子只分杯柄（标签 1）和杯身（标签 2）：杯身包括内外壁、杯口和杯底，不含杯柄，不要求一指内壁、一指外壁。旧 `body`、`body_inner` 条件均映射到 `body`，场景总数不变。100 例中杯柄 7 例、杯身 13 例；50 例中杯柄 4 例、杯身 6 例。其余物体任务保持原样。模拟器只向算法提供可见表面标签，完整模型只用于仿真渲染和离线评估。

在较早的single100/multi50清单中，合并杯身任务后，旧杯壁部位遮挡率保存在 `historical_calibration_part_occlusion`，当前 `calibration_part_occlusion` 留空，不能声称它仍是新杯身区域的遮挡率。整物体遮挡率和轻中重分级不受标签合并影响。旧任务的成功率也不能直接当成合并后任务的成绩。

`screens/` 保存多遮挡物场景使用的遮挡板；目标物体网格复用仓库的 `data/contact_regions/`。`assets.json` 固定网格、物理参数和模型元数据；`checksums.json` 校验场景及标注，防止改动后仍声称是同一测试集。

## 准备和运行

先按仓库环境说明安装依赖、模型权重及物体资产。从仓库根目录运行：

```bash
source tools/env.sh
python benchmarks/occlusion/prepare.py --suite single100 --check-only
python benchmarks/occlusion/prepare.py --suite single100 --output outputs/saved_single100
bash scripts/part_grasp/run.sh "$PWD/outputs/saved_single100" 11840
```

50 例使用 `--suite multi50` 和另一个新输出目录。准备脚本会生成完整场景 YAML、运行清单和启动配置；仿真窗口默认显示。随清单固定的标注通过专用仿真适配器读取，不覆盖开发版现有标注。输出目录必须不存在。

准备脚本使用**当前检出的算法**和保存的试验参数，并记录实际源文件校验值；它不会自动切换算法版本。历史参考算法为 `c2593687fa7789b2edc38ac46c370a2ba56959f9`，本清单对杯子任务做了上述合并。比较方法时使用相同的场景、任务标注、顺序、初始化和种子，只改变声明的实验因素。随机规划和异步仿真仍可能使重复运行结果不同。

当前默认配置使用针对性信息评分和已有视角证据复用，关闭观察执行耦合。新后端设置为 `author_grasp_map=observed_obstacles`、`arm_configurations=true`、`balanced_search=true`；保留实际位置接触补救、观察安全检查和有限候选补选。独立动作反馈、额外预抓取手部检查/路线修复、接触证据提前放行保持关闭。注册时用 `cfg/contact_regions/approach_repair.json` 的当前开关覆盖清单里保留的旧开关，场景、顺序、部位与种子不变。候选仍需12帧稳定历史，运动时间权重仍为0.25。运行时以生成的 `experiment_plan.json` 为准。

主要成功指标是实际稳定抓起；指定部位符合程度和分阶段碰撞另行记录。主要时间指标是**该方法自己成功任务的 `search_time + grasp_time` 均值**，不包含场景重置。算法速度与成功率需要实际重跑，场景文件本身不保证历史成绩。

本目录不包含实验视频、运行日志或模型权重副本。

## 当前400场景

五物体各80例、十部位各40例，2/3遮挡物各200例；每种部位的轻中重分配为13/13/14的轮换。实际遮挡率中位数约30.0%、50.2%、70.2%。新场景仅按几何、静止、开放通道和遮挡准入，不用抓取成功结果筛选；开放通道筛查不保证完整机械臂动作可行。新增场景的部位遮挡率按实际标签测量，原100例的历史元数据保留。

```bash
source tools/env.sh
python benchmarks/occlusion/prepare.py --suite multi400 --check-only
python benchmarks/occlusion/prepare.py --suite multi400 --output outputs/focused400_repeat
bash scripts/part_grasp/run.sh "$PWD/outputs/focused400_repeat" 11840
```

这会运行针对性评分＋新后端，不自动切换历史源码，也不重新生成场景。可选的 `--method geometry`、`--method region`、`--method focused`、`--method coupled` 只覆盖视角策略相关开关，共享同一新后端。默认不运行四组；如需复跑完整对照，按原顺序逐组执行，每组独立启动ROS：

```bash
for method in geometry region focused coupled; do
  out="$PWD/outputs/new_backend400_repeat/$method"
  python benchmarks/occlusion/prepare.py --suite multi400 --method "$method" --output "$out" || break
  bash scripts/part_grasp/run.sh "$out" 11840 || break
done
```

发布前已将四组生成清单逐条与本次实测登记比较：1600条运行参数一致，仅输出路径迁移；全部场景几何、原400顺序及种子一致，原网格、物理参数和标注通过校验。见[发布核对](../../results/github_views_new_backend400_20261126/release_validation.json)。随机规划与异步仿真仍可能导致复跑结果变化，不保证再次得到同一成功数。

[本次1600结果及指标](../../results/github_views_new_backend400_20261126/README.md) · [当前实现与限制](../../docs/focused_new_backend_20261127.md) · [旧后端历史结果](../../results/coupled400_20261126.json)。耦合对照还包含合格参考抓法优先规则，不能称四组单公式消融。400场景扩大的是场景样本量，不代表重复运行完全稳定，也不是新物体泛化测试。
