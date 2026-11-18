# 指定部位抓取：可借鉴的实现与本项目的区别

检索与代码核对日期：2026-11-17。本文是针对现有六物体标注的接入建议；没有宣称已复现下列系统，也没有将其网络替换进当前闭环。

## 我们要解决的是什么

“杯柄而不是杯身”“螺丝刀握柄而不是金属杆”属于 **part-aware / task-oriented grasping**。如果输入是允许接触的表面区域，可以更准确地称为 **region-constrained grasping**。

需要分清三个层级：

1. 预测一个位于目标部位附近的抓取中心。
2. 预测的两指接触点均落在允许表面。
3. 执行后两指真实接触仍满足要求，且物体被稳定抬起。

前两项是规划判断，第三项才是我们希望报告的结果。杯壁很薄、杯柄狭窄时，这个差别尤其明显。模型质量、碰撞网格近似、夹爪尺寸都会影响实际接触。

## 相关方法

| 工作 | 方法与公开实现 | 对我们有用的部分 | 不能直接等同的部分 |
|---|---|---|---|
| [ThinkGrasp，CoRL 2024](https://h-freax.github.io/thinkgrasp_page/)；[代码](https://github.com/H-Freax/ThinkGrasp) | 语言模型确定物体/部位与偏好位置，LangSAM / VLPart 分割，再由抓取网络给候选并排序 | 把“选什么部位”和“怎么形成稳定夹持”拆开；部位掩码可以替换为我们提供的可见标注 | 它主要通过移走遮挡物推进任务，不是移动相机的 NBV；位置偏好不自动保证两个实际接触点合规 |
| [GraspMolmo，CoRL 2025](https://proceedings.mlr.press/v305/deshpande25a.html)；[项目](https://abhaybd.github.io/GraspMolmo/)；[代码](https://github.com/abhaybd/GraspMolmo) | 根据任务与图像预测语义抓取位置，再从外部抓取器给出的候选中选取 | 保留现有抓取候选生成器，让任务模块负责排序；可借鉴其分开评价预测与整体执行的做法 | 我们暂不承担自然语言理解；其单帧输入不是多视角信息累积闭环 |
| [AffordGrasp，2025](https://eqcy.github.io/affordgrasp/)；[论文](https://arxiv.org/abs/2503.00778) | 功能推理 → 物体与部位 → 像素级 affordance mask → AnyGrasp 6D 抓取 | “部位区域作为抓取模块输入”的接口很接近我们的标注方案；包含勺子、工具等场景 | 本次项目页的 Code 尚无可用链接，不能当成已获取的开源实现；也不等于双指真实接触硬约束 |
| [Contact-GraspNet，ICRA 2021](https://github.com/NVlabs/contact_graspnet) | 从点云预测以表面接触点为锚的 6D 抓取，支持局部点云与分割过滤 | 有直接可读的区域过滤接口，可作为后续抓取后端候选 | 较早的网络，依赖栈老；其接触锚点筛选不能直接证明双指都在允许区域 |

这里的 AffordGrasp 指 Tang 等人的 2025 工作，不是同名的 2026 人手姿态生成论文。

## 实际核对的代码接口

**Contact-GraspNet** 的 [`contact_grasp_estimator.py`](https://github.com/NVlabs/contact_graspnet/blob/main/contact_graspnet/contact_grasp_estimator.py) 提供 `predict_scene_grasps(..., pc_segments, local_regions, filter_grasps)`。`filter_segment()` 检查预测接触锚点到指定分割点云的距离。可将“物体分割”换成“允许部位分割”，同时保留周边点云作为碰撞上下文。这是接入设想，尚未在本项目验证；不能只裁掉周围障碍再声称无碰撞。

**GraspMolmo** 的 [`grasp_predictor.py`](https://github.com/abhaybd/GraspMolmo/blob/main/graspmolmo/inference/grasp_predictor.py) 中，`pred_grasp(image, pc, task, grasps, cam_K)` 接收外部候选。它把候选对应的位置投影到图像上，选取离任务预测点最近者。因此不是从一个语义点直接推导出完整、可执行的夹爪接触。实际接入还要处理相机内参、候选坐标系与执行可行性。

**ThinkGrasp** 的作者页面明确说明，仿真使用 GraspNet-1Billion，候选根据与偏好位置的距离和质量评分。采用相同抓取骨干进行比较的控制变量思路值得保留。[作者系统说明](https://h-freax.github.io/thinkgrasp_page/)

## 指标怎么借鉴

- ThinkGrasp 报告任务成功率与动作次数，适用于“要行动多少步才能取得目标”的比较；我们应把相机移动次数、融合帧数和抓取执行次数分开统计。[作者实验说明](https://h-freax.github.io/thinkgrasp_page/)
- GraspMolmo 将真实环境的预测成功与整体成功分开，项目页分别为 70.4% 和 61.1%。这两个数针对它的数据与协议，不能与本项目的 24 次小测试直接比较。[作者结果表](https://abhaybd.github.io/GraspMolmo/)
- 我们建议同时报告：物理拾取成功率、接触区域合规率、两者同时满足的任务成功率、总耗时、观测帧数/视角移动数、失败阶段。分母需写清：主指标用全部任务尝试；“成功拾取中有多少部位合规”只能作辅助条件指标。

## 当前最合适的实现路线

1. 先完成六个原尺寸资产的无约束拾取检查。它回答当前抓取网络和执行器能否处理新几何；不证明部位条件化策略有效。
2. 加入**当前可见表面的部位标签**和历史可见信息融合，使用已确定的允许区域集合。不引入物体姿态估计，也不把完整模型或隐藏标签交给在线决策。
3. 在相同候选和执行器下，先做部位候选覆盖诊断：观察充分时，网络是否提出过同时满足接触与夹持要求的候选。如果没有，单改 NBV 无法解决。
4. 让部位信息同时进入候选筛选与观察收益。对比“共享部位筛选 + 普通几何 NBV”和“共享部位筛选 + 部位信息 NBV”；运动项先保持一致，避免混淆。
5. 若 VGN 对窄杯柄或薄工具持续没有合格候选，再独立比较抓取后端，所有视角方法共享新后端。不要把换网络的收益归到视角评分。

本项目可以借用现有工作的部位条件化接口，把研究重心放在：**当指定部位尚未充分可见时，机器人如何选择代价合理、物理上可执行的观察动作，并尽早获得可执行抓取。** “指定部位抓取”本身已有大量工作，不能单独作为新颖性声明。
