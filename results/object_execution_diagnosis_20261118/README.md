# 其他物体为何抓取成功率偏低

分析当前针对性视角评分版本，保留五类物体；同批旧评分作参照。本报告统计真实稳定抓起，与毫米级部位核验无关。使用已有记录，未重新运行仿真。

| 物体 | 当前抓起 | 旧评分抓起 | 当前失败发生在哪 |
|---|---:|---:|---|
| 杯子 | 10/12 | 10/12 | {'approach_execution_failed': 2} |
| 螺丝刀 | 5/8 | 4/8 | {'failed': 1, 'grasp_pose_not_reached': 2} |
| 锅铲 | 3/12 | 4/12 | {'approach_execution_failed': 6, 'failed': 1, 'grasp_pose_not_reached': 1, 'retreat_execution_failed': 1} |
| 木勺 | 8/12 | 7/12 | {'grasp_pose_not_reached': 3, 'retreat_execution_failed': 1} |
| 瓶子 | 5/8 | 7/8 | {'failed': 3} |

## 直接原因与代码对应

1. 这 52 次当前方法运行全部已有 ready 抓取候选，接近和撤离的规划路径比例均为 1。21 次实际抓起失败中，16 次停止在接近、到位检查或撤离，5 次执行到闭合／抬升但没有稳定夹住。排除杯子后，其他物体是 40 次中 21 次抓起、19 次失败（14 次动作未完成，5 次未夹稳）。

2. 锅铲最突出：yaw 0° 的 6 次当前方法运行都没有有效桌面估计。estimate_support 用目标包围盒下缘限定桌面高度；该姿态的包围盒下缘过低，导致真正可见的桌面被滤掉。日志报告 0 个样本，SupportGraspCost 随后返回 0。GraspGenPolicy.integrate 又只在 support_info 为 None 时尝试估计，失败的字典也会阻止后续重试。

3. 即使估计到桌面，软代价只影响排序，不保证选出无明显穿桌的姿态；选择规则是与当前最佳候选接近，而不是保证绝对可执行。末端已有较深穿桌代价的候选仍可能被选中。当前抓取地图为空的诊断设置又没有把桌面、挡板加入执行路径的环境检查；所以路径计算完整，不等于物理机器人能走过去。

4. 螺丝刀金属杆失败的两次到位误差为约 9.3、11.6 mm，接近中机械臂 link 4/5 与挡板持续接触。木勺部分失败既有手掌／手指碰桌，也有机械臂碰挡板。到位门槛目前是 5 mm／5°，但不能仅靠状态码断言放宽就能夹起；记录里还存在实际阻挡。

5. 瓶盖 4/4 抓起，瓶身只有 1/4。瓶身三次失败均到达了要求末端位姿，但没有形成持续双指夹持。第 54 次在手指开始收拢前，手掌已碰到瓶子，瓶子移动约 15 cm、转倒约 94°；第 57 次执行期没有双指同时夹持，第 117 次仅出现 2 个物理帧的双指接触。最终均接近空夹。它们需要检查接近与闭合几何，而不是再降低部位核验标准。

这些是日志直接证据与源码对应；尚未做“只修一个模块”的闭环对照，因此不把相关接触次数直接当作各模块的因果贡献。

## 同一首帧的桌面估计复核

- 第 30 次：原高度窗口 [0.0462479737408268, 0.1862479737408268] m，保留 0 点；取消包围盒高度窗的离线诊断可从同一深度图找到 3925 个主平面附近点，高度 0.2020 m。该已选抓法的手掌最低点 0.0659 m、手指最低点 0.1428 m。
- 第 32 次：原高度窗口 [0.0462479737408268, 0.1862479737408268] m，保留 0 点；取消包围盒高度窗的离线诊断可从同一深度图找到 3927 个主平面附近点，高度 0.2020 m。该已选抓法的手掌最低点 0.1206 m、手指最低点 0.1582 m。

## 当前方法逐次真实失败

| 编号 | 物体／部位 | 执行返回 | 已选候选分数 | 位置误差 mm | 旋转误差 ° | 接触证据 |
|---:|---|---|---:|---:|---:|---|
| 8 | 杯子／仅杯柄 | approach_execution_failed | 0.852 | — | — | non_target / link 8 / 70 帧 |
| 13 | 螺丝刀／仅握柄 | failed | 0.915 | 1.1 | 0.2 | non_target / link 4 / 7 帧；non_target / link 5 / 55 帧；table / link 10 / 119 帧 |
| 16 | 螺丝刀／握柄以外的金属部分 | grasp_pose_not_reached | 0.916 | 9.3 | 0.7 | non_target / link 4 / 71 帧；non_target / link 5 / 72 帧 |
| 30 | 锅铲／仅握柄 | approach_execution_failed | 0.971 | — | — | table / link 4 / 113 帧；table / link 5 / 38 帧；table / link 6 / 98 帧；table / link 8 / 111 帧；table / link 9 / 64 帧 |
| 32 | 锅铲／仅铲面 | approach_execution_failed | 0.957 | — | — | table / link 4 / 76 帧；table / link 8 / 147 帧 |
| 34 | 锅铲／握柄＋连接杆 | approach_execution_failed | 0.976 | — | — | table / link 4 / 192 帧；table / link 5 / 161 帧；table / link 6 / 28 帧；table / link 8 / 109 帧；table / link 10 / 12 帧 |
| 35 | 锅铲／仅握柄 | failed | 0.978 | 0.0 | 0.0 | non_target / link 8 / 15 帧；non_target / link 10 / 14 帧；table / link 9 / 137 帧；table / link 10 / 137 帧 |
| 37 | 锅铲／仅铲面 | grasp_pose_not_reached | 0.915 | 17.0 | 25.1 | table / link 8 / 154 帧 |
| 41 | 木勺（替换模型）／仅握柄 | grasp_pose_not_reached | 0.978 | 14.3 | 2.4 | non_target / link 5 / 70 帧；table / link 9 / 3 帧；table / link 10 / 3 帧 |
| 43 | 木勺（替换模型）／仅勺头 | grasp_pose_not_reached | 0.839 | 16.0 | 30.1 | table / link 8 / 140 帧；table / link 9 / 136 帧 |
| 54 | 瓶子／仅瓶身 | failed | 0.910 | 0.1 | 0.0 | non_target / link 4 / 53 帧；non_target / link 6 / 27 帧；non_target / link 8 / 34 帧 |
| 57 | 瓶子／仅瓶身 | failed | 0.903 | 0.1 | 0.0 | non_target / link 8 / 20 帧；non_target / link 9 / 20 帧；non_target / link 10 / 62 帧 |
| 68 | 杯子／仅杯柄 | approach_execution_failed | 0.844 | — | — | non_target / link 8 / 71 帧 |
| 76 | 螺丝刀／握柄以外的金属部分 | grasp_pose_not_reached | 0.907 | 11.6 | 1.4 | non_target / link 4 / 71 帧；non_target / link 5 / 70 帧 |
| 89 | 锅铲／仅握柄 | approach_execution_failed | 0.974 | — | — | table / link 4 / 97 帧；table / link 5 / 187 帧 |
| 91 | 锅铲／仅铲面 | approach_execution_failed | 0.949 | — | — | table / link 4 / 88 帧；table / link 8 / 94 帧 |
| 94 | 锅铲／握柄＋连接杆 | approach_execution_failed | 0.978 | — | — | non_target / link 3 / 17 帧；table / link 4 / 155 帧；table / link 5 / 244 帧；table / link 9 / 42 帧；table / link 10 / 40 帧 |
| 97 | 锅铲／仅铲面 | retreat_execution_failed | 0.846 | 1.1 | 2.0 | table / link 8 / 123 帧；table / link 10 / 84 帧 |
| 107 | 木勺（替换模型）／仅握柄 | retreat_execution_failed | 0.943 | 3.2 | 1.2 | non_target / link 4 / 61 帧；non_target / link 5 / 40 帧；table / link 9 / 91 帧；table / link 10 / 79 帧 |
| 109 | 木勺（替换模型）／仅勺头 | grasp_pose_not_reached | 0.899 | 14.4 | 3.4 | table / link 8 / 71 帧；table / link 10 / 84 帧 |
| 117 | 瓶子／仅瓶身 | failed | 0.931 | 0.1 | 0.0 | non_target / link 8 / 15 帧；non_target / link 9 / 3 帧；non_target / link 10 / 52 帧 |

## 下一轮应控制的变量

- 先保持网络、NBV、抓取候选和停止规则相同，只修桌面估计的高度筛选与失败重试；用现有锅铲场景验证桌面代价确实启用。
- 再把指尖轻触桌面与手掌／机械臂明显穿桌分开处理；评价真实执行结果，不能只看规划返回 ready。
- 瓶身单独检查从预抓取到闭合期间目标是否被推离，以及双指是否包住目标；共享同一后端后再比较视角评分。
- 对明确受挡板阻挡的配对场景做受控“有／无挡板”诊断；这只能定位障碍因素，不能把移除障碍后的成功当成遮挡任务改进。

复核脚本：`scripts/part_grasp/diagnose_object_execution.py`。详细逐次字段及原始文件哈希见 diagnosis.json。
