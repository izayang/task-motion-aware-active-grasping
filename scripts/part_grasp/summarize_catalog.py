"""Report the all-object paired experiment using the frozen shared evaluator."""
import json
from collections import Counter
from pathlib import Path

import summarize_focused as shared
from contact_success import describe

BASELINE = 'gg_contact_support_best_fast_nomap'
FOCUSED = 'gg_focus_support_best_fast_nomap'
shared.NAMES[BASELINE] = '旧评分＋相同提速后端'
shared.NAMES[FOCUSED] = '针对性评分＋相同提速后端'


def report(base, rows, summary):
    coverage = json.loads((base/'catalog_coverage.json').read_text())
    phases = {r['trial']:r for r in json.loads((base/'analysis/phase_contact_audit.json').read_text())}
    format_time = lambda x: '—' if x is None else f'{x:.2f}'
    lines = [f"# {len({t['object'] for t in coverage})} 类物体与全部部位任务：同期配对测试", '',
        f"共 {len(rows)} 次，{len(coverage)} 个物体/部位任务。两个朝向（0°、90°），各重复两次，两种视角评分。木勺使用用户选定的 Poly Haven 替换资产，不再测试旧勺子。", '',
        '两组共享编译提速、GraspGen 权重与部位候选、执行器、12 帧稳定判据、0.8 质量阈值、0.25 运动时间权重、桌面软代价。只改变视角信息评分包（部位尺度、弱侧接触证据、近目标可见性）；沿途信息关闭。原版 ActiveGrasp 未修改，也不属于这两组之一。', '',
        describe(summary['metric'])+' 所有物体、所有比较组使用同一规则；旧严格指标另列。', '',
        '| 方法 | 抓起 | 主要部位成功 | 旧严格成功 | 全部尝试均时 / s | 30 秒内完成部位任务 |',
        '|---|---:|---:|---:|---:|---:|']
    for method, s in summary['methods'].items():
        lines.append(f"| {shared.NAMES[method]} | {s['pickups']}/{s['n']} | {s['primary_successes']}/{s['n']} | {s['legacy_strict_successes']}/{s['n']} | {s['mean_all_s']:.2f} | {s['deadlines']['30']}/{s['n']} |")
    lines += ['', '## 每个物体和部位分别看', '',
        '每格为部位成功次数 / 尝试数；括号为物理抓起次数。每方法每任务仅四次，属于能力筛查，不能称为可靠的泛化成功率。', '',
        '| 物体 | 要求部位 | 旧评分 | 针对性评分 | 旧评分均时 / s | 针对性均时 / s |',
        '|---|---|---:|---:|---:|---:|']
    task_rows=[]
    for task in coverage:
        groups={m:[r for r in rows if r['method']==m and r['object_id']==task['object'] and r['part_task']==task['task']] for m in (BASELINE,FOCUSED)}
        scores={m:dict(n=len(rs),pickups=sum(r['physical_success'] for r in rs),
            part_successes=sum(r['primary_part_success'] for r in rs),mean_s=shared.mean([r['total_task_s'] for r in rs])) for m,rs in groups.items()}
        task_rows.append(dict(task,methods=scores))
        title=groups[BASELINE][0]['part_task_name']
        cells=[f"{scores[m]['part_successes']}/{scores[m]['n']}（{scores[m]['pickups']}）" for m in (BASELINE,FOCUSED)]
        lines.append(f"| {task['name']} | {title} | {cells[0]} | {cells[1]} | {scores[BASELINE]['mean_s']:.2f} | {scores[FOCUSED]['mean_s']:.2f} |")
    lines += ['', '## 配对结果与控制变量', '']
    for pair in summary['pairs']:
        lines += [f"- {pair['matched']} 个配对条件；双方部位成功 {pair['both_success']}，仅旧评分成功 {pair['left_only']}，仅针对性成功 {pair['right_only']}。",
            f"- 共同成功条件中，针对性评分减旧评分的平均耗时差：{format_time(pair['mean_right_minus_left_s'])} s；负值才表示更快。",
            f"- 初始关节最大差 {pair['max_initial_joint_difference']}，初始物体位姿分量最大差 {pair['max_initial_object_component_difference']}。"]
        if pair.get('interrupted_pairs'):
            lines.append(f"- 其中 {pair['interrupted_pairs']} 对含中断，不能将该对差异归功于评分；排除该对后，{pair['completed_pairs_checked']} 个完整配对中仅旧评分成功 {pair['left_only_completed_pairs']}，仅针对性成功 {pair['right_only_completed_pairs']}，双方均失败 {pair['both_failed_completed_pairs']}。")
    lines += [f"- 核验 {summary['registered_hashes_verified']} 个登记文件哈希，设置一致性检查通过。",
        f"- 开发起点：`{summary.get('development_commit','see protocol.json')}`；本批没有修改在线算法，实验种子 `2026111819`。",
        '- 所有场景有外部遮挡板，但不把它们直接称为同一遮挡等级。屏幕与较长工具初始相交时，在注册前沿 X 负向以 1 cm 步长移动至至少 5 mm 分离；两组使用同一修改后的场景。完整离线场景检查见 scene_setup_audit.json。',
        '- 抓取规划保留宽松地图设置，物理碰撞开启；相机规划使用观测地图。未知空间不是默认安全的承诺，不用本批声称避障提升。',
        '- 部位定义来自预标注模型；仿真只把当前深度可见的标签传给算法，保留历史可见点云。本批不评估视觉分割或物体姿态估计误差，也不把完整模型表面输入在线信息评分。',
        '- 表中的融合帧数不是独立相机动作次数：机械臂移动时持续接收观测，停止依据仍是候选证据和稳定性。两个朝向是固定场景；重复不是新随机布局。',
        '- 前段试验期间并行进行了单 CPU 线程的历史观测可视化导出；没有同时运行另一组 GPU 推理。耗时是本次实际墙钟测量，并非完全隔离的硬件微基准。',
        '- 物体尺度、接触几何和部位大小不同；当前共同使用 0.3 m 局部 TSDF，较长工具可能超出局部体积，需要在失败诊断中保留这一限制。', '',
        '## 评价敏感性', '', '| 方法 | 3 mm 全接触 | 5 mm 全接触 | 旧 5 mm / 50% | 本批主指标 | 旧 5 mm / 90% |', '|---|---:|---:|---:|---:|---:|']
    for m,s in summary['methods'].items():
        lines.append(f"| {shared.NAMES[m]} | {s['legacy_strict_successes']} | {s['strict_5mm_successes']} | {s['force_50_successes']} | {s['primary_successes']} | {s['force_90_successes']} |")
    lines += ['', '## 主指标未通过的直接原因', '', '| 编号 | 物体 / 部位 | 方法 | 记录证据 |', '|---:|---|---|---|']
    for r in rows:
        if r['primary_part_success']:continue
        if r['physical_success']:
            shares=r.get('target_force_fraction_for_criterion_by_finger',r['target_force_fraction_min_by_finger'])
            reason=f"已抓起；本批规则下两指目标力比例 {shares['9']:.1%}/{shares['10']:.1%}，未满足本批部位要求。"
        elif not r['validation_trace']:
            reason=f"没有进入完整动作预检查；最大兼容质量 {r['max_compatible_quality']:.3f}，最多保留 {r['max_candidates']} 个 IK 候选；停止：{r['stop_reason']}。"
        else:
            phase=phases[r['global_trial']]
            reason=phase['explanation']
            if phase['grasp_environment_contact'] and not phase['failed_motion_with_environment_contact']:
                kinds=sorted({x['kind'] for x in phase['contacts_by_link_and_phase'] if x['phase']=='grasp_execution' and x['kind'] in ('table','non_target')})
                reason+='；执行期另有'+('、'.join('桌面' if x=='table' else '非目标遮挡物' for x in kinds))+'接触记录（相关证据，未单独证明因果）。'
        lines.append(f"| {r['global_trial']} | {r['object_name']} / {r['part_task_name']} | {shared.NAMES[r['method']]} | {reason} |")
    lines += ['', '## 逐次结果', '', '| 编号 | 物体 / 部位 | 朝向场景 | 重复 | 方法 | 抓起 | 部位成功 | 秒 | 融合帧 | 视角决策 |', '|---:|---|---|---:|---|---|---|---:|---:|---:|']
    for r in rows:
        lines.append(f"| {r['global_trial']} | {r['object_name']} / {r['part_task_name']} | {r['scene_id']} | {r['repeat']} | {shared.NAMES[r['method']]} | {r['physical_success']} | {r['primary_part_success']} | {r['total_task_s']:.2f} | {r['vgn_calls']} | {r['view_decisions']} |")
    (base/'analysis/catalog_report.md').write_text('\n'.join(lines)+'\n')
    (base/'analysis/catalog_task_summary.json').write_text(json.dumps(task_rows,ensure_ascii=False,indent=2)+'\n')


def plot(out, summary):
    # The shared plot has a historical four-arm title. Do not reuse that label.
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.font_manager import FontProperties
    font=FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
    fig,ax=plt.subplots(figsize=(8,4.5))
    for m,v in summary['methods'].items():
        ax.plot([20,30,45,60],[v['deadlines'][str(t)]/v['n'] for t in (20,30,45,60)],marker='o',label=shared.NAMES[m])
    ax.set_ylim(0,1.05);ax.set_xlabel('任务时间上限 / 秒',fontproperties=font)
    ax.set_ylabel('时限内完成部位任务的比例',fontproperties=font)
    ax.set_title('当前批次全部部位任务；同后端评分对照',fontproperties=font)
    ax.grid(alpha=.2);ax.legend(prop=font);fig.tight_layout();fig.savefig(out/'catalog_deadlines.png',dpi=150);plt.close(fig)


if __name__=='__main__':
    shared.report=report
    shared.plot=plot
    shared.main()
