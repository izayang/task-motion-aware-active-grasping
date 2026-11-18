"""Paired configuration audit and stage diagnosis, using saved logs only."""
import argparse
import json
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


def diagnose(row):
    pools = row['pool_trace']
    high = max((x['task_local_maxima'] for x in pools), default=0)
    inside = max((x['inside_target_candidates'] for x in pools), default=0)
    reachable = max((x['retained_candidates'] for x in pools), default=0)
    stable = max((x.get('stable_candidates', 0) for x in pools), default=0)
    if row['task_success']:
        return '抓起，真实双指接触部位合规'
    if row['physical_success']:
        samples = row['contact_audit']['samples']
        forbidden = {s['part'] for s in samples if s['part'] and s['part'] not in row['allowed_parts']}
        if not forbidden and row['contact_audit']['unknown_contacts']:
            return '抓起，部分接触距视觉网格 >3mm，部位无法确认'
        return '抓起，但真实接触部位未通过核验'
    if not high:
        return '部位筛选后，无超过 0.9 的 VGN 局部极大值'
    if not inside:
        return '候选指尖不在目标包围区域内'
    if not reachable:
        return '存在部位候选，但没有通过抓取 IK'
    if not stable:
        return '有可达部位候选，但未通过连续稳定判据'
    if row['official']['result'] == 'no_motion_plan_found':
        return '候选已稳定，但原版流程未找到预抓取运动路径'
    return '候选已稳定，抓取规划或实际执行未成功'


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('run', type=Path)
    args = parser.parse_args()
    base = args.run.resolve()
    rows = json.loads((base / 'analysis/records.json').read_text())
    visibility = {r['trial']: r for r in json.loads((base / 'analysis/visibility.json').read_text())}
    grouped = defaultdict(dict)
    details = []
    for row in rows:
        grouped[(row['scene_id'], row['part_task'])][row['method']] = row
        trace = json.loads((base / f"part_trace_{row['global_trial']:02d}.json").read_text())
        observations = np.load(base / f"observations_{row['global_trial']:02d}.npz")
        physics = [json.loads(line) for line in Path(row['physics_file']).read_text().splitlines()]
        contact_phases = Counter()
        for frame in physics:
            others = set(frame['object_uids']) - {frame['target_uid']}
            robot = frame['robot_uid']
            if any((c['body_a'] == robot and c['body_b'] in others) or
                   (c['body_b'] == robot and c['body_a'] in others) for c in frame['contacts']):
                contact_phases[frame['phase']] += 1
        interval = [f for f in physics if observations['epochs'][0] <= f['epoch_s'] <= observations['epochs'][-1]]
        positions = np.array([f['objects'][0][0] for f in interval])
        drift = float(np.linalg.norm(positions - positions[0], axis=1).max()) if len(positions) else None
        first = row['path_decisions'][0] if row['path_decisions'] else None
        details.append(dict(trial=row['global_trial'], reason=diagnose(row),
            max_compatible_quality=max((t.get('max_compatible_quality') or 0 for t in trace), default=0),
            visible_allowed_first=trace[0]['visible_allowed_pixels'],
            visible_allowed_max=max(t['visible_allowed_pixels'] for t in trace),
            max_candidates=row['max_candidates'], first_stable_frame=row['first_stable_frame'],
            view_decisions=len(row['path_decisions']), target_translation_during_sensing_m=drift,
            first_selected_camera=(first['poses'][first['chosen']] if first is not None and first['chosen'] is not None else None),
            support_contact_steps=row['audit']['robot_support_contact_steps'],
            other_object_contact_steps=row['audit']['robot_other_object_contact_steps'],
            other_object_contact_phases=dict(contact_phases),
            part_occlusion=visibility[row['global_trial']]['initial_external_occlusion_of_part']))
    pairs = []
    for (scene, task), methods in grouped.items():
        if len(methods) != 2:
            continue
        a, b = methods['part_geometry'], methods['part_nbv']
        pa, pb = (r['audit']['initial_objects'][0]['pose'] for r in (a, b))
        pairs.append(dict(scene=scene, task=task, trials=[a['global_trial'], b['global_trial']],
            initial_translation_difference_m=float(np.linalg.norm(np.subtract(pa[0], pb[0]))),
            initial_rotation_difference_deg=float(np.rad2deg((Rotation.from_quat(pa[1]) * Rotation.from_quat(pb[1]).inv()).magnitude())),
            geometry_success=a['task_success'], part_nbv_success=b['task_success'],
            geometry_frames=a['vgn_calls'], part_nbv_frames=b['vgn_calls'],
            geometry_time_s=a['total_task_s'], part_nbv_time_s=b['total_task_s']))
    (base / 'analysis/diagnosis.json').write_text(json.dumps(dict(details=details, pairs=pairs), ensure_ascii=False, indent=2) + '\n')
    lines = ['# 同一抓取后端：部位 NBV 对照与失败定位', '',
             '这是固定场景开发诊断。普通几何 NBV 也有完全相同的双指部位约束；两组均保留在线 VGN、移动中连续观察、12 帧稳定判据、80 帧上限、原版抓取流程和 0.25 运动时间代价。仅改变视角信息评分。', '',
             '| 部位任务 | 普通几何 NBV | 部位加权 NBV |', '|---|---:|---:|']
    for task in sorted(set((r['object_name'], r['part_task_name']) for r in rows)):
        values = []
        for method in ('part_geometry', 'part_nbv'):
            rs = [r for r in rows if (r['object_name'], r['part_task_name']) == task and r['method'] == method]
            values.append(f"{sum(r['task_success'] for r in rs)}/{len(rs)}")
        lines.append(f"| {'：'.join(task)} | {' | '.join(values)} |")
    lines += ['', '## 配对结果', '',
              '| 场景 / 任务 | 几何 / 部位成功 | 几何 / 部位融合帧 | 几何 / 部位耗时 |',
              '|---|---|---:|---:|']
    for pair in pairs:
        lines.append(f"| {pair['scene']} / {pair['task']} | {pair['geometry_success']} / {pair['part_nbv_success']} | "
                     f"{pair['geometry_frames']} / {pair['part_nbv_frames']} | {pair['geometry_time_s']:.1f} / {pair['part_nbv_time_s']:.1f}s |")
    lines += ['', '## 遮挡、观察和失败发生在哪一层', '',
              '下表的像素增加也受距离、投影面积影响，不是三维覆盖率。外部遮挡率为同相机同物体状态移除挡块的离线参考；完整几何不输入在线策略。参考状态取首次融合附近的物理记录，曝光到融合的延迟没有保存，运动中的螺丝刀比例只是近似；首帧像素列来自真实保存的输入，应以该列判断是否完全不可见。最高质量仅统计质量 >0.2 且通过部位近似的假设。', '',
              '| 编号 | 首帧 / 最多允许部位像素 | 初始外部遮挡率 | 最高部位合规质量 | 换视角决策数 | 直接结果 |',
              '|---:|---:|---:|---:|---:|---|']
    for d in details:
        occlusion = '无可见参考区域' if d['part_occlusion'] is None else f"{100*d['part_occlusion']:.1f}%"
        quality = f"{d['max_compatible_quality']:.3f}" if d['max_compatible_quality'] else '无 >0.2 合规项'
        lines.append(f"| {d['trial']} | {d['visible_allowed_first']} / {d['visible_allowed_max']} | {occlusion} | "
                     f"{quality} | {d['view_decisions']} | {d['reason']} |")
    if pairs:
        lines += ['', '## 初始条件审计', '',
                  f"共有 {len(pairs)} 对同配置场景，重置后目标位置最大差 {max(p['initial_translation_difference_m'] for p in pairs)*1000:.4f} mm，"
                  f"姿态最大差 {max(p['initial_rotation_difference_deg'] for p in pairs):.6f}°。这不意味着之后的异步相机采样和随机规划完全一致。",
                  f"各试验观测期间目标最大平移漂移：{max(d['target_translation_during_sensing_m'] or 0 for d in details)*1000:.2f} mm。"
                  '当前 TSDF/部位记忆假设物体静止；若物体在桌面滚动，这会污染融合，不能归因于 NBV。',
                  '', '## 结果的含义', '',
                  '- 把实际部位成功与物理抓起分开，完整逐次接触证据见 records.json 和原始物理日志。',
                  '- 看到了部位但没有高质量稳定候选，说明不能只靠增加观察次数；仍需检查 VGN 候选覆盖、重建尺度、接触近似与稳定判据。该实验没有把这些根因进一步单独消融。',
                  '- 两种视角分数可以改变观察动作，但只有最终部位成功或耗时改善才能支持有效性。不得把不同动作本身当作性能提升。',
                  '- 每个任务/朝向/方法只有一次；墙钟时间受异步运行影响，不支持稳定加速或显著性结论。', '']
    lines += ['## 本批汇总与接触记录', '',
              '| 方法 | 抓起 | 严格确认部位合规 | 平均融合帧数 | 平均总耗时 |',
              '|---|---:|---:|---:|---:|']
    for method in ('part_geometry', 'part_nbv'):
        rs = [r for r in rows if r['method'] == method]
        if rs:
            lines.append(f"| {method} | {sum(r['physical_success'] for r in rs)}/{len(rs)} | "
                         f"{sum(r['task_success'] for r in rs)}/{len(rs)} | "
                         f"{np.mean([r['vgn_calls'] for r in rs]):.3f} | {np.mean([r['total_task_s'] for r in rs]):.2f}s |")
    lines += ['', '碰其他物体的持续物理帧数（不是独立碰撞事件次数）：', '']
    for d in details:
        if d['other_object_contact_phases']:
            lines.append(f"- 试验 {d['trial']}：{d['other_object_contact_phases']}")
    lines += ['', f"碰桌试验编号：{[d['trial'] for d in details if d['support_contact_steps']]}。物理碰撞未关闭，未宣称无碰撞。",
              '', '不同实验批次应单独分析；同场景的动作、采样、规划和执行波动仍需重复试验排除。', '']
    (base / 'analysis/comparison.md').write_text('\n'.join(lines))
    print('Wrote comparison and diagnosis:', base / 'analysis')


if __name__ == '__main__':
    main()
