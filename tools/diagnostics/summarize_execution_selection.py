"""Audit the preregistered three-arm execution selection experiment offline."""
import argparse
from collections import Counter, defaultdict
import hashlib
import json
from pathlib import Path
import statistics as stats

ROOT = Path(__file__).resolve().parents[2]
ARMS = ('baseline', 'recovery', 'duration')
NAMES = dict(baseline='现有版本：首个可行抓法',
             recovery='失败后开放稳定备选、减少重复尝试',
             duration='同一候选池中选择预计动作更短的抓法')


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def percentile(values, fraction):
    values = sorted(values)
    index = (len(values)-1)*fraction
    lower = int(index)
    upper = min(lower+1, len(values)-1)
    return values[lower]+(index-lower)*(values[upper]-values[lower])


def summarize(rows):
    times = [r['total_task_s'] for r in rows]
    return dict(n=len(rows), pickup=sum(r['physical_success'] for r in rows),
        task=sum(r['primary_part_success'] for r in rows),
        mean_s=stats.mean(times), median_s=stats.median(times), p90_s=percentile(times, .9),
        mean_search_s=stats.mean(r['official']['search_time'] for r in rows),
        mean_grasp_s=stats.mean(r['official'].get('grasp_time', 0) for r in rows),
        mean_frames=stats.mean(r['vgn_calls'] for r in rows),
        mean_view_decisions=stats.mean(r['view_decisions'] for r in rows),
        candidate_checks=sum(r['planning_checks']['attempts'] for r in rows),
        mean_candidate_check_s=stats.mean(r['planning_checks']['wall_s'] for r in rows),
        mean_validation_s=stats.mean(r['planning_checks']['validation_s'] for r in rows),
        check_results=dict(sum((Counter(r['planning_checks']['results']) for r in rows), Counter())),
        executed=sum(r['executed_grasp'] for r in rows),
        contacts={k:sum(r['collision_summary'][k] for r in rows) for k in rows[0]['collision_summary']},
        success_within_s={str(d):sum(r['primary_part_success'] and r['total_task_s']<=d
                                    for r in rows) for d in (20, 30, 45, 60)},
        failures=dict(Counter(r['official']['result'] for r in rows if not r['primary_part_success'])),
        duration_comparison_trials=sum(r['selection_diagnostics']['extra_calls']>0 for r in rows),
        duration_changed_choice=sum(r['selection_diagnostics']['changed_ready_choice'] for r in rows),
        extra_comparison_s=sum(r['selection_diagnostics']['extra_wall_s'] for r in rows),
        total_predicted_motion_saved_s=sum(r['selection_diagnostics']['predicted_motion_saved_s'] for r in rows))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('batch', type=Path)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    batch, out = args.batch.resolve(), args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    protocol = json.loads((batch/'protocol.json').read_text())
    plan = json.loads((batch/'experiment_plan.json').read_text())
    assert sha(batch/'experiment_plan.json') == protocol['plan_sha256']
    assert sha(batch/'evaluation_protocol.json') == protocol['evaluation_protocol_sha256']
    source_mismatches = [name for name, digest in protocol['source_sha256'].items()
                         if not (ROOT/name).exists() or sha(ROOT/name) != digest]
    rows = json.loads((batch/'analysis/records.json').read_text())
    assert len(rows) == plan['planned_trials'], 'Incomplete batch'
    assert len({r['global_trial'] for r in rows}) == len(rows)
    phases = {r['trial']:r for r in json.loads((batch/'analysis/phase_contact_audit.json').read_text())}
    for r in rows:
        contacts = [c for c in phases[r['global_trial']]['contacts_by_link_and_phase']
                    if c['phase'] in ('observation', 'observation_motion', 'view_planning',
                                      'grasp_validation', 'grasp_execution', 'finished')]
        r['collision_summary'] = dict(
            occluder_any=any(c['kind']=='non_target' for c in contacts),
            occluder_observation=any(c['kind']=='non_target' and c['phase'] in
                ('observation', 'observation_motion', 'view_planning') for c in contacts),
            occluder_grasp=any(c['kind']=='non_target' and c['phase']=='grasp_execution' for c in contacts),
            palm_arm_table=any(c['kind']=='table' and c['link'] not in (9, 10) for c in contacts),
            finger_table=any(c['kind']=='table' and c['link'] in (9, 10) for c in contacts),
            target_nonfinger=any(c['kind']=='target_nonfinger' for c in contacts))
        candidates = [c for v in r['validation_trace'] for c in v.get('candidates', [])]
        r['planning_checks'] = dict(attempts=len(candidates), results=dict(Counter(c['result'] for c in candidates)),
            wall_s=sum(c['wall_s'] for c in candidates),
            validation_s=sum(v.get('wall_s', 0) for v in r['validation_trace']))
        r['executed_grasp'] = 'pregrasp_start_ros_s' in r['executor']
        extra = []
        saved = 0.
        changed = False
        for event in r['validation_trace']:
            cs = event.get('candidates', [])
            first_ready = next((i for i, c in enumerate(cs) if c['result']=='ready'), None)
            if first_ready is not None:
                extra += cs[first_ready+1:]
                changed |= event.get('selected_rank', first_ready) != cs[first_ready]['rank']
            saved += event.get('first_ready_motion_s', 0)-event.get('selected_motion_s', 0)
        r['selection_diagnostics'] = dict(extra_calls=len(extra), extra_wall_s=sum(c['wall_s'] for c in extra),
            changed_ready_choice=changed, predicted_motion_saved_s=saved)
    methods = {arm:summarize([r for r in rows if r['selection_arm']==arm]) for arm in ARMS}
    objects = {oid:{arm:summarize([r for r in rows if r['object_id']==oid and r['selection_arm']==arm])
                    for arm in ARMS} for oid in dict.fromkeys(r['object_id'] for r in rows)}
    key = lambda r:(r['scene_id'], r['part_task'], r['repeat'])
    grouped = {arm:{key(r):r for r in rows if r['selection_arm']==arm} for arm in ARMS}
    shared = ['backend', 'backend_seed', 'information', 'allowed_parts', 'task', 'stability_window',
        'motion_objective', 'finger_contact_guard', 'support_cost_weight', 'support_best_stable',
        'fast_contacts', 'author_complete_approach', 'author_candidate_limit', 'contact_path_samples',
        'config', 'known_table_prior', 'collect_execution_environment', 'author_grasp_map',
        'execution_repair', 'collision_profile', 'author_planning_feedback']
    pairs, paired = {}, {}
    for arm in ARMS[1:]:
        old, new = grouped['baseline'], grouped[arm]
        assert old.keys() == new.keys()
        comparison = []
        for k in old:
            a, b = old[k], new[k]
            for field in shared:
                assert a[field] == b[field], (k, arm, field)
            assert len(a['audit']['initial_objects']) == len(b['audit']['initial_objects'])
            qdiff = max(abs(x-y) for x, y in zip(a['audit']['initial_q'], b['audit']['initial_q']))
            pose_diff = max(abs(x-y) for ao, bo in zip(a['audit']['initial_objects'], b['audit']['initial_objects'])
                for ap, bp in zip(ao['pose'], bo['pose']) for x, y in zip(ap, bp))
            comparison.append(dict(scene=k, old_trial=a['global_trial'], new_trial=b['global_trial'],
                old_success=a['primary_part_success'], new_success=b['primary_part_success'],
                old_s=a['total_task_s'], new_s=b['total_task_s'],
                initial_joint_max_error_rad=qdiff, initial_object_pose_max_abs_difference=pose_diff))
        joint = [p for p in comparison if p['old_success'] and p['new_success']]
        paired[arm] = dict(n=len(comparison), both_success=len(joint),
            new_only=sum(p['new_success'] and not p['old_success'] for p in comparison),
            old_only=sum(p['old_success'] and not p['new_success'] for p in comparison),
            both_failure=sum(not p['new_success'] and not p['old_success'] for p in comparison),
            mean_time_change_on_joint_success_s=stats.mean(p['new_s']-p['old_s'] for p in joint) if joint else None,
            median_time_change_on_joint_success_s=stats.median(p['new_s']-p['old_s'] for p in joint) if joint else None,
            initial_joint_max_error_rad=max(p['initial_joint_max_error_rad'] for p in comparison),
            initial_object_pose_max_abs_difference=max(p['initial_object_pose_max_abs_difference'] for p in comparison))
        pairs[arm] = comparison
    result = dict(batch=str(batch), source_mismatches=source_mismatches, methods=methods,
                  objects=objects, paired=paired, pairs=pairs)
    (out/'summary.json').write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n')
    fields = ['global_trial', 'selection_arm', 'scene_id', 'object_id', 'part_task', 'part_task_name',
        'physical_success', 'primary_part_success', 'total_task_s', 'vgn_calls', 'official', 'failure_reason',
        'collision_summary', 'executed_grasp', 'planning_checks', 'selection_diagnostics']
    (out/'trial_details.json').write_text(json.dumps([{k:r[k] for k in fields} for r in rows], ensure_ascii=False, indent=2)+'\n')
    lines = [f'# 2026-11-18：执行候选选择的 {len(rows)} 次配对对照', '',
        '三组共享固定桌面先验、累计可见遮挡物地图、部位任务、抓取网络、视角评分、相机运动代价、执行速度和成功规则。这里只比较开发版内部的执行候选选择，不是原版 ActiveGrasp 论文基线对照。', '',
        '| 方法 | 抓起 | 指定部位成功 | 平均总耗时 | 中位数 | 90%分位 | 平均候选检查时间 |',
        '|---|---:|---:|---:|---:|---:|---:|']
    for arm, s in methods.items():
        lines.append(f"| {NAMES[arm]} | {s['pickup']}/{s['n']} | {s['task']}/{s['n']} | {s['mean_s']:.2f}s | {s['median_s']:.2f}s | {s['p90_s']:.2f}s | {s['mean_candidate_check_s']:.2f}s |")
    lines += ['', '总耗时包含失败尝试和额外比较，失败试验也计入均值；不包括重置、模型加载和暖机。融合帧数不是独立观察位置数。', '',
        '| 方法 | 20秒内完成 | 30秒内完成 | 45秒内完成 | 60秒内完成 | 融合帧均值 | 路径检查总数 |',
        '|---|---:|---:|---:|---:|---:|---:|']
    for arm, s in methods.items():
        d = s['success_within_s']
        lines.append(f"| {NAMES[arm]} | {d['20']} | {d['30']} | {d['45']} | {d['60']} | {s['mean_frames']:.1f} | {s['candidate_checks']} |")
    lines += ['', '## 配对结果', '', '| 相对现有版本 | 双方成功 | 新版独有成功 | 现有独有成功 | 双方成功时平均时间变化 |', '|---|---:|---:|---:|---:|']
    for arm, s in paired.items():
        lines.append(f"| {NAMES[arm]} | {s['both_success']} | {s['new_only']} | {s['old_only']} | {s['mean_time_change_on_joint_success_s']:+.2f}s |")
    lines += ['', '## 逐次结果', '', '| 编号 | 场景 | 任务 | 组别 | 抓起/部位成功 | 总秒数 | 路径检查次数/秒数 | 结果 |', '|---:|---|---|---|---|---:|---|---|']
    for r in rows:
        c = r['planning_checks']
        lines.append(f"| {r['global_trial']} | {r['scene_id']} | {r['part_task_name']} | {r['selection_arm']} | {r['physical_success']}/{r['primary_part_success']} | {r['total_task_s']:.2f} | {c['attempts']} / {c['wall_s']:.2f} | {r['failure_reason']} |")
    lines += ['', '## 可复核性和解释边界', '',
        f"- 注册源码与当前源码不一致项：{source_mismatches}。计划、评价规则 SHA256 已核对。",
        '- 每个场景/任务只有一个种子，三组按轮换顺序交错执行。结果是固定开发场景诊断，不是未见物体泛化证明。',
        '- 配对共享初始场景、部位和网络采样种子，但连续相机采样、运动规划和执行仍有时序随机性；单个短时差不能归因到新方法。',
        '- 失败恢复组同时包含稳定备选开放、候选多样化与短期重试记忆，属于一个恢复策略组合，不能据此分别宣称三个组件各自有效。',
        '- 动作时间组只在首个可行轨迹预计超过6秒时继续比较；最多两个可行动作。额外比较预算在调用之间检查，非可中断的硬实时保证。所有开销均进入总时间。',
        '- 碰撞地图只含看见过的非目标遮挡物；已知桌面用于软代价，未变成新的硬障碍。没有把未观测目标几何或隐藏空域作为在线先验。',
        '- 部位成功按批次冻结的双指主要受力接触规则核验，允许指宽尺度的表面边界邻域。与旧3毫米全接触规则分别记录。',
        '- 物理接触单独统计，不把每次碰触自动当作任务失败。完整网格、真值位姿仅用于仿真传感器和离线评价。', '']
    (out/'detailed_results.md').write_text('\n'.join(lines))
    print(json.dumps(dict(methods=methods, paired=paired, source_mismatches=source_mismatches), ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
