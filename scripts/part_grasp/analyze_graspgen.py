"""Full-system outcomes, with actual part contacts audited only after execution."""
import argparse,hashlib,json,sys
from collections import Counter
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parents[2];REPO=ROOT
sys.path.insert(0,str(REPO/'scripts/contact_smoke'))
from analyze import audit_contacts
from contact_success import ContactSuccessEvaluator, describe, primary_success
from frozen_annotations import FrozenAnnotations

NAMES={
 'execution_baseline':'现有可见障碍检查＋首个可行抓法',
 'execution_recovery':'失败后开放稳定备选＋减少重复尝试',
 'execution_duration':'同一候选池＋预计动作时间选择',
 'vgn_region':'VGN＋部位区域 NBV',
 'gg_diffusion_region':'GraspGen 普通采样＋部位区域 NBV',
 'gg_part_region':'GraspGen 部位引导采样＋部位区域 NBV',
 'gg_part_contact':'同一 GraspGen 后端＋接触信息 NBV',
 'gg_part_geometry':'同一 GraspGen 后端＋几何 NBV',
 'gg_region_retry':'部位区域 NBV＋候选规划回退',
 'gg_contact_retry':'接触信息 NBV＋候选规划回退',
 'gg_verify_retry':'推测接触再验证 NBV＋候选规划回退',
 'gg_contact_complete':'接触 NBV＋完整接近＋候选回退',
 'gg_region_complete':'部位区域 NBV＋完整接近＋候选回退',
 'gg_verify_complete':'推测接触再验证＋完整接近＋候选回退',
 'gg_contact_feedback':'接触 NBV＋完整接近规划反馈',
 'gg_region_feedback':'部位区域 NBV＋相同规划反馈',
 'gg_verify_feedback':'推测接触再验证＋相同规划反馈',
 'vgn_region_feedback':'VGN＋部位区域 NBV＋相同规划反馈',
 'gg_contact_nomap':'GraspGen 接触 NBV＋抓取规划不加环境地图',
 'gg_region_nomap':'GraspGen 部位区域 NBV＋相同执行设置',
 'gg_verify_nomap':'接触假设验证 NBV＋相同执行设置',
 'vgn_region_nomap':'VGN 部位区域 NBV＋相同执行设置',
 'gg_contact_support_nomap':'接触 NBV＋观测桌面软代价',
 'gg_contact_support_best_nomap':'接触 NBV＋桌面软代价＋一致稳定选择',
 'gg_contact_support_best_fast_nomap':'同一基准＋接触计算提速',
 'gg_focus_support_best_fast_nomap':'计算提速＋部位尺度与弱侧接触评分',
 'gg_fix_support_best_fast_nomap':'只修桌面估计与重试',
 'gg_observed_support_best_fast_feedback':'桌面修复＋可见障碍避让＋手掌接近检查',
 'gg_obstacles_support_best_fast_feedback':'共享已知桌面＋仅可见遮挡物路径检查',
 'gg_path_support_best_fast_nomap':'针对性评分＋少量沿途接触评价',
}


def main():
 p=argparse.ArgumentParser();p.add_argument('run',type=Path);a=p.parse_args()
 base=a.run.resolve();out=base/'analysis';out.mkdir(exist_ok=True)
 rows=json.loads((base/'trial_records.json').read_text())
 meta={m['trial']+1:m for m in json.loads((base/'state_recordings.json').read_text())}
 metric_path=base/'evaluation_protocol.json'
 metric=json.loads(metric_path.read_text()) if metric_path.exists() else None
 if metric is not None:
    protocol=json.loads((base/'protocol.json').read_text())
    assert hashlib.sha256(metric_path.read_bytes()).hexdigest()==protocol['evaluation_protocol_sha256']
 annotations=FrozenAnnotations(base)
 evaluator=ContactSuccessEvaluator(metric, label_loader=annotations.labels) if metric is not None else None
 results=[]
 for row in rows:
    trial=row['global_trial'];record=meta[trial]
    physics_file=base/record['physics_file'];state_file=base/record['state_file']
    physics=[json.loads(line) for line in physics_file.read_text().splitlines()]
    audit=audit_contacts(row,physics,annotation_provider=annotations)
    success=bool(audit['tasks'][row['part_task']]['posthoc_compatible_success'])
    trace=json.loads((base/f'part_trace_{trial:02d}.json').read_text())
    backend=json.loads((base/f'backend_trace_{trial:02d}.json').read_text())
    if success:reason='实际抓起且双指部位核验通过'
    elif row['physical_success']:
        reason='抓起，但实际部位未确定' if audit['unknown_contacts'] else '抓起，但接触了不允许部位'
    elif not row['validation_trace']:reason='未找到稳定且可达的部位候选：'+row['stop_reason']
    elif row['official']['result']=='succeeded':reason='执行接口报告成功，但没有满足真实稳定抬升标准'
    elif row['official']['result'] in ('maximum_observations','search_wall_limit','maximum_decisions'):
        reason='规划反馈后仍未找到可执行部位候选：'+row['official']['result']
    else:reason='执行阶段：'+row['official']['result']
    first_stable=next((x['frame'] for x in row['observation_trace'] if x['stable']),None)
    results.append(dict(row,task_success=success,contact_audit=audit,failure_reason=reason,
        total_task_s=sum(row['official'].get(k,0) for k in ('search_time','grasp_time')),
        source_state_file=str(state_file),state_sha256=hashlib.sha256(state_file.read_bytes()).hexdigest(),
        physics_file=str(physics_file),semantic_first=trace[0],semantic_last=trace[-1],
        max_visible_allowed_pixels=max(t['visible_allowed_pixels'] for t in trace),
        first_stable_frame=first_stable,view_decisions=len(row['path_decisions']),
        backend_calls=len(backend),backend_total_s=sum(t['wall_s'] for t in backend),
        max_compatible_quality=max((t.get('max_compatible_quality') or 0 for t in trace),default=0),
        max_candidates=max(t['candidate_count'] for t in row['observation_trace']),
        final_grasp_result=row['official']['result']))
    item=results[-1]
    if evaluator is not None:
        item['primary_contact_audit']=evaluator.audit(item)
        item['primary_part_success']=item['primary_contact_audit']['success']
        item['legacy_strict_failure_reason']=reason
        if item['primary_part_success']:reason='实际抓起且本批部位核验通过'
        elif row['physical_success']:reason='抓起，但两指主要接触未同时满足本批部位规则'
        item['failure_reason']=reason
    print(trial,row['method'],row['part_task'],row['scene_id'],row['physical_success'],primary_success(item),reason,flush=True)
 (out/'records.json').write_text(json.dumps(results,ensure_ascii=False,indent=2)+'\n')
 summary={}
 for method in dict.fromkeys(r['method'] for r in results):
    group=[r for r in results if r['method']==method]
    summary[method]=dict(trials=len(group),pickups=sum(r['physical_success'] for r in group),
        task_successes=sum(r['task_success'] for r in group),
        primary_part_successes=sum(primary_success(r) for r in group),
        mean_task_seconds=float(np.mean([r['total_task_s'] for r in group])),
        mean_frames=float(np.mean([r['vgn_calls'] for r in group])),
        mean_decisions=float(np.mean([r['view_decisions'] for r in group])),
        failures=dict(Counter(r['failure_reason'] for r in group if not primary_success(r))))
 (out/'summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2)+'\n')
 lines=['# GraspGen 与任务信息评分：实际机械臂闭环结果','',
  '每次运行都从初始遮挡观测出发，经真实相机运动、历史融合、候选生成、预抓取规划、接近、闭合和抬升。输入为当前及过去可见标签；不读取隐藏网格或目标真值位姿。所有 GraspGen 组共享候选接触代理、12 帧固定姿态复评分、0.8 阈值、IK 和运动代价；执行器开关以各行注册配置为准。VGN 行沿用 0.9 和原体素历史，属于完整抓取后端包比较，不能归因于网络权重一项。',
  '', 'VGN 仍在每帧做旁路推理以保留原 TSDF/记录链，GraspGen 组的候选和停止由 GraspGen 决定；其耗时计入所有组。物理碰撞一直开启。后续 complete/feedback 组检查完整接近和实际到位，不增加障碍物膨胀或未知空间门槛。nomap 组只取消抓取规划的环境碰撞地图，相机规划仍用观测地图，不得据此声称避障有效。具体执行与地图开关见 experiment_plan.json。',
  '', describe(metric) if metric is not None else '历史批次：使用 3 mm 全接触严格规则。',
  '', '| 方法 | 抓起 | 本批部位成功 | 旧 3 mm 严格成功 | 平均总时间 | 平均融合帧 | 平均视角决策 |', '|---|---:|---:|---:|---:|---:|---:|']
 for method,s in summary.items():lines.append(f"| {NAMES[method]} | {s['pickups']}/{s['trials']} | {s['primary_part_successes']}/{s['trials']} | {s['task_successes']}/{s['trials']} | {s['mean_task_seconds']:.2f} s | {s['mean_frames']:.1f} | {s['mean_decisions']:.1f} |")
 lines+=['','## 逐次结果','','| 次数 | 物体/朝向 | 部位 | 方法 | 抓起/部位 | 时间 | 帧数 | 实际接触与失败原因 |','|---:|---|---|---|---|---:|---:|---|']
 for r in results:
    parts=' / '.join('、'.join(r['contact_audit']['finger_parts'][str(i)]) or '无接触' for i in (9,10))
    lines.append(f"| {r['global_trial']} | {r['scene_id']} | {r['part_task_name']} | {NAMES[r['method']]} | {r['physical_success']}/{primary_success(r)} | {r['total_task_s']:.2f}s | {r['vgn_calls']} | {parts}（旧 3 mm 最近面标签）；{r['failure_reason']} |")
 lines+=['','## 指标与边界','',
  '- 抓起：最终抬升超过 2 cm、最终两指接触、连续保持至少 30 个 60 Hz 物理帧。',
  '- 部位成功按本批 evaluation_protocol.json 核验；无该协议的历史批次沿用 3 mm 全接触规则。task_success 字段保留旧严格结果，primary_part_success 为本批主指标。完整网格与物体位姿仅供离线核验。',
  '- 帧数是融合/推理次数，不是不同相机角度；找到稳定候选即可停止，不要求看满 80 帧。',
  '- 总时间包含观察、两种推理、候选筛选、视角评分/规划与抓取执行；不含重置及模型启动/暖机。',
  '- 固定开发场景与重复运行用于诊断，没有未见实例泛化结论。初始物体状态、非预期接触、每次评分、候选历史和物理过程均保存在原始日志。',
  '- 部位包围盒提议来自可见点云，不代表已经把隐藏部分补全。所有新候选仍必须获得已观察双侧接触证据；不能把预测区域当作已知空域。','']
 (out/'report.md').write_text('\n'.join(lines))


if __name__=='__main__':main()
