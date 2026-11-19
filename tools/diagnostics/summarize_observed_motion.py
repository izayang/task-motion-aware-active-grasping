"""Summarize the registered stationary-scene experiment without merging arms."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import statistics
import numpy as np

NAMES={'restored':'恢复版＋已知桌面','hand_sweep':'再加夹爪接近软评分',
       'full_motion':'再加整臂路径软评分'}


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('batch',type=Path)
    args=ap.parse_args();b=args.batch.resolve()
    rows=json.loads((b/'analysis/records.json').read_text())
    plan=json.loads((b/'experiment_plan.json').read_text())
    assert len(rows)==len(plan['trials'])
    groups={a:[r for r in rows if r['ablation_arm']==a] for a in NAMES}
    stage={r['global_trial']:r for r in json.loads((b/'analysis/execution_stage_audit.json').read_text())}
    motion={r['global_trial']:r for r in json.loads((b/'analysis/target_motion_audit.json').read_text())}
    stats={}
    for arm,rs in groups.items():
        ts=[r['total_task_s'] for r in rs]
        path_events=[e for r in rs for e in r['validation_trace'] if e.get('selection')=='observed_motion_soft_cost']
        stats[arm]=dict(n=len(rs),pickups=sum(r['physical_success'] for r in rs),
            part_successes=sum(r['primary_part_success'] for r in rs),mean_s=statistics.mean(ts),
            median_s=statistics.median(ts),p90_s=float(np.percentile(ts,90)),
            mean_search_s=statistics.mean(r['official']['search_time'] for r in rs),
            mean_grasp_s=statistics.mean(r['official'].get('grasp_time',0) for r in rs),
            mean_frames=statistics.mean(r['vgn_calls'] for r in rs),
            success_by_deadline={str(t):sum(r['primary_part_success'] and r['total_task_s']<=t for r in rs) for t in (20,30,45)},
            official_results=dict(Counter(r['official']['result'] for r in rs)),
            changed_first_ready=sum(e.get('changed_first_ready',False) for e in path_events),
            motion_checks=sum(len(e['candidates']) for e in path_events),
            motion_check_time_s=sum(c.get('observed_motion',{}).get('wall_s',0) for e in path_events for c in e['candidates']),
            preclosure_motion_review=sum(motion[r['global_trial']]['status']=='review_required' for r in rs))
    key=lambda r:(r['scene_id'],r['part_task'],r['repeat'])
    reference={key(r):r for r in groups['restored']};pairs={}
    for arm in ('hand_sweep','full_motion'):
        g={key(r):r for r in groups[arm]};assert reference.keys()==g.keys()
        both=[k for k in reference if reference[k]['primary_part_success'] and g[k]['primary_part_success']]
        qdiff=[];pdiff=[]
        for k in reference:
            a,c=reference[k],g[k]
            for field in ('object_id','allowed_parts','backend_seed','stability_window','motion_objective',
                          'support_cost_weight','finger_contact_guard','known_table_prior','author_grasp_map'):
                assert a[field]==c[field],(k,field)
            qdiff.append(float(np.max(np.abs(np.array(a['audit']['initial_q'])-c['audit']['initial_q']))))
            for x,y in zip(a['audit']['initial_objects'],c['audit']['initial_objects']):
                pdiff.append(float(np.linalg.norm(np.array(x['pose'][0])-y['pose'][0])))
        pairs[arm]=dict(both_success=len(both),
            gained=[list(k) for k in reference if not reference[k]['primary_part_success'] and g[k]['primary_part_success']],
            lost=[list(k) for k in reference if reference[k]['primary_part_success'] and not g[k]['primary_part_success']],
            both_success_mean_time_change_s=statistics.mean(g[k]['total_task_s']-reference[k]['total_task_s'] for k in both) if both else None,
            max_initial_joint_component_difference_rad=max(qdiff),max_initial_object_translation_difference_m=max(pdiff))
    initialization=[json.loads(l) for l in (b/'scene_initialization.jsonl').read_text().splitlines()]
    assert len(initialization)==len(rows) and all(x['status']=='stationary' for x in initialization)
    result=dict(methods=stats,pairs=pairs,initialization=dict(n=len(initialization),
        maximum_setup_sim_s=max(x['simulated_s'] for x in initialization),
        maximum_final_linear_m_s=max(x['final_max_linear_m_s'] for x in initialization),
        maximum_final_angular_rad_s=max(x['final_max_angular_rad_s'] for x in initialization)),
        protocol_sha256=hashlib.sha256((b/'protocol.json').read_bytes()).hexdigest())
    (b/'analysis/controlled_summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    lines=['# 接近与闭合失败排查：静止场景配对测试','',
        '三组都以 GitHub speedup 开发版为基础，加入同一已知桌面及静止初始化。这里的“恢复版”不是论文原版 ActiveGrasp。',
        '', '## 控制变量','',
        '5 类物体、11 个指定部位任务、每任务两种有遮挡物的摆放，共 22 个条件；三组轮换顺序运行，共 66 次。每条件一个网络种子，是开发集验证，不代表新物体泛化。',
        '同一 GraspGen、可见部位标签与累积观测、任务 NBV、观察运动代价 0.25、12 帧候选稳定条件、0.8 质量阈值、最多 4 个动作候选、规划器和执行速度。',
        '所有物体被动仿真至线速度 <1 mm/s、角速度 <0.01 rad/s 连续 1 秒后，才计算初始目标框并启动观测和计时。机械臂保持重置关节目标，防止继承上次电机命令。没有冻结目标或调整摩擦系数。',
        '已知桌面属于共享输入；目标框及当前可见部位标签作为提供的任务输入。障碍评分只使用已有深度融合点云与已知机器人模型，不访问隐藏场景几何。',
        '', '## 改动','',
        '- 夹爪接近评分：已观测点是否落入张开夹爪及最后 6 cm 接近扫过的实体体积；闭合间隙不算实体。按点数给 0–1 软代价，权重 0.2；不膨胀机器人，不惩罚未知区域。',
        '- 整臂路径评分：对已有稳定候选预规划的到达及接近轨迹，采样机械臂各连杆位置，计量与观测点的干涉，权重 0.3；最多比较 4 个。遇到几乎无干涉候选可提前停止。不会因这一评分直接否决全部动作。',
        '- 所有组保留物理接触，抓取规划环境地图沿用恢复版空地图设置；观察规划使用观测地图。新增评分不是完整碰撞规划器，也不是连续路径安全证明。',
        '', '## 结果','',
        '| 方法 | 稳定抓起 | 指定部位成功 | 全部尝试均时 | 中位数 | P90 | 平均融合帧 |',
        '|---|---:|---:|---:|---:|---:|---:|']
    for a,s in stats.items():
        lines.append(f"| {NAMES[a]} | {s['pickups']}/{s['n']} | {s['part_successes']}/{s['n']} | {s['mean_s']:.2f}s | {s['median_s']:.2f}s | {s['p90_s']:.2f}s | {s['mean_frames']:.1f} |")
    lines+=['','全部尝试时间含观察、推理、评分、规划和执行；不含环境重置和模型暖机。融合帧不是独立观察位置数量。稳定抓起沿用抬高超过 2 cm、最终双指接触且末段连续保持 0.5 秒；部位指标沿用本批冻结的 evaluation_protocol.json，未为提高数字更改阈值。',
        '', '## 逐次结果和物理证据','',
        '下列位移是从抓取动作开始到闭合命令前的最大位移；用于排查推移，不能仅凭位移或障碍接触自动判失败。闭合和抬升的正常目标运动单独存于 execution_stage_audit.json。',
        '', '| ID | 条件/部位 | 设置 | 抓起/部位 | 总时间 | 执行结果 | 闭合前目标位移 |',
        '|---:|---|---|---|---:|---|---:|']
    for r in rows:
        n=r['global_trial'];m=motion[n]['grasp_approach_maximum']
        lines.append(f"| {n} | {r['scene_id']} / {r['part_task']} | {NAMES[r['ablation_arm']]} | {r['physical_success']}/{r['primary_part_success']} | {r['total_task_s']:.2f}s | {r['official']['result']} | {m['translation_m']*1000:.1f} mm / {m['rotation_deg']:.1f}° |")
    lines+=['','## 原始记录','',
        '- experiment_plan.json、protocol.json、registered_source.zip：运行前注册及代码快照。',
        '- scene_initialization.jsonl：每次静止检查，场景设置时间单独记录。',
        '- trial_records.json、backend_trace_*.json、physics_trial_*.jsonl：候选、执行、60 Hz 接触与物体运动。',
        '- analysis/records.json：部位离线核验；controlled_summary.json：分组及配对统计。',
        '- analysis/execution_stage_audit.json：按真实动作命令时间分段的接触与位移；target_motion_audit.json：闭合前目标推移审计。','']
    (b/'analysis/controlled_report.md').write_text('\n'.join(lines))
    print(json.dumps(result,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
