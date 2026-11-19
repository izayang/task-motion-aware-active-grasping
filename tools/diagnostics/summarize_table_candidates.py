"""Proposal-only paired summary, including regressions and actual movement."""
import argparse
from collections import Counter
import json
from pathlib import Path
import statistics
import numpy as np


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('batch',type=Path)
    args=ap.parse_args();b=args.batch.resolve();out=b/'analysis'
    rows=json.loads((out/'records.json').read_text());assert len(rows)==44
    for r in rows:
        trace=json.loads((b/f"backend_trace_{r['global_trial']:02d}.json").read_text())
        r['new_table_proposals_generated']=sum(t.get('table_refinement_candidates',0) for t in trace)
    plan=json.loads((b/'experiment_plan.json').read_text())
    for a,c in zip(plan['trials'][::2],plan['trials'][1::2]):
        assert {k:v for k,v in a.items() if k not in ('global_trial','ablation_arm','table_refinement')}=={k:v for k,v in c.items() if k not in ('global_trial','ablation_arm','table_refinement')}
    motion={r['global_trial']:r for r in json.loads((out/'target_motion_audit.json').read_text())}
    review_path=out/'disturbance_review.json'
    excluded={r['global_trial'] for r in json.loads(review_path.read_text())['cases']
              if r['decision']=='not_accepted_as_undisturbed_task_success'} if review_path.exists() else set()
    names={'hand_sweep':'夹爪接近评分','table_proposals':'同一系统＋桌面感知候选'}
    stats={}
    for arm in names:
        rs=[r for r in rows if r['ablation_arm']==arm]
        times=[r['total_task_s'] for r in rs]
        stats[arm]=dict(n=len(rs),pickup=sum(r['physical_success'] for r in rs),
            part_success=sum(r['primary_part_success'] for r in rs),
            part_success_after_recorded_motion_review=sum(r['primary_part_success'] and r['global_trial'] not in excluded for r in rs),
            mean_s=statistics.mean(times),median_s=statistics.median(times),p90_s=float(np.percentile(times,90)),
            mean_frames=statistics.mean(r['vgn_calls'] for r in rs),
            within_30s=sum(r['primary_part_success'] and r['total_task_s']<=30 for r in rs),
            results=dict(Counter(r['official']['result'] for r in rs)),
            target_motion_review=[r['global_trial'] for r in rs if motion[r['global_trial']]['status']=='review_required'])
    key=lambda r:(r['scene_id'],r['part_task'])
    a={key(r):r for r in rows if r['ablation_arm']=='hand_sweep'}
    c={key(r):r for r in rows if r['ablation_arm']=='table_proposals'}
    both=[k for k in a if a[k]['primary_part_success'] and c[k]['primary_part_success']]
    pair=dict(both_success=len(both),
        gained=[list(k) for k in a if not a[k]['primary_part_success'] and c[k]['primary_part_success']],
        lost=[list(k) for k in a if a[k]['primary_part_success'] and not c[k]['primary_part_success']],
        both_success_mean_time_change_s=statistics.mean(c[k]['total_task_s']-a[k]['total_task_s'] for k in both) if both else None,
        maximum_initial_object_translation_difference_m=max(float(np.linalg.norm(np.array(x['pose'][0])-y['pose'][0])) for k in a for x,y in zip(a[k]['audit']['initial_objects'],c[k]['audit']['initial_objects'])))
    pair['nontriggered_outcome_disagreements']=[list(k) for k in a if not c[k]['new_table_proposals_generated'] and a[k]['primary_part_success']!=c[k]['primary_part_success']]
    pair['triggered_conditions']=sum(c[k]['new_table_proposals_generated']>0 for k in a)
    summary=dict(methods=stats,pair=pair,scope='Second seed, all 22 conditions, one toggle within each pair. No success threshold changes.')
    (out/'proposal_comparison.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2)+'\n')
    lines=['# 桌面感知候选：第二种子 44 次配对验证','',
        '两组共享静止初始化、已知桌面、GraspGen、任务 NBV、夹爪接近软评分、候选稳定与执行规则。只改变是否加入由可见部位点云和已知平面构建的新候选。整臂路径评分均关闭。',
        '新候选仍重新由相同判别器评分，满足原 0.8 阈值、可见双侧部位证据、禁止部位检查和 12 帧稳定历史。没有修改模型尺寸、物理参数或成功判据。',
        '', '| 设置 | 稳定抓起 | 指定部位成功 | 全部尝试均时 | 30 秒内成功 |', '|---|---:|---:|---:|---:|']
    for arm,s in stats.items():lines.append(f"| {names[arm]} | {s['pickup']}/{s['n']} | {s['part_success']}/{s['n']} | {s['mean_s']:.2f}s | {s['within_30s']}/{s['n']} |")
    lines+=['','同条件初始状态、种子与配置配对核对已完成。不同种子的成功率不能与上一轮直接相减；该轮内部差异也只属于固定开发条件的初步证据。',
        '异步相机/运动闭环即使同一网络种子仍存在运行差异。未实际生成新候选的条件若出现成败翻转，不能归因于新增提议；对应条件列在 proposal_comparison.json 的 nontriggered_outcome_disagreements。',
        '', '| ID | 条件/部位 | 设置 | 新提议数 | 抓起/部位 | 时间 | 执行结果 | 闭合前最大移动 |', '|---:|---|---|---:|---|---:|---|---:|']
    for r in rows:
        n=r['global_trial'];m=motion[n]['grasp_approach_maximum']
        lines.append(f"| {n} | {r['scene_id']} / {r['part_task']} | {names[r['ablation_arm']]} | {r['new_table_proposals_generated']} | {r['physical_success']}/{r['primary_part_success']} | {r['total_task_s']:.2f}s | {r['official']['result']} | {m['translation_m']*1000:.1f} mm / {m['rotation_deg']:.1f}° |")
    (out/'proposal_report.md').write_text('\n'.join(lines)+'\n')
    if excluded:
        newer=stats['table_proposals']
        with (out/'proposal_report.md').open('a') as handle:
            handle.write('\n## 目标预扰动复核\n\n第 '+ '、'.join(str(n) for n in sorted(excluded)) +
                ' 次虽然抓起并通过部位核验，但闭合前发生明确转动或推移，不计为符合用户要求的无预扰动任务成功。'+
                f"新增候选组从 {newer['part_success']}/{newer['n']} 部位抓起降为 {newer['part_success_after_recorded_motion_review']}/{newer['n']} 未见此类明显预扰动。原物理/部位指标不覆盖，依据见 disturbance_review.json。\n")
    print(json.dumps(summary,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
