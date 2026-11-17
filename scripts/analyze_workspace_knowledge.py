"""All-attempt, same-condition analysis of workspace-information ablations."""
import argparse
from collections import Counter
import json
from pathlib import Path
import subprocess
import sys
import numpy as np
from analyze_path_information import stats,mean

ROOT=Path(__file__).resolve().parents[2]
METHODS=['depth_task','prior_geometry','prior_task']
LABELS={'depth_task':'现有开发基准：深度证据＋任务评分',
        'prior_geometry':'共享先验＋几何评分','prior_task':'共享先验＋任务评分'}


def main():
    p=argparse.ArgumentParser();p.add_argument('run',type=Path);a=p.parse_args();run=a.run.resolve()
    subprocess.run([sys.executable,str(ROOT/'runtime/feedback/analyze.py'),str(run)],check=True,stdout=subprocess.DEVNULL)
    dest=run/'analysis';rows=json.loads((dest/'records.json').read_text())
    for r in rows:
        audit=r['phase_contact_audit']
        sensing=audit['observation_finger_target_contact_steps'] or any(v for k,v in audit['contacts_by_phase'].items()
            if k in ('observation','view_planning','observation_motion'))
        r['strict_clean']=bool(r['clean_task_success'] and not sensing)
        r['observation_contact']=bool(sensing);r['unexpected_contact']=bool(sensing or any(r['contacts'].values()))
        r['extra_scoring_s']=0.;r['path_choice_changes']=0
        r['view_planning_s']=sum(x['planning_s'] for d in r['path_decisions'] for x in d['paths'])
        last=r['validation_trace'][-1] if r['validation_trace'] else None
        r['failure_stage']='none' if r['task_success'] else ('wrong_direction' if r['physical_success'] else
            ('execution' if r['official'].get('grasp_time') else (last['result'] if last else r['stop_reason'])))
        evidence=[x['corridor'] for v in r['validation_trace'] for c in v['candidates'] for x in c['attempts'] if 'corridor'in x]
        r['knowledge_audit']=dict(queries=len(evidence),
            prior_only_samples_used=sum(x['prior_only_samples_used'] for x in evidence),
            full_paths_that_need_prior_to_pass=sum(x['observed_free_fraction']<.9<=x['free_fraction'] for x in evidence),
            prior_contradicted=any(d['map']['workspace_knowledge']['contradicted'] for d in r['path_decisions']) or
                any(v['map']['workspace_knowledge']['contradicted'] for v in r['validation_trace']),
            first_validation=r['validation_trace'][0]['result'] if r['validation_trace'] else None,
            first_stable_frame=next((o['frame'] for o in r['observation_trace'] if o['stable']),None))
        assert r['vgn_calls']==len(r['observation_trace'])==len(r['pool_trace'])
        for d in r['path_decisions']:
            if d['chosen'] is not None:assert d['paths'][d['chosen']]['feasible']
    summary={}
    for m in METHODS:
        rs=[r for r in rows if r['method']==m];s=stats(rs)
        s.update(mean_search_s=mean([r['official']['search_time'] for r in rs]),
            first_validation_ready=sum(r['knowledge_audit']['first_validation']=='ready' for r in rs),
            unknown_feedback_events=sum(v['result']=='observe_unknown_corridor' for r in rs for v in r['validation_trace']),
            prior_contradiction_trials=sum(r['knowledge_audit']['prior_contradicted'] for r in rs),
            trials_with_prior_enabled_acceptance=sum(r['knowledge_audit']['full_paths_that_need_prior_to_pass']>0 for r in rs))
        summary[m]=s
    strata={key:{value:{m:stats([r for r in rows if r['method']==m and r[key]==value]) for m in METHODS}
        for value in sorted({r[key] for r in rows})} for key in ('task','band','family')}
    pairs=[];paired={}
    key=lambda r:(r['scene_id'],r['task'],r['repeat'])
    for first,second in [('depth_task','prior_task'),('prior_geometry','prior_task')]:
        left={key(r):r for r in rows if r['method']==first}
        right={key(r):r for r in rows if r['method']==second};assert left.keys()==right.keys()
        group=[]
        for k,x in left.items():
            y=right[k]
            group.append(dict(methods=[first,second],scene=k[0],task=k[1],repeat=k[2],trials=[x['global_trial'],y['global_trial']],
                strict_clean=[x['strict_clean'],y['strict_clean']],task_success=[x['task_success'],y['task_success']],
                total_s=[x['total_task_s'],y['total_task_s']],frames=[x['vgn_calls'],y['vgn_calls']],
                delta_s=y['total_task_s']-x['total_task_s']))
        both=[r for r in group if all(r['strict_clean'])]
        paired[first+'_vs_'+second]=dict(n=len(group),both_clean=len(both),
            first_only_clean=sum(r['strict_clean']==[True,False] for r in group),
            second_only_clean=sum(r['strict_clean']==[False,True] for r in group),
            neither_clean=sum(not any(r['strict_clean']) for r in group),
            jointly_clean_mean_delta_s=mean([r['delta_s'] for r in both]),
            jointly_clean_median_delta_s=float(np.median([r['delta_s'] for r in both])) if both else None,
            jointly_clean_mean_frames_delta=mean([r['frames'][1]-r['frames'][0] for r in both]))
        pairs.extend(group)
    for name,value in [('records',rows),('knowledge_summary',summary),('knowledge_strata',strata),('knowledge_pairs',pairs),('knowledge_paired_summary',paired)]:
        (dest/(name+'.json')).write_text(json.dumps(value,ensure_ascii=False,indent=2)+'\n')
    lines=['# 工作空间信息分类：完整实验结果','',
        '所有尝试均计入分母；严格成功指完成任务且全程没有审计定义的非预期接触。总时间为搜索＋执行墙钟时间，不含重置。',
        '第一项对照包含新增先验的利用，不能算作任务 NBV 的独立贡献。第二项对照两组共享先验、任务过滤和全部执行后端。','',
        '| 方法 | 次数 | 任务成功 | 严格成功 | 平均总时间 s | 平均搜索 s | 平均帧数 | 首检通过 | 通道补看事件 |',
        '|---|---:|---:|---:|---:|---:|---:|---:|---:|']
    for m,s in summary.items():lines.append(f"| {LABELS[m]} | {s['n']} | {s['task']} | {s['strict_clean']} | {s['mean_total_s']:.2f} | {s['mean_search_s']:.2f} | {s['mean_frames']:.2f} | {s['first_validation_ready']} | {s['unknown_feedback_events']} |")
    lines+=['','平均时间包括失败，不能单独作为效率提升结论。双方均严格成功的配对统计：','','```json',json.dumps(paired,ensure_ascii=False,indent=2),'```','',
        '| 时间上限内严格成功 | 现有基准 | 先验＋几何 | 先验＋任务 |','|---|---:|---:|---:|']
    for t in ('20','30','45','60','90','180'):lines.append('| '+t+' s | '+' | '.join(str(summary[m]['strict_success_by_s'][t]) for m in METHODS)+' |')
    lines+=['','## 分层结果','','| 条件 | 方法 | 次数 | 任务成功 | 严格成功 | 平均帧数 |','|---|---|---:|---:|---:|---:|']
    for dim in ('task','band'):
        for v,groups in strata[dim].items():
            for m,s in groups.items():lines.append(f"| {dim}={v} | {LABELS[m]} | {s['n']} | {s['task']} | {s['strict_clean']} | {s['mean_frames']:.2f} |")
    lines+=['','## 每次试验','','| 编号 | 方法 | 场景/任务 | 任务/严格成功 | 总时间 s | 帧数 | 原因 |','|---:|---|---|---|---:|---:|---|']
    for r in rows:lines.append(f"| {r['global_trial']} | {LABELS[r['method']]} | {r['scene_id']}/{r['task']} | {r['task_success']}/{r['strict_clean']} | {r['total_task_s']:.2f} | {r['vgn_calls']} | {r['failure_stage']} |")
    lines+=['','## 所有非预期接触','','| 编号 | 方法 | 观察阶段 | 支撑面步数 | 非目标物体步数 | 非手指碰目标步数 |','|---:|---|---|---:|---:|---:|']
    for r in rows:
        if r['unexpected_contact']:lines.append(f"| {r['global_trial']} | {LABELS[r['method']]} | {r['observation_contact']} | {r['contacts']['robot_support_contact_steps']} | {r['contacts']['robot_other_object_contact_steps']} | {r['contacts']['nonfinger_target_contact_steps']} |")
    lines+=['','## 解释边界','',
        '本批是已检查过的开发场景、每条件一次。不能据此宣称统计显著或跨场景泛化。相同条件内方法相邻运行、顺序随机；OMPL 和实时感知时序未逐位锁定。',
        '有限采样的 90% 门槛保留，完整动作碰撞检查保留。它们仍不是对全部未知空间的安全证明。',
        '静态上方空域先验必须成立；另用完整物理轨迹离线审计，完整几何不提供给在线算法。','']
    (dest/'knowledge_report.md').write_text('\n'.join(lines)+'\n')
    print(json.dumps(dict(summary=summary,paired=paired),ensure_ascii=False,indent=2))


if __name__=='__main__':main()
