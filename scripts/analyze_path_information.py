"""Audit paired endpoint/path experiments, keeping failures and scoring overhead."""
import argparse
from collections import Counter
import json
from pathlib import Path
import subprocess
import sys
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
METHODS=['endpoint_motion','path_motion']
LABELS=['终点信息基准','沿途信息']


def mean(values):
    return float(np.mean(values)) if values else None


def stats(rows):
    return dict(n=len(rows),physical=sum(r['physical_success'] for r in rows),
        task=sum(r['task_success'] for r in rows),strict_clean=sum(r['strict_clean'] for r in rows),
        mean_total_s=mean([r['total_task_s'] for r in rows]),
        mean_success_s=mean([r['total_task_s'] for r in rows if r['strict_clean']]),
        mean_frames=mean([r['vgn_calls'] for r in rows]),
        mean_decisions=mean([len(r['path_decisions']) for r in rows]),
        mean_validation_s=mean([r['validation_wall_s'] for r in rows]),
        mean_view_planning_s=mean([r['view_planning_s'] for r in rows]),
        mean_extra_scoring_s=mean([r['extra_scoring_s'] for r in rows]),
        mean_observation_execution_s=mean([sum(d.get('execution',{}).get('wall_s',0.)
            for d in r['path_decisions']) for r in rows]),
        choice_changes=sum(r['path_choice_changes'] for r in rows),
        decisions=sum(len(r['path_decisions']) for r in rows),
        strict_success_by_s={str(t):sum(r['strict_clean'] and r['total_task_s']<=t for r in rows)
                             for t in (20,30,45,60,90,180)},
        failure_reasons=dict(Counter(r['failure_stage'] for r in rows if not r['task_success'])),
        observation_contact_trials=sum(r['observation_contact'] for r in rows),
        any_unexpected_contact_trials=sum(r['unexpected_contact'] for r in rows))


def main():
    parser=argparse.ArgumentParser();parser.add_argument('run',type=Path)
    out=parser.parse_args().run.resolve()
    subprocess.run([sys.executable,str(ROOT/'runtime/feedback/analyze.py'),str(out)],
                   check=True,stdout=subprocess.DEVNULL)
    dest=out/'analysis';rows=json.loads((dest/'records.json').read_text())
    for r in rows:
        audit=r['phase_contact_audit']
        sensing=audit['observation_finger_target_contact_steps'] or any(v for k,v in audit['contacts_by_phase'].items()
            if k in ('observation','view_planning','observation_motion'))
        r['strict_clean']=bool(r['clean_task_success'] and not sensing)
        r['observation_contact']=bool(sensing)
        r['unexpected_contact']=bool(sensing or any(r['contacts'].values()))
        r['extra_scoring_s']=sum(d['path_information'].get('additional_scoring_s',0.) for d in r['path_decisions'])
        r['path_choice_changes']=sum(d['path_information'].get('choice_changed',False) for d in r['path_decisions'])
        r['view_planning_s']=sum(p['planning_s'] for d in r['path_decisions'] for p in d['paths'])
        last=r['validation_trace'][-1] if r['validation_trace'] else None
        r['failure_stage']='none' if r['task_success'] else ('wrong_direction' if r['physical_success'] else
            ('execution' if r['official'].get('grasp_time') else (last['result'] if last else r['stop_reason'])))
        for d in r['path_decisions']:
            info=d['path_information'];chosen=d['chosen']
            if chosen is not None:
                assert d['paths'][chosen]['feasible'] and d['paths'][chosen].get('checked',True)
            if info['mode']=='path':assert chosen==info['path_choice']
        assert r['vgn_calls']==len(r['observation_trace'])==len(r['pool_trace'])
    summary={m:stats([r for r in rows if r['method']==m]) for m in METHODS}
    strata={dim:{v:{m:stats([r for r in rows if r[dim]==v and r['method']==m]) for m in METHODS}
                 for v in sorted({r[dim] for r in rows})} for dim in ('task','band','family')}
    key=lambda r:(r['scene_id'],r['task'],r['repeat'])
    left={key(r):r for r in rows if r['method']==METHODS[0]}
    right={key(r):r for r in rows if r['method']==METHODS[1]}
    assert left.keys()==right.keys()
    pairs=[]
    for k,a in left.items():
        b=right[k]
        pairs.append(dict(scene=k[0],task=k[1],repeat=k[2],trials=[a['global_trial'],b['global_trial']],
            strict_clean=[a['strict_clean'],b['strict_clean']],task_success=[a['task_success'],b['task_success']],
            total_s=[a['total_task_s'],b['total_task_s']],frames=[a['vgn_calls'],b['vgn_calls']],
            decisions=[len(a['path_decisions']),len(b['path_decisions'])],
            delta_s=b['total_task_s']-a['total_task_s'],path_choice_changes=b['path_choice_changes'],
            additional_scoring_s=b['extra_scoring_s']))
    both=[p for p in pairs if all(p['strict_clean'])]
    paired=dict(n=len(pairs),both_clean=len(both),
        only_endpoint_clean=sum(p['strict_clean']==[True,False] for p in pairs),
        only_path_clean=sum(p['strict_clean']==[False,True] for p in pairs),
        both_failed_clean=sum(not any(p['strict_clean']) for p in pairs),
        jointly_clean_mean_delta_s=mean([p['delta_s'] for p in both]),
        jointly_clean_median_delta_s=float(np.median([p['delta_s'] for p in both])) if both else None,
        jointly_clean_mean_frames_delta=mean([p['frames'][1]-p['frames'][0] for p in both]))
    for name,data in [('records',rows),('path_summary',summary),('path_strata',strata),('path_pairs',pairs),('path_paired_summary',paired)]:
        (dest/(name+'.json')).write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n')
    plan=json.loads((out/'experiment_plan.json').read_text())
    smoke=plan['split']=='smoke'
    lines=['# 沿途信息评分：'+('接口检查（不用于判断性能）' if smoke else '完整配对实验记录'),'',
        '结果自动从全部试验和物理接触记录计算。时间差为“沿途 − 终点”，负数表示沿途更快。',
        '这两组都是开发系统；原论文完整系统不是本次消融的一行。成功率不能与无任务约束的原版直接归因比较。','',
        '## 怎么比较','',
        f"共 {len(rows)} 次，{len(pairs)} 个场景／任务／重复配对。两组共享 VGN、地图、任务约束、相机候选、规划器、完整动作检查、停止规则和 0.25 运动时间代价；唯一实验因素是终点或沿途信息评分。",
        '总时间是搜索加抓取墙钟时间，不含重置；新增评分计算包含在内。观察阶段在线融合 RGB-D 和运行 VGN。80 帧是最大上限，不是强制先看满。',
        '严格成功要求完成任务且无机械臂碰支撑/非目标、非手指碰目标、观察时手指碰目标。任务方向按真实双指接触时的姿态评估。','',
        '## 总体结果','',
        '| 方法 | 次数 | 抓起 | 任务成功 | 严格成功 | 所有尝试均时 s | 严格成功均时 s | 平均帧数 | 平均决策数 |',
        '|---|---:|---:|---:|---:|---:|---:|---:|---:|']
    for m,label in zip(METHODS,LABELS):
        s=summary[m];success='—' if s['mean_success_s'] is None else f"{s['mean_success_s']:.2f}"
        lines.append(f"| {label} | {s['n']} | {s['physical']} | {s['task']} | {s['strict_clean']} | {s['mean_total_s']:.2f} | {success} | {s['mean_frames']:.2f} | {s['mean_decisions']:.2f} |")
    lines+=['','所有尝试均时包含快速失败，不能单独称为提速。成功子集可能不同，所以另报告双方都成功的配对时间。','',
        '```json',json.dumps(paired,ensure_ascii=False,indent=2),'```','',
        '| 严格成功的时间上限 | 终点基准 | 沿途信息 |','|---|---:|---:|']
    for t in ('20','30','45','60','90','180'):
        lines.append(f"| {t} s | {summary[METHODS[0]]['strict_success_by_s'][t]} | {summary[METHODS[1]]['strict_success_by_s'][t]} |")
    lines+=['','## 时间花在哪里','',
        '| 平均每次尝试，秒 | 终点基准 | 沿途信息 |','|---|---:|---:|']
    for label,k in [('相机路径规划','mean_view_planning_s'),('新增沿途评分','mean_extra_scoring_s'),
                    ('相机运动及同期感知','mean_observation_execution_s'),('完整抓取验证','mean_validation_s')]:
        lines.append(f"| {label} | {summary[METHODS[0]][k]:.3f} | {summary[METHODS[1]][k]:.3f} |")
    s=summary[METHODS[1]]
    lines+=['',f"沿途评分在 {s['decisions']} 次决策中改变了 {s['choice_changes']} 次选择。这个计数是在相同地图和相同规划路径上重新计算终点评分得到的；它证明决策确实变化，不独自证明最终成功差异的原因。",'',
        '## 按任务和遮挡分层','',
        '| 条件 | 方法 | 次数 | 严格成功 | 所有尝试均时 s |','|---|---|---:|---:|---:|']
    for dim in ('task','band'):
        for value,data in strata[dim].items():
            for m,label in zip(METHODS,LABELS):
                s=data[m];lines.append(f"| {dim}={value} | {label} | {s['n']} | {s['strict_clean']} | {s['mean_total_s']:.2f} |")
    lines+=['','## 每一对的结果','',
        '| 试验编号：终点/沿途 | 场景 | 任务 | 严格成功 | 总时间 s | 帧数 | 沿途改变选择次数 |',
        '|---|---|---|---|---|---|---:|']
    for p in pairs:
        lines.append(f"| {p['trials']} | {p['scene']} | {p['task']} | {p['strict_clean']} | {[round(t,2) for t in p['total_s']]} | {p['frames']} | {p['path_choice_changes']} |")
    lines+=['','## 所有失败及接触','',
        '| 编号 | 方法 | 场景/任务 | 停止原因 | 最后失败阶段 | 非预期接触 |',
        '|---:|---|---|---|---|---|']
    for r in rows:
        if not r['strict_clean']:
            lines.append(f"| {r['global_trial']} | {r['method']} | {r['scene_id']}/{r['task']} | {r['stop_reason']} | {r['failure_stage']} | {r['unexpected_contact']} |")
    lines+=['','## 解释范围','',
        '这是开发场景上的初筛；原始 4 个物体各有一个布局，任务和遮挡变体有关联。随机规划与连续观测时序会波动；本批不足以证明统计显著或泛化。视频是事后挑出的说明案例，整体结论以全量记录为准。',
        '本轮没有改变相机动作停止规则；完整路径收益可能在提前中止时没有全部实现。新增评分更高不保证抓取验证所缺信息一定增加。',
        '原始实验配置在 `experiment_plan.json`，代码版本/哈希在 `protocol.json`；数据在 `trial_records.json`、`physics_trial_*.jsonl`、`observations_*.npz`。没有另存一份开发源码。']
    (dest/'path_report.md').write_text('\n'.join(lines)+'\n')
    print(json.dumps(dict(summary=summary,paired=paired),ensure_ascii=False,indent=2))


if __name__=='__main__':main()
