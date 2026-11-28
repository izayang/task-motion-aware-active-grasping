"""Paired confirmatory report; all values use independent strict outcomes."""
from collections import Counter,defaultdict
import json
from pathlib import Path
import numpy as np
from register import ROOT,RAW,HERE,read,save,sha

ARMS=('lazy_g4','random_nbv')
METRICS=('task','clean','task_s','observation_cm','order_s','candidate_planning_s','planning_phase_s','observation_execution_s','grasp_execution_s','moving_observation_sim_s','moving_grasp_sim_s','moveit_calls','moves','frames','drop','peak_N','max_displacement_mm')
def means(rs):
    if not rs:return {'n':0}
    return dict(n=len(rs),**{k:float(np.mean([r[k] for r in rs])) for k in METRICS})
def extract(run,x,a):
    moves=Counter();drops=set();last=None;h=x['known_table_prior']['height_m']
    with (run/a['physics_file']).open() as f:
        for line in f:
            frame=json.loads(line);q=frame['joints'][:7];phase=frame['phase']
            if phase not in ('initialization','finished'):
                drops.update(j for j,(pos,_) in enumerate(frame['objects'][1:]) if pos[2]<h-.10)
                if last is not None and sum((u-v)**2 for u,v in zip(q,last))>1e-8:
                    moves[phase]+=1
            last=q
    phases=Counter();events=x['phase_events']
    for e,b in zip(events,events[1:]):phases[e['phase']]+=b['epoch_s']-e['epoch_s']
    ds=x['path_decisions']
    return dict(case=x['case_id'],source=x['source_case_id'],seed=x['backend_seed'],direction=x['task'],arm=a['arm'],
        part=x['part_task'],object=x['object_id'],pair=x['pair_number'],physical_sha256=a['physics_sha256'],
        task=int(a['task_success']),clean=int(a['clean_task_success']),task_s=a['task_s'],observation_cm=a['observation_m']*100,
        order_s=sum(d['view_objective']['order_wall_s'] for d in ds),candidate_planning_s=sum(d['view_objective']['plan_wall_s'] for d in ds),
        planning_phase_s=phases['view_planning'],observation_execution_s=sum(d.get('execution',{}).get('wall_s',0) for d in ds),
        grasp_execution_s=phases['grasp_execution'],moving_observation_sim_s=moves['observation_motion']/60,
        moving_grasp_sim_s=moves['grasp_execution']/60,moveit_calls=sum(bool(p.get('ik_solved')) for d in ds for p in d['paths']),
        moves=sum('execution' in d for d in ds),frames=a['view_frames'],drop=int(bool(drops)),peak_N=max(a['peak_normal_force_N'].values(),default=0.),
        max_displacement_mm=1000*max(a['max_screen_translation_m'],default=0.))
def bootstrap(ds,clusters):
    _,idx=np.unique(clusters,return_inverse=True);n=max(idx)+1
    totals=np.zeros((n,ds.shape[1]));np.add.at(totals,idx,ds)
    sizes=np.bincount(idx);rng=np.random.default_rng(271202);draws=[]
    for _ in range(80):
        w=rng.multinomial(n,np.full(n,1/n),size=500)
        draws.append((w@totals)/(w@sizes)[:,None])
    return np.quantile(np.vstack(draws),[.025,.975],axis=0).T.tolist()
def describe(pairs):
    n=len(pairs)
    if not n:return {'n':0}
    a,b=zip(*pairs)
    diffs=np.array([[u[k]-v[k] for k in METRICS] for u,v in pairs])
    layout=bootstrap(diffs,[v['case'] for v in a]); source=bootstrap(diffs,[v['source'] for v in a])
    transitions={m:{label:sum((u[m],v[m])==t for u,v in pairs) for label,t in [('both',(1,1)),('neither',(0,0)),('lazy_only',(1,0)),('random_only',(0,1))]} for m in ['task','clean']}
    return dict(n=n,sources=len({v['source'] for v in a}),arms={arm:means(rs) for arm,rs in zip(ARMS,(a,b))},transitions=transitions,
        paired={k:dict(delta=float(diffs[:,j].mean()),layout_ci95=layout[j],source_ci95=source[j]) for j,k in enumerate(METRICS)})
def main():
    rows=[]
    for st in read(HERE/'registration.json')['stages']:
        ck=read(RAW/st['name']/'checkpoint.json');assert ck['kept']==st['n']
        for part in ck['parts']:
            if not part['n']:continue
            run=RAW/part['directory'];a=read(run/part['audit'])
            if isinstance(a,dict):a=a['rows']
            for x,r in zip(read(run/'trial_records.json')[:part['n']],a):rows.append(extract(run,x,r))
    assert len(rows)==len({(r['case'],r['arm']) for r in rows})==400
    grouped=defaultdict(dict)
    for r in rows:grouped[r['pair']][r['arm']]=r
    pairs=[[d[k] for k in ARMS] for _,d in sorted(grouped.items())];assert len(pairs)==200
    assert sum(a['direction']!='unconstrained' for a,b in pairs)==53
    groups={'all':pairs,'direction_constrained':[(a,b) for a,b in pairs if a['direction']!='unconstrained'],
        'both_success':[(a,b) for a,b in pairs if a['task'] and b['task']]}
    data={k:describe(v) for k,v in groups.items()}
    data['by_result']={k:{name:means([r for r in rows if r['arm']==k and r['task']==v]) for name,v in [('success',1),('failure',0)]} for k in ARMS}
    data['safety']={k:{m:{'median':float(np.median(v)),'p90':float(np.quantile(v,.9))} for m in ['peak_N','max_displacement_mm'] for v in [[r[m] for r in rows if r['arm']==k]]} for k in ARMS}
    save(HERE/'trials.json',rows);save(HERE/'result.json',data)
    lines=['# 200 个新增布局的同批对照','两组均以 200 次尝试为分母。差值按 Lazy-G4 减 Random-NBV 计算。','| 指标 | Lazy-G4 | Random-NBV | 差值 | 布局配对 95% 区间 | 来源整组 95% 区间 |','|---|---:|---:|---:|---:|---:|']
    for title,k,scale in [('指定任务成功（%）','task',100),('干净成功（%）','clean',100),('总耗时（秒）','task_s',1),('观察路程（厘米）','observation_cm',1),('选点排序（秒）','order_s',1),('候选规划（秒）','candidate_planning_s',1),('观察轨迹执行（秒）','observation_execution_s',1),('抓取执行阶段（秒）','grasp_execution_s',1),('观察移动（运动帧折合仿真秒）','moving_observation_sim_s',1),('抓取移动（运动帧折合仿真秒）','moving_grasp_sim_s',1),('每例选点 MoveIt 调用','moveit_calls',1),('平均换位请求','moves',1),('平均观测帧数','frames',1),('掉桌下代理（%）','drop',100)]:
        d=data['all']['paired'][k];u,v=(data['all']['arms'][arm][k]*scale for arm in ARMS)
        def ci(key):return ' 至 '.join(f'{val*scale:+.2f}' for val in d[key])
        lines.append(f"| {title} | {u:.2f} | {v:.2f} | {d['delta']*scale:+.2f} | {ci('layout_ci95')} | {ci('source_ci95')} |")
    for name,title in [('direction_constrained','方向受限'),('both_success','两组均成功')]:
        g=data[name];lines.extend(['',f"## {title}子集（{g['n']} 对）",''])
        for arm,r in g.get('arms',{}).items():lines.append(f"- {arm} 指定任务成功 {round(r['task']*r['n'])}/{r['n']}，平均耗时 {r['task_s']:.2f} 秒，观察路程 {r['observation_cm']:.1f} 厘米。")
    lines+=['','## 各方法成功例与失败例','']
    for arm,d in data['by_result'].items():
        for k,r in d.items():lines.append(f"- {arm} {k} 共 {r['n']} 次，平均总耗时 {r.get('task_s',float('nan')):.2f} 秒。")
    lines+=['','排序与候选规划为互斥的代码段。抓取执行墙钟阶段包含控制和等待。运动帧用 60 Hz 物理日志折算为仿真秒。共同成功子集和分结局均值属于描述性指标。','']
    (HERE/'report.md').write_text('\n'.join(lines))
if __name__=='__main__':
    main()
    from plot import draw
    draw(read(HERE/'result.json')['all'], HERE/'comparison.png')
