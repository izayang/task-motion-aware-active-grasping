"""Offline paired analysis; run only after every registered simulation ends.

No writes to controller, assets, or raw simulation records. Physical pickup is
the primary outcome; the unchanged online region constraint is not a new
offline certification of the final physical contact location.
"""
from pathlib import Path
from collections import Counter
import hashlib, html, importlib.util, json, math
import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'outputs/coupled_all_ablations_20261125/results'

def read(p): return json.loads(p.read_text())
def write(p, v): p.write_text(json.dumps(v, ensure_ascii=False, indent=2, allow_nan=False)+'\n')
def sha(p): return hashlib.sha256(p.read_bytes()).hexdigest()
def module(name, file):
    spec = importlib.util.spec_from_file_location(name, ROOT/'outputs'/file)
    m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m); return m

B = module('obstacle_audit', 'analyze_obstacle_ablation_20261124.py')
M = module('coverage_audit', 'view_mechanism_metrics_20261124.py')
NAMES = dict(fixed='固定初始视角', geometry='几何 NBV', region='任务区域 NBV',
    focused_uncoupled='开发对照：接触证据评分，关闭新耦合', full='开发版＋新耦合（完整方法）',
    no_motion='关闭观察／后续动作的运动代价评分', no_observation_guard='关闭新增观察避障保护',
    no_sweep_cost='关闭候选接近干涉软评分', neither_obstacle_component='同时关闭上述两项障碍模块')
VIEWS = ['fixed','geometry','region','focused_uncoupled','full']
MOTIONS = ['no_motion','full']
OBSTACLES = ['neither_obstacle_component','no_observation_guard','no_sweep_cost','full']

def stats(v): return B.stats(v)
def fmt(v, digits=2): return '—' if v is None else f'{v:.{digits}f}'
def table(headers, rows):
    return '<table><tr>'+''.join('<th>'+html.escape(str(x))+'</th>' for x in headers)+'</tr>'+''.join(
        '<tr>'+''.join('<td>'+html.escape(str(x))+'</td>' for x in row)+'</tr>' for row in rows)+'</table>'

def failure_reason(r):
    reason=r['official']['result']; audit=r['audit']
    if r['physical_success']: return None
    if reason=='failed':
        if audit['max_lift_m']>=.02: return 'lifted_then_not_held'
        if audit.get('first_bilateral_contact_angle_deg') is None: return 'no_recorded_bilateral_hold'
        return 'contact_without_sustained_lift'
    if reason=='succeeded': return 'reported_success_without_target_pickup'
    if reason=='planning_budget_exhausted' and r['validation_trace']:
        v=r['validation_trace'][-1]
        if v.get('wall_s',0)<v.get('budget_s',0):
            checks=v.get('candidates',[])
            if checks and len({c['result'] for c in checks})==1: return checks[0]['result']
            return 'no_ready_action_from_checked_candidates'
    return reason

def coverage(folder,r,samples):
    """Area-weighted visible target-part surface, evaluated from actual depth.

    The complete mesh serves only the offline denominator. Each target pose is
    aligned to recorded physics so moving the object cannot manufacture coverage.
    """
    with np.load(folder/f"observations_{r['global_trial']:02d}.npz") as obs:
        depths,labels,poses,epochs,intr=(obs[x] for x in ['depths','labels','poses','epochs','intrinsic'])
    events=r['executor'].get('execution_events',[]); timeline=[]; previous=None; distance=0.; states=[]
    for line in (folder/f"physics_trial_{r['global_trial']:02d}.jsonl").open():
        f=json.loads(line); target=f['objects'][f['object_uids'].index(f['target_uid'])]
        states.append((f['epoch_s'],target))
        if B.stage_of(f,events)!='observation': previous=None; continue
        xyz=np.asarray(f['camera_link_xyz'])
        if previous is not None: distance+=float(np.linalg.norm(xyz-previous))
        previous=xyz; timeline.append((f['epoch_s'],distance))
    state_times=np.array([x[0] for x in states]); seen=np.zeros(np.isin(samples.labels,r['allowed_parts']).sum(),bool)
    assert len(seen)>0 and len(depths)==r['official']['view_count']
    covers=[]; alignment=[]
    for d,l,p,t in zip(depths,labels,poses,epochs):
        i=np.searchsorted(state_times,t); choices=[j for j in [i-1,i] if 0<=j<len(states)]
        j=min(choices,key=lambda j:abs(state_times[j]-t)); alignment.append(abs(float(state_times[j]-t)))
        seen |= samples.visible(r['allowed_parts'],states[j][1],p,d,l,intr)
        covers.append(float(seen.mean()))
    tl=np.asarray(timeline); indices=np.clip(np.searchsorted(tl[:,0],epochs,side='right')-1,0,len(tl)-1)
    distances=tl[indices,1]; distances-=distances[0]
    curve=dict(camera_m=distances.tolist(),coverage=covers)
    def at(b): return covers[int(np.clip(np.searchsorted(distances,b,side='right')-1,0,len(covers)-1))]
    return dict(initial_coverage=covers[0],final_coverage=covers[-1],coverage_gain=covers[-1]-covers[0],
        coverage_curve=curve,coverage_at_m={str(b):at(b) for b in [.25,.5,.75,1.]},
        maximum_depth_pose_alignment_s=max(alignment))

def summarize(rows):
    s=B.summary(rows); good=[r for r in rows if r['physical_success']]
    s['guard_invocations']={k:sum(r[k] for r in rows) for k in ['guard_route_checks','guard_route_rejections','guard_online_checks','guard_online_rejections']}
    for name,field in [('successful_observation_m','observation_camera_m'),('successful_observation_joint_rad','observation_joint_rad'),
                       ('successful_total_joint_rad','total_joint_rad'),('successful_execution_joint_rad','execution_joint_rad')]:
        s[name]=stats([r[field] for r in good])
    s['failures']=dict(Counter(r['failure_reason'] for r in rows if not r['physical_success']))
    s['accepted_actions']=sum(r['accepted'] for r in rows)
    s['successful_one_view_command']=sum(r['physical_success'] and r['view_commands']<=1 for r in rows)
    s['success_within_observation_m']={str(b):sum(r['physical_success'] and r['observation_camera_m']<=b for r in rows) for b in [.5,.75,1.]}
    s['success_within_time_s']={str(b):sum(r['physical_success'] and r['total_time_s']<=b for r in rows) for b in [20,30,40]}
    s['first_accepted_search_time_s']=stats([r['search_time_s'] for r in rows if r['accepted']])
    s['accepted_within_observation_m']={str(b):sum(r['accepted'] and r['observation_camera_m']<=b for r in rows) for b in [.5,.75,1.]}
    s['subgroups']={}
    for field in ['object_id','part_label','band','obstacle_count']:
        s['subgroups'][field]={}
        for v in sorted({r[field] for r in rows},key=str):
            subset=[r for r in rows if r[field]==v]
            s['subgroups'][field][str(v)]=dict(n=len(subset),pickups=sum(r['physical_success'] for r in subset),
                successful_time_s=stats([r['total_time_s'] for r in subset if r['physical_success']]),
                failures=dict(Counter(r['failure_reason'] for r in subset if not r['physical_success'])))
    if 'coverage_gain' in rows[0]:
        s['coverage']={k:stats([r[k] for r in rows]) for k in ['initial_coverage','final_coverage','coverage_gain']}
        s['coverage_at_m']={str(b):stats([r['coverage_at_m'][str(b)] for r in rows]) for b in [.25,.5,.75,1.]}
        s['pooled_new_coverage_per_m']=(sum(r['coverage_gain'] for r in rows)/sum(r['observation_camera_m'] for r in rows)) if rows[0]['method']!='fixed' else None
    return s

def paired(first,second):
    assert [r['case_id'] for r in first]==[r['case_id'] for r in second]
    out=B.paired(first,second); rng=np.random.default_rng(20261125)
    common=[(x,y) for x,y in zip(first,second) if x['physical_success'] and y['physical_success']]
    out['difference_direction']='first minus second'
    out['first_only_case_ids']=[x['case_id'] for x,y in zip(first,second) if x['physical_success'] and not y['physical_success']]
    out['second_only_case_ids']=[x['case_id'] for x,y in zip(first,second) if y['physical_success'] and not x['physical_success']]
    for field in ['total_time_s','observation_camera_m','observation_joint_rad','total_joint_rad','execution_joint_rad']:
        diff=np.array([x[field]-y[field] for x,y in common]); values=stats(diff)
        values['paired_bootstrap95']=np.quantile(diff[rng.integers(0,len(diff),(5000,len(diff)))].mean(axis=1),[.025,.975]).tolist() if len(diff) else None
        out['common_success_'+field+'_difference']=values
    n=out['first_only_success']+out['second_only_success']; k=min(out['first_only_success'],out['second_only_success'])
    out['mcnemar_exact_two_sided_p']=min(1.,2*sum(math.comb(n,i) for i in range(k+1))/2**n) if n else 1.
    return out

def validate(raw,folders):
    reference=raw['full']; base=read(folders['full']/'experiment_plan.json')['trials']; checks={}
    allowed={
      'fixed':{'method','information','coupled_observation_action','observation_strategy'},
      'geometry':{'method','information','coupled_observation_action'},'region':{'method','information','coupled_observation_action'},
      'focused_uncoupled':{'method','coupled_observation_action'},'full':set(),
      'no_motion':{'method','motion_objective'},'no_observation_guard':{'method','camera_safety'},
      'no_sweep_cost':{'method','observed_sweep_weight'},'neither_obstacle_component':{'method','camera_safety','observed_sweep_weight'}}
    for name,records in raw.items():
        folder=folders[name]; protocol=read(folder/'protocol.json')
        mismatches=[n for n,h in protocol['source_sha256'].items() if sha(ROOT/n)!=h]; assert not mismatches,(name,mismatches)
        plan=read(folder/'experiment_plan.json')['trials']
        differences=sorted({k for a,b in zip(plan,base) for k in set(a)|set(b) if a.get(k)!=b.get(k)})
        assert set(differences)<=allowed[name],(name,differences)
        pos=angle=q=0.
        for a,b in zip(records,reference):
            for field in ['case_id','config','backend_seed','allowed_parts','band','obstacle_count']:
                assert a[field]==b[field],(name,field)
            for item in [a,b]:
                assert item['audit']['object_count']==item['obstacle_count']+1, (name,item['case_id'],'unexpected object count')
                assert len(item['audit']['initial_objects'])==item['obstacle_count']+1
            assert len(a['audit']['initial_q'])==len(b['audit']['initial_q'])==7
            q=max(q,float(np.max(abs(np.asarray(a['audit']['initial_q'])-b['audit']['initial_q']))))
            for x,y in zip(a['audit']['initial_objects'],b['audit']['initial_objects']):
                assert x['name']==y['name']
                pos=max(pos,float(np.linalg.norm(np.asarray(x['pose'][0])-y['pose'][0])))
                angle=max(angle,float(np.degrees((Rotation.from_quat(x['pose'][1])*Rotation.from_quat(y['pose'][1]).inv()).magnitude())))
        checks[name]=dict(source_unchanged=True,expected_object_count_all_trials=True,changed_fields=differences,initial_position_max_m=pos,initial_rotation_max_deg=angle,initial_q_max_rad=q,records_sha256=sha(folder/'trial_records.json'))
    assert all(not r['path_decisions'] for r in raw['fixed'])
    return checks

def factor(rows):
    """Two components: guard G and candidate interference S. Full=G1S1."""
    cells=['full','no_observation_guard','no_sweep_cost','neither_obstacle_component']
    definitions=dict(guard_effect=[.5,-.5,.5,-.5],sweep_effect=[.5,.5,-.5,-.5],interaction=[1,-1,-1,1])
    metrics=dict(pickup=lambda r:float(r['physical_success']),observation_contact=lambda r:float('observation' in r['stage_contacts']),
        pregrasp_contact=lambda r:float('pregrasp' in r['stage_contacts']),observation_camera_m=lambda r:r['observation_camera_m'])
    rng=np.random.default_rng(2026112509);idx=rng.integers(0,50,(5000,50)); out={}
    for name,fn in metrics.items():
        data=np.array([[fn(r) for r in rows[c]] for c in cells]);out[name]={}
        for effect,weights in definitions.items():
            diff=np.asarray(weights)@data
            out[name][effect]=dict(mean=float(diff.mean()),paired_bootstrap95=np.quantile(diff[idx].mean(axis=1),[.025,.975]).tolist())
    return out

def bottle_timelines(folder, records):
    """All failed bottle-body trials of the full method, not selected successes.

    Event order is descriptive. In particular, a robot-occluder contact followed
    by target movement does not alone establish which contact caused the motion.
    """
    result=[]
    for r in records:
        if r['physical_success'] or r['object_id']!='006_mustard_bottle' or r['part_task_name']!='仅瓶身':continue
        events=r['executor'].get('execution_events',[]);start=r['phase_events'][0]['epoch_s']
        close=next((e['epoch_s'] for e in events if e['stage']=='closure_start'),float('inf'))
        first={};peak={};target0=None
        for line in (folder/f"physics_trial_{r['global_trial']:02d}.jsonl").open():
            f=json.loads(line)
            if f['phase'] not in B.SEARCH|{'grasp_execution'} or f['epoch_s']>=close:continue
            target=f['target_uid'];robot=f['robot_uid'];blocks=set(f['object_uids'])-{target}
            pos=np.asarray(f['objects'][f['object_uids'].index(target)][0])
            if target0 is None:target0=pos
            if np.linalg.norm(pos-target0)>.005 and 'target_move_over_5mm' not in first:
                first['target_move_over_5mm']=dict(time_s=f['epoch_s']-start,phase=f['phase'])
            for c in f['contacts']:
                ids={c['body_a'],c['body_b']};kind=None
                if ids=={target,robot}:kind='robot_target'
                elif robot in ids and ids&blocks:kind='robot_occluder'
                elif target in ids and ids&blocks:kind='target_occluder'
                if kind:
                    if kind not in first:first[kind]=dict(time_s=f['epoch_s']-start,phase=f['phase'],
                        robot_link=c['link_a'] if c['body_a']==robot else c['link_b'] if c['body_b']==robot else None)
                    peak[kind]=max(peak.get(kind,0),c['normal_force_n'])
        result.append(dict(case_id=r['case_id'],task=r['object_name']+'/'+r['part_task_name'],result=r['official']['result'],
            first_recorded_events_before_closure=first,peak_normal_force_before_closure_n=peak,
            executor_events=[dict(stage=e['stage'],time_s=e['epoch_s']-start) for e in events]))
    return result

def main():
    assert read(OUT.parent/'status.json')['status']=='complete', 'Do not compete with timed runs'
    OUT.mkdir(exist_ok=True)
    vd=read(ROOT/'outputs/coupled_strategy_comparison_20261125/design.json')
    md=read(ROOT/'outputs/coupled_motion_comparison_20261125/design.json')
    folders={k:Path(v) for k,v in {**vd['reuse'],**vd['new_groups'],**md['new_groups']}.items()}
    raw={k:read(p/'trial_records.json') for k,p in folders.items()}
    assert all(len(r)==50 for r in raw.values())
    checks=validate(raw,folders);write(OUT/'validation.json',checks)
    rows={}; summaries={};samples={}
    for name,records in raw.items():
        folder=folders[name];cache=OUT/(name+'_cases.json')
        if cache.exists(): rows[name]=read(cache)
        else:
            rows[name]=[]
            for r in records:
                row=B.case(folder,r)
                row.update(method=name,part_label=r['object_name']+'/'+r['part_task_name'],failure_reason=failure_reason(r),
                    accepted=any(v.get('result') in ['ready','selected_for_author_execution'] for v in r['validation_trace']))
                row['observation_camera_m']=row['stage_motion'].get('observation',{}).get('camera_m',0.)
                row['observation_joint_rad']=row['stage_motion'].get('observation',{}).get('joint_l2_rad',0.)
                row['total_joint_rad']=sum(s['joint_l2_rad'] for s in row['stage_motion'].values())
                row['execution_joint_rad']=row['total_joint_rad']-row['observation_joint_rad']
                if name in VIEWS:
                    if r['object_id'] not in samples:samples[r['object_id']]=M.SurfaceSamples(r['object_id'])
                    row.update(coverage(folder,r,samples[r['object_id']]))
                rows[name].append(row)
                print(name,r['case_id'],flush=True)
            write(cache,rows[name])
        summaries[name]=summarize(rows[name]);write(OUT/'summary.json',summaries)
    comparisons={f'full_vs_{name}':paired(rows['full'],rs) for name,rs in rows.items() if name!='full'}
    factorial=factor(rows);write(OUT/'paired.json',comparisons);write(OUT/'obstacle_factorial.json',factorial)
    write(OUT/'bottle_failure_timelines.json',bottle_timelines(folders['full'],raw['full']))
    write(OUT/'execution_map_audit.json',{name:dict(
        grasp_map_policies=dict(Counter(str(r['executor'].get('grasp_map_policy')) for r in records)),
        clears_world_after_pregrasp_plan=dict(Counter(str(r['executor'].get('clears_world_after_pregrasp_plan')) for r in records)))
        for name,records in raw.items()})
    write(OUT/'definitions.json',dict(success='Physical pickup. Unchanged online part checks; no new offline physical contact certification.',
        time='Search plus grasp wall time, successful trials only. Paired common-success differences reported separately.',
        joint='Sum of L2 norms of consecutive seven-joint differences, radians; not energy.',
        coverage='Offline deterministic 20,000 area-weighted samples of annotated visual surface; measured labels+depth+front-facing test, 2 mm visibility tolerance. Complete mesh never fed to online policy. Repeated stationary-view frames and small servo drift can add sampled coverage; this increment is not an active-view benefit by itself.',
        cost_curves='Post-hoc cumulative completed successes / all 50 attempts, no forced distance or time budget. Stopped coverage held constant, no invented new data.',
        contacts='Cases with robot-occluder physical contact force above recorder threshold 0.01 N; per-stage all-case and reached-stage rates. Contact alone is not failure.',
        motion_ablation='Only observation/prefix+continuation motion objective weight 0.25 -> 0. Candidate/executor duration choices remain shared.',
        obstacle_ablation='Added camera surface/path guard and candidate hand-sweep soft penalty only; shared basic planner and coupling interference proxy remain.',
        limitations='One stochastic batch per method on 50 fixed development scenes. Full and uncoupled references reused from immediately preceding runs. Sequential group order can include time drift; CIs reflect scene resampling, not repeated-run uncertainty. Exploratory secondary metrics, no multiplicity-adjusted claim. Shared grasp_map_policy=empty_diagnostic and cleared Cartesian scene mean the common action checks do not certify obstacle-free grasp execution.'))
    report(rows,summaries,comparisons,checks,factorial)
    write(OUT/'provenance.json',dict(analysis_sha256=sha(Path(__file__)),raw_record_sha256={k:sha(p/'trial_records.json') for k,p in folders.items()},evaluator_sha256={n:sha(ROOT/'outputs'/n) for n in ['analyze_obstacle_ablation_20261124.py','view_mechanism_metrics_20261124.py']}))
    print(json.dumps({k:dict(success=s['pickups'],seconds=s['successful_time_s']['mean'],observation_m=s['successful_observation_m']['mean']) for k,s in summaries.items()},ensure_ascii=False,indent=2))

def report(rows,summaries,comparisons,checks,factorial):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.sans-serif':['Noto Sans CJK SC','DejaVu Sans'],'axes.unicode_minus':False})
    fig,axes=plt.subplots(1,3,figsize=(16,4.5),layout='constrained')
    for name in VIEWS:
        rs=rows[name]
        for ax,field,end in [(axes[0],'observation_camera_m',1.5),(axes[1],'total_time_s',50.)]:
            grid=np.linspace(0,end,251);y=[100*sum(r['physical_success'] and r[field]<=x for r in rs)/50 for x in grid]
            ax.step(grid,y,where='post',label=NAMES[name]);ax.set_ylim(0,100)
        grid=np.linspace(0,1.5,251);curves=[]
        for r in rs:
            c=r['coverage_curve'];i=np.clip(np.searchsorted(c['camera_m'],grid,side='right')-1,0,len(c['coverage'])-1)
            curves.append(np.asarray(c['coverage'])[i])
        axes[2].step(grid,100*np.mean(curves,axis=0),where='post',label=NAMES[name])
    axes[0].set(xlabel='实际观察路程阈值 / m',ylabel='已完成成功拾取 / 全部 50 次（%）')
    axes[1].set(xlabel='实际任务耗时阈值 / s',ylabel='已完成成功拾取 / 全部 50 次（%）')
    axes[2].set(xlabel='已用观察路程 / m',ylabel='平均指定部位表面覆盖率（%）',ylim=(0,60))
    for ax in axes: ax.grid(alpha=.2)
    axes[0].legend(fontsize=7)
    fig.savefig(OUT/'view_curves.png',dpi=160);plt.close(fig)
    def perf(keys):
        return table(['方法','抓起 / 50','成功任务平均 s','成功任务观察 m','成功任务全程关节 rad','≤0.75m 后成功 / 50','≤20s 成功 / 50'],
          [[NAMES[k],summaries[k]['pickups'],fmt(summaries[k]['successful_time_s']['mean']),fmt(summaries[k]['successful_observation_m']['mean'],3),fmt(summaries[k]['successful_total_joint_rad']['mean']),summaries[k]['success_within_observation_m']['0.75'],summaries[k]['success_within_time_s']['20']] for k in keys])
    body='<!doctype html><html lang="zh"><meta charset="utf-8"><title>开发版＋新耦合：两类消融</title><style>body{max-width:1300px;margin:30px auto;padding:0 24px;font:16px/1.65 sans-serif;color:#24374b}table{border-collapse:collapse;width:100%;margin:18px 0}td,th{border:1px solid #ccd6df;padding:7px;overflow-wrap:anywhere}pre{white-space:pre-wrap;font-size:13px}img{width:100%}details{margin:20px 0}</style><h1>当前开发版＋新耦合：视角、运动与障碍组件实验</h1>'
    body+='<p>同一批 50 个既有的 2–3 遮挡物场景，轻／中／重 16／17／17，2 个和 3 个障碍各 25 次，五类物体各 10 次。新增七组共 350 次，逐组串行；完整方法和关闭耦合的开发对照复用紧接此前完成的各 50 次。所有组使用相同抓取后端、部位标注、候选补充、停止规则、执行器和物理拾取判据。</p>'
    body+='<p><strong>版本身份：</strong>完整方法是计算加速＋旧视角证据复用＋新观察/抓取耦合，额外动作参考反馈关闭。开发对照只关闭新耦合。两者都不是未经修改的冻结版本，也不是原版 ActiveGrasp；之前约 21.5 秒的两个冻结版仍单独保留。</p>'
    body+='<p><strong>本轮结论：</strong>主动观察相比固定视角有明确的样本内收益。完整方法在几何、区域、开发对照三组之上的成功数分别多 6、4、2 次，但这些配对成功率差的区间均包含零。新增耦合相对开发对照，在共同成功场景多用约 0.54 秒、观察路程多约 2.45 cm，尚不能宣称实现了更快、更省运动的耦合。运动成本项的独立收益也较小。本轮不替换已有冻结基准。</p>'
    body+='<h2>1. 观察策略</h2>'+perf(VIEWS)
    body+='<p>固定初始视角继续接收新的 RGB-D 图像以满足共同的质量与稳定性判据，没有主动移动相机；它不是仅用一张图。几何、部位和完整方法是策略级对照：完整策略还包含配对路径排序与近最优参考抓法同分优先。开发对照另用于单独检验新耦合。</p><img src="view_curves.png"><p>前两条曲线是完整运行后的消耗分布，分母包含所有失败，没有另设强制距离／时间预算。表面覆盖使用实测深度做离线评价，不要求先重建完整物体；更多覆盖本身不保证抓取成功。</p>'
    body+=table(['方法','初始部位覆盖率','0.5m 内累计部位覆盖率','新增覆盖（百分点/m）','通过共同动作检查 / 50'],[[NAMES[k],fmt(100*summaries[k]['coverage']['initial_coverage']['mean'])+'%',fmt(100*summaries[k]['coverage_at_m']['0.5']['mean'])+'%',fmt(None if summaries[k]['pooled_new_coverage_per_m'] is None else 100*summaries[k]['pooled_new_coverage_per_m']),summaries[k]['accepted_actions']] for k in VIEWS])
    body+='<p>固定视角连续采集深度，实际还存在不到毫米量级的伺服漂移，累计采样覆盖也会增长；这部分不能单独当作主动换视角的收益。覆盖率是保存分辨率下的近似离线测量，不是成功概率。</p>'
    body+='<h2>2. 运动代价消融</h2>'+perf(MOTIONS)+'<p>仅把观察路径及配对后续动作的运动目标权重从 0.25 改为 0；可达性、碰撞检查、候选执行器中原有的运动选择保持一致。因此这不是“系统内完全不考虑运动”的实验。</p>'
    body+='<h2>3. 障碍组件消融</h2>'+perf(OBSTACLES)
    body+='<p>检验新增的观察表面地图／全臂路线保护，以及候选接近干涉软评分，形成 2×2 对照。共享的基础规划检查、耦合中的干涉代理、桌面评分保持不变。仿真物理碰撞一直开启。</p>'
    body+=table(['方法','观察接触 / 50','预抓取接触 / 50','接近接触 / 50','闭爪接触 / 50','抬升接触 / 50','观察目标位移 P90 mm','闭爪前目标位移 P90 mm'],[[NAMES[k]]+[summaries[k]['stage_contacts'][s]['contact_episodes'] for s in ['observation','pregrasp','approach','closure','retreat']]+[fmt(summaries[k]['disturbance']['observation_max_translation_mm']['p90']),fmt(summaries[k]['disturbance']['preclosure_max_translation_mm']['p90'])] for k in OBSTACLES])
    body+='<p>这些数值按“有接触的场景”计数，不能相加当作接触次数。任意接触不直接判失败；位移是执行诊断，接触与失败共现也不能单凭统计认定因果。summary.json 同时给出各阶段实际进入的场景数和条件接触率。</p>'
    body+='<p><strong>观察避障的证据限制：</strong>所有组均未记录到观察阶段的机器人—遮挡物接触。完整组的新增路径检查 72 次、在线剩余路径检查 940 次，均未触发硬拒绝；观察地图仍可能影响规划，但本批无法证明新增保护降低了观察碰撞率。关闭新增保护仍保留共享的基础规划逻辑，不能将本组称为完全关闭避障。</p>'
    body+=table(['障碍设置','记录的观察保护计算均时 / s','记录的接近干涉评分计算均时 / s'],[[NAMES[k],fmt(summaries[k]['guard_measured_overhead_s']['mean'],3),fmt(summaries[k]['sweep_measured_overhead_s']['mean'],3)] for k in OBSTACLES])
    body+='<p>上述是日志中对应计算段的累计均时，不是端到端消融时间差，不能直接相减预测系统总耗时。</p>'
    body+='<h2>4. 配对结果：完整方法减去各对照</h2>'
    body+=table(['对照','共同成功数','成功率差 / 百分点（95%区间）','共同成功时间差 / s（95%区间）','共同成功观察距离差 / m'],[[NAMES[k],comparisons['full_vs_'+k]['both_successes'],fmt(100*comparisons['full_vs_'+k]['success_difference'])+' '+str([round(100*x,1) for x in comparisons['full_vs_'+k]['success_paired_bootstrap95']]),fmt(comparisons['full_vs_'+k]['common_success_total_time_s_difference']['mean'])+' '+str([round(x,2) for x in comparisons['full_vs_'+k]['common_success_total_time_s_difference']['paired_bootstrap95']]),fmt(comparisons['full_vs_'+k]['common_success_observation_camera_m_difference']['mean'],3)] for k in rows if k!='full'])
    body+='<p>时间差负值表示完整方法更快。区间来自按场景配对重采样，不包含重复运行的随机波动；次要指标属于探索性结果，不作多重比较校正后的显著性声明。</p>'
    body+='<h2>5. 失败原因与分部位结果</h2>'+table(['方法','失败直接原因'],[[NAMES[k],json.dumps(s['failures'],ensure_ascii=False)] for k,s in summaries.items()])
    for k in ['full','focused_uncoupled','geometry','region']:
        body+='<details><summary>'+NAMES[k]+'：分部位</summary>'+table(['任务','成功/总数','成功平均 s','失败原因'],[[p,str(s['pickups'])+'/'+str(s['n']),fmt(s['successful_time_s']['mean']),json.dumps(s['failures'],ensure_ascii=False)] for p,s in summaries[k]['subgroups']['part_label'].items()])+'</details>'
    body+='<h2>6. 完整方法剩余的执行问题</h2><p>完整方法的 7 次失败中，3 次是瓶身任务（该任务为 2/5 成功）。场景 31、34、35 闭爪前目标最大位移分别约 44.7、149.6、211.4 mm。场景 34 和 35 的记录顺序是机器人接触遮挡物、遮挡物接触瓶子、随后瓶子明显移动；场景 31 还存在手指直接接触瓶子后目标移动，因此不能将三例一概归为同一种原因。</p>'
    body+='<p><strong>共同执行器的限制：</strong>本轮所有方法仍使用共享的 <code>grasp_map_policy=empty_diagnostic</code> 设置，并在笛卡尔动作阶段清除规划环境。观察阶段的障碍保护没有完整延续到抓取转场，候选软评分和共同动作检查不能保证物理执行无碰撞。这是现有底座的局限，本轮没有改变它以免破坏评分对照。接下来更具体的改进点是抓取转场中的推碰与目标移位，而不是普遍增加观察次数。</p><p><a href="bottle_failure_timelines.json">三例瓶身失败的接触时间线</a> · <a href="execution_map_audit.json">各组实际执行地图设置</a></p>'
    body+='<details><summary>逐场景结果（包含全部失败）</summary>'+table(['case','任务','遮挡']+[NAMES[k] for k in rows],[[r['case_id'],r['part_label'],r['band']]+[('成功' if rows[k][i]['physical_success'] else rows[k][i]['failure_reason'])+' / '+fmt(rows[k][i]['total_time_s'])+' s' for k in rows] for i,r in enumerate(rows['full'])])+'</details>'
    body+='<details><summary>控制变量核验</summary><pre>'+html.escape(json.dumps(checks,ensure_ascii=False,indent=2))+'</pre></details><details><summary>障碍两组件的主效应与交互</summary><pre>'+html.escape(json.dumps(factorial,ensure_ascii=False,indent=2))+'</pre></details>'
    body+='<p>成功口径是实际抓起，部位约束仍在线执行；没有将这些结果声称为新增的逐接触物理部位认证。完整方法复用了刚完成的数据；各组顺序运行，存在运行时漂移与采样随机性，一轮 50 次不能证明稳定领先。</p><p><a href="summary.json">完整汇总</a> · <a href="paired.json">配对统计</a> · <a href="validation.json">核验</a> · <a href="definitions.json">指标定义</a> · <a href="obstacle_factorial.json">2×2 消融</a></p></html>'
    (OUT/'index.html').write_text(body)

if __name__=='__main__': main()
