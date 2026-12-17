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
NAMES = dict(fixed='Fixed initial view', geometry='Geometry NBV', region='Task region NBV',
    focused_uncoupled='Development control with contact scoring and no new coupling', full='Development build with coupling (full)',
    no_motion='No camera or subsequent action cost in ranking', no_observation_guard='No additional observation safeguards',
    no_sweep_cost='No soft approach interference score', neither_obstacle_component='Both obstacle components disabled')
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
        if r['physical_success'] or r['object_id']!='006_mustard_bottle' or r['part_task_name']!='Bottle body only':continue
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
    axes[0].set(xlabel='Camera travel threshold / m',ylabel='Completed pickups / All 50 attempts (%)')
    axes[1].set(xlabel='Task time threshold / s',ylabel='Completed pickups / All 50 attempts (%)')
    axes[2].set(xlabel='Camera travel / m',ylabel='Mean target part coverage (%)',ylim=(0,60))
    for ax in axes: ax.grid(alpha=.2)
    axes[0].legend(fontsize=7)
    fig.savefig(OUT/'view_curves.png',dpi=160);plt.close(fig)
    def perf(keys):
        return table(['Method','Pickup / 50','Mean on success s','Camera travel on success m','Joint travel on success rad','≤0.75m subsequent successes / 50','≤20s Success / 50'],
          [[NAMES[k],summaries[k]['pickups'],fmt(summaries[k]['successful_time_s']['mean']),fmt(summaries[k]['successful_observation_m']['mean'],3),fmt(summaries[k]['successful_total_joint_rad']['mean']),summaries[k]['success_within_observation_m']['0.75'],summaries[k]['success_within_time_s']['20']] for k in keys])
    body='<!doctype html><html lang="en"><meta charset="utf-8"><title>Coupled development build · Two ablation studies</title><style>body{max-width:1300px;margin:30px auto;padding:0 24px;font:16px/1.65 sans-serif;color:#24374b}table{border-collapse:collapse;width:100%;margin:18px 0}td,th{border:1px solid #ccd6df;padding:7px;overflow-wrap:anywhere}pre{white-space:pre-wrap;font-size:13px}img{width:100%}details{margin:20px 0}</style><h1>View, motion and obstacle experiments with coupling</h1>'
    body+='<p>The same 50 layouts with 2–3 occluders. Light, moderate and heavy counts are 16, 17 and 17. Each occluder count has 25 cases. Each object has 10. Seven new arms ran sequentially for 350 trials. The full and uncoupled arms reuse 50 trials each. All share the grasp backend, labels, recovery, stopping, execution and pickup criterion.</p>'
    body+='<p><strong>Version</strong>The full system combines faster computation, evidence reuse and observation/grasp coupling without extra reference-action feedback. The control disables coupling. Both differ from upstream ActiveGrasp and the two frozen systems with means around 21.5 s.</p>'
    body+='<p><strong>Findings</strong>Active viewing outperformed the fixed camera on these scenes. The full system achieved 6, 4 and 2 more pickups than geometry, region and the development control, but all paired intervals included zero. On joint successes coupling added about 0.54 s and 2.45 cm versus the control. The isolated motion term had little effect. The frozen reference remains unchanged.</p>'
    body+='<h2>1. View policy</h2>'+perf(VIEWS)
    body+='<p>The fixed camera continues capturing RGB-D frames under the same quality and stability criteria. The full policy also ranks paired paths and breaks near ties using a reference grasp. Only the development control isolates coupling.</p><img src="view_curves.png"><p>The first two curves count all attempts after execution. No travel or time cap was imposed. Coverage uses recorded depth offline. High coverage alone cannot guarantee a pickup.</p>'
    body+=table(['Method','Initial part coverage','0.5m cumulative part coverage','Added coverage (pp/m)','Shared motion checks passed / 50'],[[NAMES[k],fmt(100*summaries[k]['coverage']['initial_coverage']['mean'])+'%',fmt(100*summaries[k]['coverage_at_m']['0.5']['mean'])+'%',fmt(None if summaries[k]['pooled_new_coverage_per_m'] is None else 100*summaries[k]['pooled_new_coverage_per_m']),summaries[k]['accepted_actions']] for k in VIEWS])
    body+='<p>Submillimeter servo drift and repeated depth samples can increase even fixed-view coverage. This offline approximation depends on resolution.</p>'
    body+='<h2>2. Motion cost ablation</h2>'+perf(MOTIONS)+'<p>The weight on camera and subsequent action costs drops from 0.25 to zero. Reachability, collision checks and executor motion selection remain enabled.</p>'
    body+='<h2>3. Obstacle ablation</h2>'+perf(OBSTACLES)
    body+='<p>A 2 × 2 comparison varies full-arm checks on observed surfaces and soft approach interference scoring. Basic planning, coupled interference estimates, table scoring and physical collisions remain enabled.</p>'
    body+=table(['Method','Observation contact / 50','Pregrasp contact / 50','Approach contact / 50','Closure contact / 50','Lift contact / 50','Target shift during observation P90 mm','Target shift before closure P90 mm'],[[NAMES[k]]+[summaries[k]['stage_contacts'][s]['contact_episodes'] for s in ['observation','pregrasp','approach','closure','retreat']]+[fmt(summaries[k]['disturbance']['observation_max_translation_mm']['p90']),fmt(summaries[k]['disturbance']['preclosure_max_translation_mm']['p90'])] for k in OBSTACLES])
    body+='<p>Counts represent scenes with contact. A contact need not cause a failure. See summary.json for the number of trials reaching each phase and conditional rates.</p>'
    body+='<p><strong>Limits of the observation safety evidence</strong>No policy recorded arm–occluder contact during observation. The full policy made 72 new-path and 940 remaining-path checks without a hard rejection. The map may have affected planning, but the data cannot establish a reduction in collisions. Shared planning remained enabled.</p>'
    body+=table(['Obstacle settings','Mean observation check time / s','Mean approach scoring time / s'],[[NAMES[k],fmt(summaries[k]['guard_measured_overhead_s']['mean'],3),fmt(summaries[k]['sweep_measured_overhead_s']['mean'],3)] for k in OBSTACLES])
    body+='<p>Logged component durations do not predict differences in end-to-end time.</p>'
    body+='<h2>4. Paired contrasts, full policy minus each control</h2>'
    body+=table(['Control','Shared successes','Success rate difference / pp (95% CI)','Time difference on shared successes / s (95% CI)','Travel difference on shared successes / m'],[[NAMES[k],comparisons['full_vs_'+k]['both_successes'],fmt(100*comparisons['full_vs_'+k]['success_difference'])+' '+str([round(100*x,1) for x in comparisons['full_vs_'+k]['success_paired_bootstrap95']]),fmt(comparisons['full_vs_'+k]['common_success_total_time_s_difference']['mean'])+' '+str([round(x,2) for x in comparisons['full_vs_'+k]['common_success_total_time_s_difference']['paired_bootstrap95']]),fmt(comparisons['full_vs_'+k]['common_success_observation_camera_m_difference']['mean'],3)] for k in rows if k!='full'])
    body+='<p>Negative time differences favor the full policy. Intervals resample matched scenes, excluding repeat-run variability. Secondary measures are exploratory and unadjusted for multiple comparisons.</p>'
    body+='<h2>5. Failures and task breakdown</h2>'+table(['Method','Immediate reason'],[[NAMES[k],json.dumps(s['failures'],ensure_ascii=False)] for k,s in summaries.items()])
    for k in ['full','focused_uncoupled','geometry','region']:
        body+='<details><summary>'+NAMES[k]+' · By part</summary>'+table(['Task','Success/Total','Mean on success s','Failure reason'],[[p,str(s['pickups'])+'/'+str(s['n']),fmt(s['successful_time_s']['mean']),json.dumps(s['failures'],ensure_ascii=False)] for p,s in summaries[k]['subgroups']['part_label'].items()])+'</details>'
    body+='<h2>6. Remaining execution failures</h2><p>Three of seven failures involve bottle bodies (task result 2/5 success). Maximum shifts before closure for cases 31, 34 and 35 were 44.7, 149.6 and 211.4 mm. In 34 and 35 the robot touched a screen before it displaced the bottle. In 31 a finger also touched the bottle directly.</p>'
    body+='<p><strong>Shared executor limitations</strong>All arms use the same <code>grasp_map_policy=empty_diagnostic</code> setting and clear the planning scene for Cartesian motion. Observation checks do not fully protect the transfer to pregrasp. Scoring and shared checks cannot guarantee collision-free execution. Target displacement during transfer merits further study.</p><p><a href="bottle_failure_timelines.json">Contact timelines for three bottle failures</a> · <a href="execution_map_audit.json">Execution maps by arm</a></p>'
    body+='<details><summary>Per-scene outcomes including failures</summary>'+table(['case','Task','Occlusion']+[NAMES[k] for k in rows],[[r['case_id'],r['part_label'],r['band']]+[('Success' if rows[k][i]['physical_success'] else rows[k][i]['failure_reason'])+' / '+fmt(rows[k][i]['total_time_s'])+' s' for k in rows] for i,r in enumerate(rows['full'])])+'</details>'
    body+='<details><summary>Controlled variables</summary><pre>'+html.escape(json.dumps(checks,ensure_ascii=False,indent=2))+'</pre></details><details><summary>Main and interaction effects of obstacle modules</summary><pre>'+html.escape(json.dumps(factorial,ensure_ascii=False,indent=2))+'</pre></details>'
    body+='<p>Physical pickup is the endpoint. Part constraints apply online without independent offline certification. The full arm reuses previous runs. Sequential execution and sampling variability limit conclusions from 50 trials.</p><p><a href="summary.json">Full summary</a> · <a href="paired.json">Paired statistics</a> · <a href="validation.json">Verification</a> · <a href="definitions.json">Metric definitions</a> · <a href="obstacle_factorial.json">2×2 Ablation</a></p></html>'
    (OUT/'index.html').write_text(body)

if __name__=='__main__': main()
