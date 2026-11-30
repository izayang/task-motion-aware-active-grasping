"""Complete the 2000-attempt metric superset AFTER all timed simulations.
Read raw records; never rerun a simulation to add an offline metric.
"""
from pathlib import Path
from collections import Counter
from itertools import combinations
import copy,hashlib,html,importlib.util,json,sys
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
TEAM=ROOT.parent/'active_grasp_lizi_voi_v3_repro_20261129'
BASE=ROOT/'outputs/lizi_score_current400_20261129';OUT=BASE/'results'
FIRST=ROOT/'outputs/lizi_voi_v3_repro400_20261129'
FOUR=ROOT/'outputs/lizi_backend_views1600_20261129'
PACKAGE=ROOT/'outputs/lizi_score_on_current_20261129'
sys.path[:0]=[str(TEAM/'tools/reporting'),str(TEAM/'benchmarks/occlusion')]
import audit_proposal_pilot as AP
from strict_metrics import contacts as strict_contacts
from report_voi_multi400 import extract,pickup_stats,comparison,joint_times,GROUPS,wilson
from summarize_voi_v3 import METRICS,BINARY,consecutive_view_revisits
def read(p):return json.loads(p.read_text())
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def write(p,v):
    tmp=p.with_suffix(p.suffix+'.tmp');tmp.write_text(json.dumps(v,indent=2,ensure_ascii=False,allow_nan=False)+'\n');tmp.replace(p)
def module(name,path):
    spec=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m
A=module('all_metrics',ROOT/'outputs/analyze_all_coupled_ablations_20261125.py')
C=module('collision_metrics',ROOT/'outputs/analyze_backend_execution400_20261128.py')
Q=module('new400_runner',ROOT/'outputs/run_lizi_score_current400_20261129.py')
NAMES=dict(voi_teammate='VOI v3.3 + teammate backend',focused_teammate='Focused + teammate backend',
    geometry_teammate='Geometry NBV + teammate backend',region_teammate='Task-region NBV + teammate backend',
    voi_current='VOI v3.3 score port + current backend')

def own_audit(run,r,rec,evaluator,annotations):
    """Same teammate metric functions without its optional reset instrumentation."""
    frames=[json.loads(s) for s in (run/rec['physics_file']).open()]
    assert len(frames)==rec['physics_frames'] and rec['physics_rate_hz']==60 and frames
    assert all(b['step']==a['step']+1 for a,b in zip(frames,frames[1:]))
    boundary=verify_outcome_boundary(frames,r)
    physical=boundary['audit_snapshot_physical']
    angle=r['audit']['first_bilateral_contact_angle_deg']
    first=next((f for f in frames if {9,10}.issubset(link for link,_,_ in AP.contacts_on_target(f))),None)
    recomputed=AP.contact_angle(first['joints'] if first else None)
    assert (angle is None and recomputed is None) or np.isclose(angle,recomputed,atol=1e-4)
    part,shares=AP.evaluate_part(r,frames,annotations,evaluator)
    task=part and AP.direction_ok(r['task'],angle);phases={};observation_m=0.;joint_rad=0.
    for f in frames:
        if f['phase'] in ('initialization','finished'):continue
        for kind in set(AP.contact_kinds(f)):phases.setdefault(f['phase'],Counter())[kind]+=1
    for a,b in zip(frames,frames[1:]):
        if b['phase'] in ('initialization','finished'):continue
        joint_rad+=np.linalg.norm(np.subtract(b['joints'][:7],a['joints'][:7]))
        if b['phase'] in ('observation','observation_motion','view_planning'):
            observation_m+=np.linalg.norm(np.subtract(b['camera_link_xyz'],a['camera_link_xyz']))
    audit=dict(physical=physical,part_success=part,task_success=task,clean_task_success=bool(task and not phases),
        result=r['official']['result'],force_shares=shares,phase_contact_frames=phases,angle_deg=angle,
        task_s=sum(r['official'].get(k,0.) for k in ['search_time','grasp_time']),view_frames=r['official']['view_count'],
        observation_m=float(observation_m),total_joint_rad=float(joint_rad),physics_file=rec['physics_file'],
        physics_sha256=sha(run/rec['physics_file']),milestones={})
    audit.update(strict_contacts(run,audit))
    audit['outcome_boundary']=boundary
    return audit

def raw_groups():
    groups={'voi_teammate':read(FIRST/'trial_records.json')}
    for m in ['focused','geometry','region']:groups[m+'_teammate']=read(FOUR/m/'trial_records.json')
    groups['voi_current']=read(BASE/'trial_records.json')
    return groups

def extra_summaries(rows):
    summary=A.summarize([dict(r,total_joint_rad=r['legacy_total_joint_rad']) for r in rows])
    # Preserve legacy statistics and the exact report definitions side by side.
    summary['teammate_physical_pickup_table']=pickup_stats(rows)
    summary['teammate_all_attempt']={k:float(np.mean([r[k] for r in rows])) for k in METRICS}
    summary['teammate_all_attempt']['median_task_s']=float(np.median([r['task_s'] for r in rows]))
    summary['teammate_all_attempt']['failures']=dict(Counter(r['failure'] for r in rows if r['failure']))
    summary['time_distributions']={cohort:{k:A.stats([r[k] for r in subset]) for k in ['task_s','search_time','grasp_time','order_s']}
        for cohort,subset in [('all_cases',rows),('own_physical_success',[r for r in rows if r['physical']]),('own_strict_success',[r for r in rows if r['task_success']])]}
    summary['success_within_time_s']={str(b):sum(r['physical'] and r['task_s']<=b for r in rows) for b in [20,30,40,45,60]}
    summary['contact_descriptives']={
        cohort:{key:A.stats([fn(r) for r in subset]) for key,fn in dict(
            peak_force_N=lambda r:max(r['peak_normal_force_N'].values(),default=0.),
            max_penetration_mm=lambda r:max((v['max_penetration_mm'] for v in r['stage_contacts'].values()),default=0.),
            max_screen_translation_m=lambda r:max(r['max_screen_translation_m'],default=0.)).items()}
        for cohort,subset in [('all_cases',rows),('entered_execution',[r for r in rows if r['entered']]),('physical_success',[r for r in rows if r['physical']])]}
    summary.update(supplement_summary(rows))
    return summary

def main():
    assert read(BASE/'batch_status.json')['completed_trials']==400
    assert read(BASE/'source_restoration.json')['unchanged']
    assert len(read(BASE/'trial_records.json'))==400
    assert read(FOUR/'batch_status.json')['state']=='complete' and read(FOUR/'source_restoration.json')['unchanged']
    Q.verify();OUT.mkdir(exist_ok=True);contract=read(PACKAGE/'metric_contract.json')
    assert all(sha(Path(n))==h for n,h in contract['source_sha256'].items())
    raw=raw_groups();order=read(BASE/'case_order.json');groups={};audits={};inventory={};errors=[];samples={};views={}
    for method,records in raw.items():
        assert len(records)==400 and [r['case_id'] for r in records]==order
        checkpoint=BASE/'offline_revision1_cache'/f'{method}.json'
        if checkpoint.exists():
            saved=read(checkpoint)
            assert saved['extraction_version']==1
            groups[method]=saved['rows'];views[method]=saved['views'];inventory[method]=saved['inventory'];audits[method]=saved['audits']
            print('CACHE',method,len(groups[method]),flush=True);continue
        rows=[];cache={};views[method]=[];inventory[method]=[];audits[method]=[]
        for r in records:
            run=Path(r['recording_directory']);local=copy.deepcopy(r);local['global_trial']=r['recording_global_trial'];n=local['global_trial']
            if run not in cache:
                state=read(run/'state_recordings.json');bytrial={x['trial']+1:x for x in state}
                if method=='voi_current':
                    annotations=AP.FrozenAnnotations(run)
                    evaluator=AP.ContactSuccessEvaluator(read(PACKAGE/'evaluation_protocol.json'),label_loader=annotations.labels)
                    cache[run]=(bytrial,None,annotations,evaluator)
                else:
                    f=run/('prefix_audit.json' if (run/'prefix_audit.json').exists() else 'strict_results.json')
                    data=read(f);cache[run]=(bytrial,{x['trial']:x for x in data['rows']},None,None)
            state,previous,annotations,evaluator=cache[run];rec=state[n]
            assert rec['scene_id']==r['scene_id'] and rec['physics_rate_hz']==60
            a=own_audit(run,local,rec,evaluator,annotations) if previous is None else previous[n]
            assert a['physical']==r['physical_success']
            audited=extract(run,local,a)
            # Earlier metric uses execution-stage segmentation; keep its camera
            # definition plus the teammate's pre-entry/active-phase definitions.
            c=A.B.case(run,local);events=r['executor'].get('execution_events',[])
            c.update(audited,method=method,physical_success=r['physical_success'],part_label=audited['part_label'],
                failure_reason=A.failure_reason(r),accepted=any(v.get('result') in ('ready','selected_for_author_execution') for v in r['validation_trace']),
                arm_motion_start_event=any(e['stage']=='pregrasp_start' for e in events),
                phase_contact_frames=a['phase_contact_frames'],peak_normal_force_N=a['peak_normal_force_N'],contact_seconds=a['contact_seconds'],
                max_screen_translation_m=a['max_screen_translation_m'],force_shares=a['force_shares'],
                recording_directory=str(run),recording_global_trial=n,backend_seed=r['backend_seed'],
                profile_inclusive_s=r['profile_inclusive_s'],stop_reason=r['stop_reason'])
            c['observation_camera_m']=c['stage_motion'].get('observation',{}).get('camera_m',0.)
            c['observation_joint_rad']=c['stage_motion'].get('observation',{}).get('joint_l2_rad',0.)
            c['legacy_total_joint_rad']=sum(x['joint_l2_rad'] for x in c['stage_motion'].values())
            c['execution_joint_rad']=c['legacy_total_joint_rad']-c['observation_joint_rad']
            c['arm_motion_started']=bool(c['entered'] and c['execution_joint_rad']>0.)
            c['execution_motion_definition']='Actual positive seven-joint L2 displacement in active execution samples; event marker reported separately, no new runtime threshold.'
            c['view_revisits']=consecutive_view_revisits(r['path_decisions'])
            c['voi_regimes']=dict(Counter(d['view_objective'].get('regime','information_score') for d in r['path_decisions']))
            c['candidate_milestones']={name:next((x['elapsed_s'] for x in r['observation_trace'] if x.get(key,0)),None)
                for name,key in [('first_candidate_s','candidate_count'),('first_stable_candidate_s','stable_candidates'),('first_validation_eligible_s','validation_eligible')]}
            c['execution_entry_s']=next((e['epoch_s']-r['phase_events'][0]['epoch_s'] for e in r['phase_events'] if e['phase']=='grasp_execution'),None)
            try:
                if r['object_id'] not in samples:samples[r['object_id']]=A.M.SurfaceSamples(r['object_id'])
                c.update(A.coverage(run,local,samples[r['object_id']]))
            except Exception as exc:errors.append(dict(method=method,case_id=r['case_id'],error=repr(exc)))
            required_files=[rec['physics_file'],f'observations_{n:02d}.npz',f'part_trace_{n:02d}.json',f'backend_trace_{n:02d}.json']
            assert all((run/f).is_file() for f in required_files),(method,r['case_id'])
            with np.load(run/f'observations_{n:02d}.npz') as obs:
                assert {'depths','labels','poses','joints','epochs','intrinsic'}<=set(obs.files)
                assert len(obs['poses'])==r['official']['view_count']
            for field in contract['required']['previous_backend_and_demo']:
                if field not in c and field not in ('initial_coverage','final_coverage','coverage_gain','coverage_at_m','coverage_curve','maximum_depth_pose_alignment_s'):raise KeyError(field)
            inventory[method].append(dict(case_id=r['case_id'],directory=str(run),local_trial=n,files=required_files,physics_frames=rec['physics_frames'],physics_sha256=c['physics_sha256']))
            audits[method].append(dict(a,case_id=r['case_id']))
            views[method].append(dict(case_id=r['case_id'],decisions=r['path_decisions'],observation_trace=r['observation_trace'],
                validation_trace=r['validation_trace'],feedback_trace=r['feedback_trace'],pool_trace=r['pool_trace'],
                stop_reason=r['stop_reason'],executor=r['executor']))
            rows.append(c)
            if len(rows)%25==0:print('METRICS',method,len(rows),flush=True)
        groups[method]=rows
        if not errors:
            checkpoint.parent.mkdir(exist_ok=True)
            write(checkpoint,dict(extraction_version=1,rows=rows,views=views[method],inventory=inventory[method],audits=audits[method]))
    write(OUT/'coverage_errors.json',errors)
    if errors:raise RuntimeError(f'{len(errors)} offline coverage errors; fix analysis without rerunning simulations')
    for rows in groups.values():
        for r,ref in zip(rows,groups['voi_teammate']):assert r['case_id']==ref['case_id'] and r['backend_seed']==ref['backend_seed']
    summaries={m:extra_summaries(rows) for m,rows in groups.items()}
    paired={};contacts={};seed=271202;reps=40000
    for left,right in combinations(groups,2):
        a,b=groups[left],groups[right];key=left+'__'+right
        failures=sorted({r['failure'] for r in a+b if r['failure']})
        failure_pairs={}
        for reason in failures:
            x,y=[[dict(case_id=r['case_id'],failure=int(r['failure']==reason)) for r in rows] for rows in [a,b]]
            failure_pairs[reason]=comparison(x,y,['failure'],seed,reps)['failure']
        common=[(x,y) for x,y in zip(a,b) if x['physical'] and y['physical']]
        paired[key]=dict(left=left,right=right,teammate_metrics=comparison(a,b,METRICS,seed,reps),
            common_physical_success_time=joint_times(a,b,'physical',seed,reps),
            common_strict_task_success_time=joint_times(a,b,'task_success',seed,reps),
            common_success_motion=comparison(*zip(*common),['observation_m','total_joint_rad'],seed,reps) if common else {},
            failure_reason_differences=failure_pairs,legacy_metrics=A.paired(
                [dict(r,total_joint_rad=r['legacy_total_joint_rad']) for r in a],
                [dict(r,total_joint_rad=r['legacy_total_joint_rad']) for r in b]))
        strict_common=[(x,y) for x,y in zip(a,b) if x['task_success'] and y['task_success']]
        paired[key]['common_strict_success_motion']=comparison(*zip(*strict_common),['observation_m','total_joint_rad','observation_camera_m','observation_joint_rad','execution_joint_rad'],seed,reps) if strict_common else {}
        paired[key]['bootstrap_replicates']=dict(teammate=40000,legacy_motion=5000,legacy_binary_and_stage_contact=10000)
        # Legacy function names its two arguments current/original; explicitly
        # supply the actual identities and retain this direction in the report.
        contacts[key]=dict(left=left,right=right,legacy_argument_names=dict(current=left,original=right),cohorts=C.paired_collision(
            [dict(r,accepted=r['entered']) for r in a],[dict(r,accepted=r['entered']) for r in b]))
        contacts[key]['common_strict_task_success']=C.paired_collision(
            [dict(x,accepted=x['entered'],physical_success=x['task_success']) for x,y in strict_common],
            [dict(y,accepted=y['entered'],physical_success=y['task_success']) for x,y in strict_common])['all_cases']
        contacts[key]['bootstrap_replicates']=5000
    funnel={m:dict(attempts=400,handed_to_executor=sum(r['accepted'] for r in rows),actual_execution_entry=sum(r['entered'] for r in rows),
        arm_motion_start_event=sum(r['arm_motion_start_event'] for r in rows),
        arm_motion_started=sum(r['arm_motion_started'] for r in rows),strict_task_successes=sum(r['task_success'] for r in rows),
        strict_failed_after_entry=sum(r['entered'] and not r['task_success'] for r in rows),pickups=sum(r['physical'] for r in rows),
        failed_after_handoff=sum(r['accepted'] and not r['physical'] for r in rows),failed_after_entry=sum(r['entered'] and not r['physical'] for r in rows),
        execution_entry_s=A.stats([r['execution_entry_s'] for r in rows if r['execution_entry_s'] is not None])) for m,rows in groups.items()}
    subgroups={field:{str(value):{m:dict(**pickup_stats([r for r in rows if r[field]==value]),strict_task=outcome_stats([r for r in rows if r[field]==value],'task_success')) for m,rows in groups.items()}
        for value in sorted({r[field] for r in groups['voi_teammate']},key=str)} for field in GROUPS}
    summary=dict(total_nightly_trials=2000,new_current_backend_trials=400,groups=summaries,subgroups=subgroups,
        method_names=NAMES,bootstrap_seed=seed,bootstrap_replicates=reps,
        metric_contract=contract,limitations=read(BASE/'fairness.json')['limitations'])
    summary['primary_outcome']='task_success'
    summary['primary_table']={m:v['strict_task_success_table'] for m,v in summaries.items()}
    summary['definitions']=DEFINITIONS
    validation=dict(valid=True,all_2000_records_present=True,raw_files_and_observation_counts_verified=True,
        frozen_part_metric_verified=True,all_contract_fields_present=True,coverage_errors=0,
        source_hashes_unchanged=True,analysis_sha256=sha(Path(__file__)),metric_contract_sha256=sha(PACKAGE/'metric_contract.json'))
    validation.update(validate_contract(groups,summaries,paired,contacts,inventory,views,audits,contract))
    assert validation['all_contract_items_verified']
    for name,value in [('summary',summary),('cases',groups),('paired',paired),('contacts',contacts),('execution_funnel',funnel),
        ('validation',validation),('failures',{m:[r for r in rows if not r['task_success']] for m,rows in groups.items()}),
        ('view_decisions',views),('recording_inventory',inventory),('strict_audits',audits)]:write(OUT/(name+'.json'),value)
    body='<h1>Five registered runs · 2,000 attempts</h1><p>400 identical saved scenes per run. Four view scores share the teammate backend; the fifth ports teammate scoring to the current backend. All records, including failures, retained.</p>'
    body+=strict_html(summaries)
    body+='<h2>Physical pickup and own-success efficiency</h2>'+A.table(['Method','Pickups [Wilson 95%]','Mean / median / P90 s','Camera m / joints rad','Entry / post-entry loss'],[
        [NAMES[m],f'{s["pickups"]}/400 [{s["wilson95"][0]:.1%}, {s["wilson95"][1]:.1%}]',
         ' / '.join(A.fmt(s[k]) for k in ['mean_s','median_s','p90_s']),
         ' / '.join(A.fmt(s[k],3) for k in ['observation_m','total_joint_rad']),f'{s["entered"]} / {s["post_entry_loss"]}']
        for m,v in summaries.items() for s in [v['teammate_physical_pickup_table']]])
    body+='<h2>All-attempt teammate report metrics</h2>'+A.table(['Method',*METRICS,'median_task_s'],[[NAMES[m],*[A.fmt(v['teammate_all_attempt'][k],4) for k in METRICS],A.fmt(v['teammate_all_attempt']['median_task_s'])] for m,v in summaries.items()])
    body+='<p>Binary columns are rates over all 400 trials. Physical pickup, strict part/task success and clean success are distinct outcomes. All-attempt times include failures; successful-task tables use their own success sets. View order and path-planning costs are separate.</p>'
    body+='<h2>Scene-paired comparisons</h2>'
    for key,v in paired.items():
        body+='<h3>'+html.escape(NAMES[v['left']]+' minus '+NAMES[v['right']])+'</h3>'
        body+=A.table(['Metric','Difference','95% paired CI','Wins / losses / ties'],[[k,A.fmt(x['delta'],4),str(x['ci95']),f'{x["wins"]} / {x["losses"]} / {x["ties"]}'] for k,x in v['teammate_metrics'].items()])
        body+=A.table(['Common-success cohort','N','Left mean s','Right mean s','Paired result'],[[k,x['n'],A.fmt(x['left']),A.fmt(x['right']),str(x['difference'])] for k,x in v.items() if k in ['common_physical_success_time','common_strict_task_success_time']])
    for field,values in subgroups.items():
        body+='<h2>'+html.escape(field)+'</h2>'+A.table(['Group',*NAMES.values()],[[name,*[f'{cells[m]["pickups"]}/{cells[m]["n"]}; {A.fmt(cells[m]["mean_s"])} s' for m in NAMES]] for name,cells in values.items()])
    body+='<h2>Audit and explanatory data</h2><p>Contacts are reported on all cases, both-entered cases, common physical successes and common strict task successes. No execution is not evidence of better avoidance. Full stage contact, force, penetration, object displacement, depth/pose reconstruction, candidate, view-score and failure records are linked below. The common 400 cases are reused development data, not held-out validation or repeated-run stability evidence.</p><ul>'
    for p in sorted(OUT.glob('*.json')):body+=f'<li><a href="{p.name}">{p.name}</a></li>'
    body+='</ul><h2>Definitions and registered revisions</h2><pre>'+html.escape(json.dumps(DEFINITIONS,indent=2,ensure_ascii=False))+'</pre>'
    (OUT/'index.html').write_text('<!doctype html><html lang="en"><meta charset="utf-8"><title>Nightly 2000 · Complete metrics</title><style>body{font:16px/1.5 system-ui;max-width:1600px;margin:30px auto;padding:20px}table{display:block;overflow:auto;border-collapse:collapse;margin:20px 0}th,td{border:1px solid #ddd;padding:8px;white-space:nowrap}th{background:#eaf2f5}</style>'+body+'</html>')
    print('ALL 2000 METRICS COMPLETE',flush=True)
# The supplementary code is offline only; frozen runtime and original analysis remain intact.
from lizi_metrics_supplement_20261130 import install
install(globals())
if __name__=='__main__':main()
