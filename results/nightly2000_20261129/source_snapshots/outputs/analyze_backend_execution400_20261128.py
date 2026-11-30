"""Analyze completed paired backend runs. Never changes simulation records."""
from pathlib import Path
import copy,importlib.util,json,hashlib,html,math
import numpy as np
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[1];BASE=ROOT/'outputs/backend_execution400_20261128';OUT=BASE/'results'
def read(p):return json.loads(p.read_text())
def write(p,x):p.write_text(json.dumps(x,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
spec=importlib.util.spec_from_file_location('backend_metrics',ROOT/'outputs/analyze_all_coupled_ablations_20261125.py')
A=importlib.util.module_from_spec(spec);spec.loader.exec_module(A)
def wilson(k,n):
 z=1.95996398454;p=k/n;d=1+z*z/n;c=(p+z*z/(2*n))/d;w=z*math.sqrt(p*(1-p)/n+z*z/(4*n*n))/d
 return [c-w,c+w]
def paired_collision(a,b):
 cohorts=dict(all_cases=list(zip(a,b)),both_entered=[(x,y) for x,y in zip(a,b) if x['accepted'] and y['accepted']],common_success=[(x,y) for x,y in zip(a,b) if x['physical_success'] and y['physical_success']])
 result={};rng=np.random.default_rng(20261128)
 for name,pairs in cohorts.items():
  metrics={}
  for key,fn in dict(any_contact=lambda r:bool(r['stage_contacts']),execution_contact=lambda r:any(k!='observation' for k in r['stage_contacts']),nonfinger_contact=lambda r:any(any(i not in [9,10] for i in c['robot_link_ids']) for c in r['stage_contacts'].values()),contact_sample_seconds=lambda r:sum(c['frames'] for c in r['stage_contacts'].values())/60.).items():
   x=np.asarray([fn(r) for r,s in pairs],float);y=np.asarray([fn(s) for r,s in pairs],float);d=x-y
   metrics[key]=dict(n=len(d),current_mean=float(x.mean()) if len(x) else None,original_mean=float(y.mean()) if len(y) else None,current_minus_original=float(d.mean()) if len(d) else None,paired_bootstrap95=np.quantile(d[rng.integers(0,len(d),(5000,len(d)))].mean(axis=1),[.025,.975]).tolist() if len(d) else None)
  result[name]=metrics
 return result

def main():
 assert read(BASE/'batch_status.json')['state'] in ('simulations_complete','complete')
 OUT.mkdir(exist_ok=True);groups={};raws={};validation={};errors=[];samples={}
 order=read(BASE/'case_order.json');reg=read(BASE/'registration.json')
 assert all(sha(ROOT/n)==h for n,h in reg['source_sha256'].items())
 for m in ['current','original']:
  raw=read(BASE/m/'trial_records.json');raws[m]=raw
  assert len(raw)==400 and [r['case_id'] for r in raw]==order
  plan=read(BASE/m/'experiment_plan.json')['trials'];rows=[]
  for r,p in zip(raw,plan):
   assert all(r.get(k)==v for k,v in p.items()),(m,r['case_id'])
   folder=Path(r['recording_directory']);local=copy.deepcopy(r);local['global_trial']=r['recording_global_trial']
   events=r['executor'].get('execution_events',[])
   if m=='original' and any(v.get('result')=='selected_for_author_execution' for v in r['validation_trace']):
    assert r['executor']['original_execute_grasp_called']
    assert r['executor']['planner_id']=='RRTstarkConfigDefault'
   c=A.B.case(folder,local)
   handoff=any(v.get('result') in ['ready','selected_for_author_execution'] for v in r['validation_trace'])
   c.update(method=m,part_label=r['object_name']+'/'+r['part_task_name'],failure_reason=A.failure_reason(r),accepted=handoff,
    arm_motion_started=any(e['stage']=='pregrasp_start' for e in events),recording_directory=str(folder),recording_global_trial=local['global_trial'])
   c['observation_camera_m']=c['stage_motion'].get('observation',{}).get('camera_m',0.)
   c['observation_joint_rad']=c['stage_motion'].get('observation',{}).get('joint_l2_rad',0.)
   c['total_joint_rad']=sum(x['joint_l2_rad'] for x in c['stage_motion'].values())
   c['execution_joint_rad']=c['total_joint_rad']-c['observation_joint_rad']
   try:
    oid=r['object_id']
    if oid not in samples:samples[oid]=A.M.SurfaceSamples(oid)
    c.update(A.coverage(folder,local,samples[oid]))
   except Exception as exc:errors.append(dict(method=m,case_id=r['case_id'],error=repr(exc)))
   rows.append(c)
   if len(rows)%20==0:print('ANALYSIS',m,len(rows),'/400',flush=True)
  groups[m]=sorted(rows,key=lambda r:r['case_id'])
  validation[m]=dict(n=400,unique_cases=400,case_order_verified=True,plan_values_verified=True,source_unchanged=True,raw_records_sha256=sha(BASE/m/'trial_records.json'),partial_attempts_preserved=[str(p) for p in (BASE/m).glob('attempt_*/infrastructure_failure*.json')])
 if errors:
  for rows in groups.values():
   for r in rows:
    for k in ['initial_coverage','final_coverage','coverage_gain','coverage_curve','coverage_at_m','maximum_depth_pose_alignment_s']:r.pop(k,None)
 pos=angle=q=0.;large=[]
 for a,b in zip(raws['current'],raws['original']):
  assert a['case_id']==b['case_id'];local=0
  q=max(q,float(np.max(abs(np.asarray(a['audit']['initial_q'])-b['audit']['initial_q']))))
  for x,y in zip(a['audit']['initial_objects'],b['audit']['initial_objects']):
   assert x['name']==y['name'];d=float(np.linalg.norm(np.asarray(x['pose'][0])-y['pose'][0]));pos=max(pos,d);local=max(local,d)
   angle=max(angle,float(np.degrees((Rotation.from_quat(x['pose'][1])*Rotation.from_quat(y['pose'][1]).inv()).magnitude())))
  if local>.001:large.append(a['case_id'])
 validation['paired_initial_state']=dict(max_position_m=pos,max_rotation_deg=angle,max_joint_rad=q,over_1mm_case_ids=large)
 summary={m:A.summarize(rows) for m,rows in groups.items()}
 for m,s in summary.items():s['success_wilson95']=wilson(s['pickups'],400)
 funnel={m:dict(attempts=400,handed_to_executor=sum(r['accepted'] for r in rows),arm_motion_started=sum(r['arm_motion_started'] for r in rows),pickups=sum(r['physical_success'] for r in rows),failed_after_handoff=sum(r['accepted'] and not r['physical_success'] for r in rows),failed_after_arm_motion=sum(r['arm_motion_started'] and not r['physical_success'] for r in rows)) for m,rows in groups.items()}
 pairs=A.paired(groups['current'],groups['original']);collisions=paired_collision(groups['current'],groups['original'])
 for filename,value in [('cases',groups),('summary',summary),('paired',pairs),('collision_paired',collisions),('execution_funnel',funnel),('validation',validation),('coverage_errors',errors),('failures',{m:[r for r in rows if not r['physical_success']] for m,rows in groups.items()})]:write(OUT/(filename+'.json'),value)
 body='<h1>Focused views: current vs original execution backend</h1><p>400 identical saved cases per arm; 800 fresh attempts. Same focused scoring, task-aware grasp generation, observation safety, object dimensions and physics. The original arm invokes the unmodified official executor; it is not the full original ActiveGrasp system.</p>'
 body+=A.table(['Backend','Physical pickups','Wilson 95% CI','Own-success time / s','Camera / m','Joints / rad','Handoff / motion / pickup'],[[m,f'{s["pickups"]}/400',f'{s["success_wilson95"][0]:.1%}–{s["success_wilson95"][1]:.1%}',A.fmt(s['successful_time_s']['mean']),A.fmt(s['successful_observation_m']['mean'],3),A.fmt(s['successful_total_joint_rad']['mean'],3),f'{funnel[m]["handed_to_executor"]} / {funnel[m]["arm_motion_started"]} / {funnel[m]["pickups"]}'] for m,s in summary.items()])
 body+='<h2>Collision/contact comparison</h2><p>Physical robot–occluder contacts above the unchanged 0.01 N recorder threshold; intended target-finger contacts are excluded. Reported for all cases, both executor handoffs and common successes. Sample duration uses 60 Hz physics records. Force and penetration are descriptive simulated quantities. Incidental contact does not itself fail a pickup.</p>'
 for cohort,metrics in collisions.items():
  body+='<h3>'+cohort+'</h3>'+A.table(['Metric','Pairs','Current','Original','Current minus original','Paired 95% CI'],[[k,v['n'],A.fmt(v['current_mean'],4),A.fmt(v['original_mean'],4),A.fmt(v['current_minus_original'],4),str(v['paired_bootstrap95'])] for k,v in metrics.items()])
 body+='<h2>Stage contacts</h2>'
 body+=A.table(['Backend','Stage','Contact / all','Contact / reached','Non-finger contact cases','Peak force mean / N'],[[m,k,f'{v["contact_episodes"]}/400',f'{v["contact_among_reached"]}/{v["reached_episodes"]}',v['nonfinger_contact_episodes'],A.fmt(v['peak_force_n_among_contact']['mean'])] for m,s in summary.items() for k,v in s['stage_contacts'].items()])
 body+='<h2>Results and audit data</h2><p>Backend package comparison; candidate/action selection, planning and recovery change together. Same scoring code does not imply identical later observation trajectories. Failure codes identify the recorded stage, not a proven physical root cause. No failures excluded or successful cases rerun.</p><ul>'
 for n in reg['expected_result_files']:
  if n!='index.html':body+=f'<li><a href="{n}">{n}</a></li>'
 body+='</ul>'
 (OUT/'index.html').write_text('<!doctype html><html lang="en"><meta charset="utf-8"><title>Backend comparison · 800 attempts</title><style>body{font:15px system-ui;max-width:1500px;margin:35px auto;padding:20px;line-height:1.6}table{border-collapse:collapse;width:100%}th,td{border:1px solid #ddd;padding:9px;text-align:left}th{background:#eaf3ef}</style>'+body+'</html>')
 print('COMPLETE',json.dumps({m:dict(pickups=s['pickups'],success_time_s=s['successful_time_s']['mean']) for m,s in summary.items()}),flush=True)
if __name__=='__main__':main()
