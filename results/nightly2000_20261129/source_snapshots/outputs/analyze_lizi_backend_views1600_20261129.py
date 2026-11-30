"""All-attempt, paired 400-scene analysis after all four timed groups finish."""
from pathlib import Path
from collections import Counter
from itertools import combinations
import datetime,hashlib,html,importlib.util,json,sys
import numpy as np
MAIN=Path(__file__).resolve().parents[1]
ROOT=MAIN.parent/'active_grasp_lizi_voi_v3_repro_20261129'
BASE=MAIN/'outputs/lizi_backend_views1600_20261129';FIRST=MAIN/'outputs/lizi_voi_v3_repro400_20261129';OUT=BASE/'results'
sys.path[:0]=[str(ROOT/'tools/reporting'),str(ROOT/'benchmarks/occlusion')]
from strict_metrics import verify as audit_run
from report_voi_multi400 import extract,pickup_stats,comparison,joint_times,GROUPS
METHODS=['voi_v33','focused','geometry','region']
NAMES=dict(voi_v33='VOI-TAMP v3.3',focused='Focused + v3.3 backend',geometry='Geometry NBV + v3.3 backend',region='Task-region NBV + v3.3 backend')
def read(p):return json.loads(p.read_text())
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def write(p,v):
 p.parent.mkdir(parents=True,exist_ok=True);tmp=p.with_suffix(p.suffix+'.tmp');tmp.write_text(json.dumps(v,indent=2,ensure_ascii=False,allow_nan=False)+'\n');tmp.replace(p)
def fmt(x):return '—' if x is None else f'{x:.3f}'
def table(headers,rows):return '<table><thead><tr>'+''.join('<th>'+html.escape(str(v))+'</th>' for v in headers)+'</tr></thead><tbody>'+''.join('<tr>'+''.join('<td>'+html.escape(str(v))+'</td>' for v in row)+'</tr>' for row in rows)+'</tbody></table>'
def contact_summary(rows):
 phases=sorted({p for r in rows for p in r['phase_contact_frames']})
 return dict(n=len(rows),any_extra_contact=sum(bool(r['phase_contact_frames']) for r in rows),
  phase_contacts={p:{k:dict(cases=sum(r['phase_contact_frames'].get(p,{}).get(k,0)>0 for r in rows),sampled_seconds=sum(r['phase_contact_frames'].get(p,{}).get(k,0) for r in rows)/60) for k in ['occluder','table','nonfinger_target']} for p in phases})
def main():
 spec=importlib.util.spec_from_file_location('four_group_runner',MAIN/'outputs/run_lizi_backend_views1600_20261129.py');Q=importlib.util.module_from_spec(spec);spec.loader.exec_module(Q);Q.verify()
 assert read(FIRST/'results/validation.json')['valid'];OUT.mkdir(exist_ok=True)
 arms={'voi_v33':read(FIRST/'results/cases.json')};audits={};sources={}
 reg=read(BASE/'registration.json')
 for m in METHODS[1:]:
  rows=[];checks=[]
  for st in reg['arms'][m]['stages']:
   for run in sorted((BASE/m/st['name']).glob('attempt_*')):
    records=Q.R.available(run)
    if not records:continue
    plan=read(run/'experiment_plan.json')['trials'];partial=len(records)<len(plan)
    audit_run(run,prefix=len(records) if partial else None)
    path=run/('prefix_audit.json' if partial else 'strict_results.json');audited=read(path)
    assert len(audited['rows'])==audited['reset_count']==len(records)
    effective=read(run/'effective_parameters.json');compute=read(run/'compute.json')
    assert not effective['bt_sim']['gui'] and compute['cuda_available'] and effective['nbv_grasp']['max_views']==80
    for r,a in zip(records,audited['rows']):
     assert r['view_scoring']==m and r['observation_protocol']=='voi_g4' and r['information']=='focused'
     assert r['voi_early_stop'] and r['approach_occluder_soft_rank'] and r['strict_audit']
     assert r['run_seed']==r['backend_seed']
     for d in r['path_decisions']:
      objective=d['view_objective'];assert objective['method']==m and objective['shared_control_protocol']=='voi_g4'
      assert objective['execution_parameters_unchanged']
      assert len(objective['camera_safety_checks'])<=4
     row=extract(run,r,a);row.update(recording_directory=str(run),recording_global_trial=r['global_trial'],backend_seed=r['backend_seed'],
      execution_entry_s=a['milestones'].get('execution_entry_s'),phase_contact_frames=a['phase_contact_frames'],
      peak_normal_force_N=a['peak_normal_force_N'],contact_seconds=a['contact_seconds'],force_shares=a['force_shares'],
      physical_failure=None if a['physical'] else row['failure'])
     rows.append(row)
    checks.append(dict(directory=str(run),n=len(records),partial=partial,physics_and_reset_audited=True))
    sources[str(path)]=sha(path)
  assert len(rows)==400 and [r['case_id'] for r in rows]==read(FIRST/'case_order.json');arms[m]=rows;audits[m]=checks
 for m in METHODS:
  for r,ref in zip(arms[m],arms['voi_v33']):assert r['case_id']==ref['case_id'] and r['backend_seed']==ref['backend_seed']
 master={}
 for m,rows in arms.items():
  s=pickup_stats(rows);s.update(strict_task_success=sum(r['task_success'] for r in rows),clean_task_success=sum(r['clean_task_success'] for r in rows),
   failure_counts=dict(Counter(r['physical_failure'] for r in rows if not r['physical'])),mean_view_frames=float(np.mean([r['view_frames'] for r in rows])),
   mean_view_moveit_calls=float(np.mean([r['moveit_calls'] for r in rows])))
  master[m]=s
 subgroups={key:{str(v):{m:pickup_stats([r for r in rows if r[key]==v]) for m,rows in arms.items()} for v in sorted({r[key] for r in arms['voi_v33']})} for key in GROUPS}
 pairs={};seed=271202;reps=40000
 for left,right in combinations(METHODS,2):
  a,b=arms[left],arms[right];common=[(x,y) for x,y in zip(a,b) if x['physical'] and y['physical']]
  both=[(x,y) for x,y in zip(a,b) if x['entered'] and y['entered']]
  def contact_pairs(selected):
   if not selected:return dict(n=0)
   x,y=zip(*selected)
   xx,yy=[[dict(case_id=r['case_id'],robot_occluder_contact=int(any(v.get('occluder',0)>0 for v in r['phase_contact_frames'].values()))) for r in group] for group in [x,y]]
   return dict(n=len(x),difference=comparison(xx,yy,['robot_occluder_contact'],seed,reps)['robot_occluder_contact'])
  pairs[left+'__'+right]=dict(left=left,right=right,pickup=comparison(a,b,['physical'],seed,reps)['physical'],
   strict=comparison(a,b,['task_success','clean_task_success'],seed,reps),common_success_time=joint_times(a,b,'physical',seed,reps),
   common_success_motion=comparison(*zip(*common),['observation_m','total_joint_rad'],seed,reps) if common else {},
   robot_occluder_contact=dict(all_cases=contact_pairs(list(zip(a,b))),both_entered=contact_pairs(both),common_success=contact_pairs(common)),
   left_only=[x['case_id'] for x,y in zip(a,b) if x['physical'] and not y['physical']],right_only=[x['case_id'] for x,y in zip(a,b) if y['physical'] and not x['physical']])
 contacts={m:{name:contact_summary(group) for name,group in [('all_cases',rows),('entered_execution',[r for r in rows if r['entered']]),('physical_success',[r for r in rows if r['physical']])]} for m,rows in arms.items()}
 funnel={m:{k:s[k] for k in ['n','entered','pickups','post_entry_loss','strict_task_success','clean_task_success']} for m,s in master.items()}
 summary=dict(total_trials=1600,cases_per_method=400,commit=reg['commit'],method_order=METHODS,master=master,subgroups=subgroups,
  scope='Four view-ranking strategies on the common v3.3 execution, candidate, stopping, recovery and camera-planning stack.',
  limitations=read(BASE/'fairness.json')['limitations'])
 validation=dict(valid=True,total_trials=1600,unique_cases_per_method=400,same_case_order_and_seeds=True,physics_and_reset_audited=True,
  runtime_hashes_unchanged=True,adapter_sha256=sha(Q.ADAPTER),audits=audits,audit_sha256=sources,
  analysis_sha256=sha(Path(__file__)),checked_utc=datetime.datetime.now(datetime.timezone.utc).isoformat())
 failures={m:[r for r in rows if not r['physical'] or not r['task_success']] for m,rows in arms.items()}
 for name,value in [('summary',summary),('cases',arms),('paired',pairs),('validation',validation),('execution_funnel',funnel),('failures',failures),('contacts',contacts)]:write(OUT/(name+'.json'),value)
 lines=['<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Four view strategies · Shared v3.3 backend</title>',
 '<style>body{font:17px/1.6 system-ui;max-width:1300px;margin:40px auto;padding:0 24px;color:#182d3a;background:#f5f8fa}h1,h2{line-height:1.2}table{border-collapse:collapse;background:white;display:block;overflow:auto;margin:18px 0}th,td{padding:10px 14px;border-bottom:1px solid #dce5ea;text-align:left;white-space:nowrap}th{background:#e3eef2}.note{padding:18px;background:#fff3d7;border-radius:8px}a{color:#125c9d}</style>',
 '<h1>Four view strategies · Shared v3.3 backend</h1><p>400 identical saved scenes per method · 1,600 attempts · Unchanged assets, labels and seeds.</p>',
 '<p class="note">All four groups share candidate generation, execution filtering, full-arm scoring, early stopping, recovery budgets and camera safety/planning. Only view ranking differs. Historical information scores are ported to this common stack; these are not the earlier full systems. Sequential runs on reused development scenes do not establish held-out generalization or repeated-run stability.</p>',
 '<h2>Physical pickup and successful-task efficiency</h2>',table(['Method','Pickups','Rate [95% Wilson]','Mean time (s)','Median (s)','P90 (s)','Camera path (m)','Joint motion (rad)','Entered','Post-entry failure'],[
 [NAMES[m],f'{s["pickups"]}/400',f'{100*s["rate"]:.2f}% [{100*s["wilson95"][0]:.2f}, {100*s["wilson95"][1]:.2f}]',fmt(s['mean_s']),fmt(s['median_s']),fmt(s['p90_s']),fmt(s['observation_m']),fmt(s['total_joint_rad']),s['entered'],s['post_entry_loss']] for m,s in master.items()]),
 '<p>Obstacle contact does not itself negate physical pickup. Time = search_time + grasp_time; time and motion above use each method’s own physical successes.</p>',
 '<h2>Task and contact audit</h2>',table(['Method','Strict task successes','Clean task successes','Cases with any extra contact','Mean frames','Mean camera-planning calls'],[
 [NAMES[m],s['strict_task_success'],s['clean_task_success'],contacts[m]['all_cases']['any_extra_contact'],fmt(s['mean_view_frames']),fmt(s['mean_view_moveit_calls'])] for m,s in master.items()]),
 '<p>Clean task success additionally excludes extra contacts across active phases. Contact comparisons separately report all cases, both methods entering execution, and common successes; lack of execution is not treated as evidence of better avoidance.</p>',
 '<h2>Same-scene paired comparisons</h2>',table(['Left − right','Pickup difference (pp)','Left-only / right-only','Common successes','Common-success time difference (s)'],[
 [NAMES[p['left']]+' − '+NAMES[p['right']],f'{100*p["pickup"]["delta"]:+.2f}',f'{len(p["left_only"])} / {len(p["right_only"])}',p['common_success_time']['n'],fmt(p['common_success_time']['difference']['delta']) if p['common_success_time']['difference'] else '—'] for p in pairs.values()]),
 '<p>Negative paired time means the left method was faster. Paired 95% bootstrap intervals and motion/contact results are included in paired.json.</p>']
 for key,groups in subgroups.items():
  lines += [f'<h2>{html.escape(GROUPS[key])}</h2>',table(['Group',*[NAMES[m] for m in METHODS]],[[v,*[f'{cells[m]["pickups"]}/{cells[m]["n"]} · {fmt(cells[m]["mean_s"])} s' for m in METHODS]] for v,cells in groups.items()])]
 lines+=['<h2>Evidence</h2><p>'+' · '.join(f'<a href="{n}.json">{n}</a>' for n in ['summary','paired','cases','failures','contacts','execution_funnel','validation'])+'</p>',
 '<p><a href="../../lizi_voi_v3_repro400_20261129/results/index.html">Independent v3.3 reproduction versus the teammate’s published aggregate report</a></p></html>']
 (OUT/'index.html').write_text('\n'.join(lines));print(json.dumps(summary,indent=2),flush=True)
if __name__=='__main__':main()
