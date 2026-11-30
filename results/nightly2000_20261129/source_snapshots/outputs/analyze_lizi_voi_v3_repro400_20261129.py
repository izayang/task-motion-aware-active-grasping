"""Offline audit of the pinned lizi-voi-v3 reproduction. Never launches timed trials."""
from pathlib import Path
from collections import Counter
import datetime,hashlib,html,importlib.util,json,sys
import numpy as np
MAIN=Path(__file__).resolve().parents[1]
ROOT=MAIN.parent/'active_grasp_lizi_voi_v3_repro_20261129'
BASE=MAIN/'outputs/lizi_voi_v3_repro400_20261129'
OUT=BASE/'results'
sys.path[:0]=[str(ROOT/'tools/reporting'),str(ROOT/'benchmarks/occlusion')]
from run_voi_multi400 import verified_rows
from report_voi_multi400 import extract,pickup_stats,comparison,joint_times,GROUPS
from summarize_voi_v3 import BINARY

def read(p):return json.loads(p.read_text())
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def write(p,v):
 p.parent.mkdir(parents=True,exist_ok=True);tmp=p.with_suffix(p.suffix+'.tmp')
 tmp.write_text(json.dumps(v,indent=2,ensure_ascii=False,allow_nan=False)+'\n');tmp.replace(p)
def fmt(v):return '—' if v is None else f'{v:.3f}'
def table(headers,rows):
 return '<table><thead><tr>'+''.join('<th>'+html.escape(str(v))+'</th>' for v in headers)+'</tr></thead><tbody>'+''.join('<tr>'+''.join('<td>'+html.escape(str(v))+'</td>' for v in row)+'</tr>' for row in rows)+'</tbody></table>'
def main():
 reg=read(BASE/'registration.json');OUT.mkdir(exist_ok=True)
 spec=importlib.util.spec_from_file_location('repro_supervisor',MAIN/'outputs/run_lizi_voi_v3_repro400_20261129.py')
 runner=importlib.util.module_from_spec(spec);spec.loader.exec_module(runner);runner.verify()
 raw=runner.collect();assert len(raw)==400
 rows=[];audits=[];files={};checks=[]
 for st in reg['stages']:
  for run in sorted((BASE/st['name']).glob('attempt_*')):
   records=runner.available(run)
   if not records:continue
   plan=read(run/'experiment_plan.json')['trials'];partial=len(records)<len(plan)
   a=verified_rows(run,partial=partial,paired=False)
   assert len(a)==len(records)
   for r,au in zip(records,a):
    row=extract(run,r,au)
    row.update(recording_directory=str(run),recording_global_trial=r['global_trial'],backend_seed=r['backend_seed'],
      execution_entry_s=au['milestones'].get('execution_entry_s'),phase_contact_frames=au['phase_contact_frames'],
      peak_normal_force_N=au['peak_normal_force_N'],contact_seconds=au['contact_seconds'],
      force_shares=au['force_shares'],validation_outcomes=au['validation_outcomes'],
      physical_failure=None if au['physical'] else row['failure'])
    rows.append(row);audits.append(au)
   af=run/('prefix_audit.json' if partial else 'strict_results.json')
   files[str(af)]=sha(af)
   checks.append(dict(directory=str(run),n=len(records),partial=partial,physics_audited=True,reset_audited=True,
      source_protocol_sha256=sha(run/'protocol.json'),compute=read(run/'compute.json')))
 assert [r['case_id'] for r in rows]==read(BASE/'case_order.json')
 for r,source in zip(rows,raw):assert bool(r['physical'])==source['physical_success']
 stats=pickup_stats(rows)
 stats.update(strict_task_success=sum(r['task_success'] for r in rows),clean_task_success=sum(r['clean_task_success'] for r in rows),
   part_success=sum(r['part_success'] for r in rows),failure_counts=dict(Counter(r['physical_failure'] for r in rows if not r['physical'])),
   all_attempt_mean_s=float(np.mean([r['task_s'] for r in rows])),
   mean_view_frames=float(np.mean([r['view_frames'] for r in rows])),mean_view_moveit_calls=float(np.mean([r['moveit_calls'] for r in rows])))
 subgroups={key:{str(v):pickup_stats([r for r in rows if r[key]==v]) for v in sorted({r[key] for r in rows})} for key in GROUPS}
 published=read(ROOT/'results/voi_v3_3_20261129/multi400/summary.json')
 pub=published['master']['voi_g4_v3_3']
 aggregate=dict(reference='Committed teammate v3.3 report',reference_sha256=sha(ROOT/'results/voi_v3_3_20261129/multi400/summary.json'),
   published=pub,reproduction=stats,deltas={k:stats[k]-pub[k] for k in ['pickups','rate','entered','post_entry_loss','mean_s','median_s','p90_s','observation_m','total_joint_rad']},
   per_case_repeat_agreement=None,reason='The branch does not include per-case v3.3 raw records. Aggregate closeness alone does not prove run-to-run stability.',
   published_strict=published['strict'].get('voi_g4_v3_3'),subgroups={})
 for key,groups in subgroups.items():
  aggregate['subgroups'][key]={v:dict(reproduction=s,published=published['subgroups'][key][v]['voi_g4_v3_3'],
    pickup_difference=s['pickups']-published['subgroups'][key][v]['voi_g4_v3_3']['pickups']) for v,s in groups.items()}
 history=read(ROOT/'results/github_views_new_backend400_20261126/cases.json');paired={};seed=271202;reps=40000
 for method in ['focused','geometry','region']:
  index={r['case_id']:r for r in history[method]};prior=[]
  for r in rows:
   b=index[r['case_id']];assert all(b[k]==r[k] for k in GROUPS)
   prior.append(dict(case_id=b['case_id'],physical=int(b['physical_success']),task_s=b['search_time_s']+b['grasp_time_s'],
      entered=b['accepted'],observation_m=b['observation_camera_m'],total_joint_rad=b['total_joint_rad']))
  common=[(a,b) for a,b in zip(rows,prior) if a['physical'] and b['physical']]
  paired[method]=dict(scope='Historical full-system comparison, not same-version reproducibility and not a view-only ablation.',
    baseline=pickup_stats(prior),pickup=comparison(rows,prior,['physical'],seed,reps)['physical'],
    common_success_time=joint_times(rows,prior,'physical',seed,reps),
    common_success_motion=comparison(*zip(*common),['observation_m','total_joint_rad'],seed,reps) if common else {},
    current_only=[a['case_id'] for a,b in zip(rows,prior) if a['physical'] and not b['physical']],
    historical_only=[a['case_id'] for a,b in zip(rows,prior) if b['physical'] and not a['physical']])
 def contacts(group):
  phases=sorted({p for r in group for p in r['phase_contact_frames']})
  return dict(n=len(group),any_extra_contact=sum(bool(r['phase_contact_frames']) for r in group),
    phases={p:{kind:dict(cases=sum(r['phase_contact_frames'].get(p,{}).get(kind,0)>0 for r in group),
      sampled_contact_s=sum(r['phase_contact_frames'].get(p,{}).get(kind,0) for r in group)/60) for kind in ['occluder','table','nonfinger_target']} for p in phases},
    peak_force_N={k:max((r['peak_normal_force_N'].get(k,0) for r in group),default=0) for k in ['occluder','table','nonfinger_target']})
 contact_stats={name:contacts(group) for name,group in [('all_cases',rows),('entered_execution',[r for r in rows if r['entered']]),('physical_success',[r for r in rows if r['physical']])]}
 summary=dict(method='VOI-TAMP v3.3 reproduction',commit=reg['commit'],n=400,primary=stats,subgroups=subgroups,
  runtime_complete=True,all_physical_records_audited=True,repeated_run_variance_estimated=False,
  limitations=read(BASE/'fairness.json')['limitations'])
 funnel=dict(attempted=400,entered=stats['entered'],physical_pickups=stats['pickups'],post_entry_loss=stats['post_entry_loss'],
  strict_task_success=stats['strict_task_success'],clean_task_success=stats['clean_task_success'],
  entry_time_mean_s=float(np.mean([r['execution_entry_s'] for r in rows if r['execution_entry_s'] is not None])),
  entry_definition='First actual executor event; task handoff timing retained separately in case records.')
 failures=[r for r in rows if not r['physical'] or not r['task_success']]
 validation=dict(valid=True,n=400,unique_cases=400,original_order=True,same_seeds_scenes_assets_annotations=True,
  unmodified_registered_branch=True,attempts=checks,audit_sha256=files,analysis_sha256=sha(Path(__file__)),
  checked_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),limitations=summary['limitations'])
 for name,value in [('summary',summary),('cases',rows),('failures',failures),('paired',paired),('published_comparison',aggregate),('contacts',contact_stats),('execution_funnel',funnel),('validation',validation)]:write(OUT/(name+'.json'),value)
 lines=['<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>VOI-TAMP v3.3 · 400-case reproduction</title>',
 '<style>body{font:17px/1.6 system-ui;max-width:1200px;margin:40px auto;padding:0 24px;color:#182d3a;background:#f5f8fa}h1,h2{line-height:1.2}table{border-collapse:collapse;background:white;display:block;overflow:auto;margin:18px 0}th,td{padding:10px 14px;border-bottom:1px solid #dce5ea;text-align:left;white-space:nowrap}th{background:#e3eef2}.note{padding:18px;background:#fff3d7;border-radius:8px}a{color:#125c9d}</style>',
 '<h1>VOI-TAMP v3.3 · 400-case reproduction</h1>',f'<p>Pinned <code>lizi-voi-v3@{reg["commit"][:12]}</code>. Original 400 scenes, original order and seeds; eight stages of 50, fresh ROS per stage.</p>',
 '<p class="note">This reproduces the full teammate system: view policy, stopping, candidate screening and execution planning. It is not a view-only ablation. One local run does not estimate repeated-run variance. Per-case v3.3 agreement is unavailable because the published branch contains aggregate results only.</p>',
 '<h2>Primary outcomes</h2>',table(['Metric','Published v3.3','This run','Difference'],[
 ['Physical pickup',f'{pub["pickups"]}/400',f'{stats["pickups"]}/400',f'{stats["pickups"]-pub["pickups"]:+d}'],
 ['Pickup rate',f'{100*pub["rate"]:.2f}%',f'{100*stats["rate"]:.2f}%',f'{100*(stats["rate"]-pub["rate"]):+.2f} pp'],
 *[[label,fmt(pub[k]),fmt(stats[k]),fmt(stats[k]-pub[k])] for k,label in [('mean_s','Own-success mean time (s)'),('median_s','Own-success median time (s)'),('p90_s','Own-success P90 time (s)'),('observation_m','Own-success camera path (m)'),('total_joint_rad','Own-success joint motion (rad)'),('entered','Entered execution'),('post_entry_loss','Failure after entry')]]]),
 f'<p>Pickup rate: {100*stats["rate"]:.2f}%; Wilson 95% interval [{100*stats["wilson95"][0]:.2f}%, {100*stats["wilson95"][1]:.2f}%]. Strict task success: {stats["strict_task_success"]}/400. Clean task success: {stats["clean_task_success"]}/400.</p>',
 '<p>Primary success means physical pickup. Obstacle contact alone does not negate pickup. Time is search_time + grasp_time on each method’s own successful cases.</p>',
 '<h2>Historical system comparisons</h2>',table(['Historical method','Pickups','Current only','Historical only','Common successes','Paired mean time difference (s)'],[
 [k,v['baseline']['pickups'],len(v['current_only']),len(v['historical_only']),v['common_success_time']['n'],fmt(v['common_success_time']['difference']['delta']) if v['common_success_time']['difference'] else '—'] for k,v in paired.items()]),
 '<p>Negative time difference means this run was faster on common successes. Historical runs use a different full system and were collected at a different time.</p>']
 for key,groups in subgroups.items():
  lines += [f'<h2>{html.escape(GROUPS[key])}</h2>',table(['Group','Cases','Published pickups','This run pickups','Own-success time (s)'],[[v,s['n'],published['subgroups'][key][v]['voi_g4_v3_3']['pickups'],s['pickups'],fmt(s['mean_s'])] for v,s in groups.items()])]
 lines+=['<h2>Failure reasons</h2>',table(['Reason','Count'],stats['failure_counts'].items()),'<h2>Contact audit</h2>',
 '<p>Contact outcomes are separate from pickup. Clean task success excludes extra contacts across all active phases. See contact data for all cases, entered execution and successful pickup subsets.</p>',
 '<h2>Download evidence</h2><p>'+ ' · '.join(f'<a href="{n}.json">{n}</a>' for n in ['summary','paired','published_comparison','execution_funnel','contacts','cases','failures','validation'])+'</p></html>']
 (OUT/'index.html').write_text('\n'.join(lines))
 print(json.dumps(summary,indent=2),flush=True)
if __name__=='__main__':main()
