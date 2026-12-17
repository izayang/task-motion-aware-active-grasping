"""Offline presentation only: render accepted 2000-case metrics, never simulate."""
from pathlib import Path
import json,html,hashlib,datetime,shutil
ROOT=Path(__file__).resolve().parents[1];BASE=ROOT/'outputs/lizi_score_current400_20261129';OUT=BASE/'results'
def read(name):return json.loads((OUT/(name+'.json')).read_text())
def fmt(v,n=3):return '—' if v is None else f'{v:.{n}f}'
def pct(v):return fmt(v*100,2)+'%'
def table(headers,rows):return '<div class="scroll"><table><thead><tr>'+''.join('<th>'+html.escape(str(h))+'</th>' for h in headers)+'</tr></thead><tbody>'+''.join('<tr>'+''.join('<td>'+html.escape(str(c))+'</td>' for c in row)+'</tr>' for row in rows)+'</tbody></table></div>'
def distr(s):return ' / '.join(fmt(s[k]) for k in ['mean','median','p90'])
def main():
 s=read('summary');p=read('paired');contacts=read('contacts');f=read('execution_funnel');v=read('validation');a=read('metric_acceptance');inventory=read('recording_inventory')
 assert v['valid'] and v['all_contract_items_verified'] and not a['missing'] and read('coverage_errors')==[]
 names={'voi_teammate':'VOI v3.3 + v3.3 backend','focused_teammate':'Focused + v3.3 backend','geometry_teammate':'Geometry NBV + v3.3 backend','region_teammate':'Region NBV + v3.3 backend','voi_current':'VOI v3.3 score + reference backend'}
 body='<h1>2000 trials across five configurations</h1><p>All groups use the same 400 scenes, order, seeds, models and labels. Success requires a stable lift, allowed contacts and any specified direction. Collisions are reported separately.</p>'
 body+='<nav><a href="#primary">Main results</a> · <a href="#paired">Matched task successes</a> · <a href="#all">All attempts</a> · <a href="#contacts">Contact</a> · <a href="#subgroups">Breakdown</a> · <a href="#audit">Validation and records</a></nav>'
 body+='<h2 id="primary">Strict task success (primary)</h2><p>Time and motion use strict successes within each group. Mean / Median / P90, Time includes search_time + grasp_time.</p>'
 body+=table(['Method','Strict success','Success rate [Wilson 95%]','Task time (s), mean / Median / P90','Camera travel (m), mean / Median / P90','Joint travel (rad), mean / Median / P90'],[[names[m],f'{x["successes"]}/{x["n"]}',f'{pct(x["rate"])} [{pct(x["wilson95"][0])}, {pct(x["wilson95"][1])}]',distr(x['own_success_distributions']['task_s']),distr(x['own_success_distributions']['observation_m']),distr(x['own_success_distributions']['total_joint_rad'])] for m,x in s['primary_table'].items()])
 body+='<h2>Outcome definitions</h2>'+table(['Method','Physical pickup','Part compliance','Strict task','Clean task','Pickup without task success','Mean pickup time / s'],[[names[m],x['outcomes']['physical']['successes'],x['outcomes']['part_success']['successes'],x['outcomes']['task_success']['successes'],x['outcomes']['clean_task_success']['successes'],x['outcomes']['physical']['successes']-x['outcomes']['task_success']['successes'],fmt(x['outcomes']['physical']['mean_s'])] for m,x in s['groups'].items()])
 body+='<p>All rates use 400 attempts. See summary.json for Wilson intervals and time distributions. In the final 30 frames (0.5 s), at least half the contact force on each finger must fall on the target region or its fingertip-scale surface boundary. Occasional cross-boundary contact is allowed.</p>'
 body+='<h2 id="paired">Paired scenes with strict success for both methods</h2><p>Differences are left minus right. Higher success and shorter times win. Pointwise 95% intervals use 40,000 paired scene bootstrap samples with seed 271202. Means from different success sets are not comparable here.</p>'
 rows=[]
 for x in p.values():
  rate=x['teammate_metrics']['task_success'];t=x['common_strict_task_success_time'];delta=t['difference']
  rows.append([names[x['left']]+' − '+names[x['right']],f'{100*rate["delta"]:+.2f} [{100*rate["ci95"][0]:+.2f}, {100*rate["ci95"][1]:+.2f}]',f'{rate["wins"]}/{rate["losses"]}/{rate["ties"]}',t['n'],fmt(t['left'])+' / '+fmt(t['right']),f'{delta["delta"]:+.3f} [{delta["ci95"][0]:+.3f}, {delta["ci95"][1]:+.3f}]',f'{delta["wins"]}/{delta["losses"]}/{delta["ties"]}'])
 body+=table(['Left − Right','Strict success difference / pp [95%]','Success wins/Losses/Ties','Shared strict successes N','Left / Right mean time (s)','Time difference / s [95%]','Time wins/Losses/Ties'],rows)
 body+='<p>See paired.json for shared pickup times, motion differences for both matched subsets, all attempts and paired failure counts. Earlier motion/contact measures use 5,000 resamples. Earlier binary and phase contact estimates use 10,000 resamples, distinct from 40,000 resamples.</p>'
 body+='<h2 id="all">Total time and observation cost</h2><p>Each group includes 400 attempts, including failures. Entries report the mean / Median / P90.MoveIt counts view planner calls under the original protocol.</p>'
 fields=['task_s','search_time','grasp_time','moves','moveit_calls','order_s','view_frames','observation_cm','drop']
 body+=table(['Method',*fields],[[names[m],*[distr(x['all_attempt_distributions'][k]) for k in fields]] for m,x in s['groups'].items()])
 body+='<h2>Execution and attrition</h2>'+table(['Method','Handoff','Execution entered','Start event','Joint movement','Physical pickup','Strict success','Pickup failure after entry','Strict failure after entry'],[[names[m],x['handed_to_executor'],x['actual_execution_entry'],x['arm_motion_start_event'],x['arm_motion_started'],x['pickups'],x['strict_task_successes'],x['failed_after_entry'],x['strict_failed_after_entry']] for m,x in f.items()])
 body+='<p>“Joint movement uses the seven measured joint displacements during active execution. Start events are counted separately. Raw displacement, sample counts and duration are retained.</p>'
 body+='<h2 id="contacts">Contact rates by denominator</h2><p>A run without execution cannot incur execution contact. Compare like denominators. Clean success excludes additional contacts, while the primary metric permits them.</p>'
 for x in contacts.values():
  body+='<h3>'+html.escape(names[x['left']]+' − '+names[x['right']])+'</h3>';rows=[]
  cohorts={**x['cohorts'],'common_strict_task_success':x['common_strict_task_success']}
  labels={'all_cases':'All cases','both_entered':'Both entered execution','common_success':'Shared pickups','common_strict_task_success':'Shared task successes'}
  for cohort,metrics in cohorts.items():
   for metric,y in metrics.items():rows.append([labels[cohort],metric,y['n'],fmt(y['current_mean'],4),fmt(y['original_mean'],4),fmt(y['current_minus_original'],4),str(y['paired_bootstrap95'])])
  body+=table(['Subset','Metric','Pair N','Left','Right','Left minus right','95% CI (5000 samples)'],rows)
 body+='<h3>Phase contacts / all cases, contacts / cases reaching this phase</h3>'
 body+=table(['Method','Stage','Contact / All','Contact / Reached','Non-finger contacts','Mean peak force (N) / Median / P90'],[[names[m],stage,f'{z["contact_episodes"]}/{z["all_attempts"]}',f'{z["contact_among_reached"]}/{z["reached_episodes"]}',z['nonfinger_contact_episodes'],distr(z['peak_force_n_among_contact'])] for m,x in s['groups'].items() for stage,z in x['stage_contacts'].items()])
 body+='<p>For penetration, contact duration, peak normal force, occluder displacement, per-finger force fractions and target disturbance, see cases.json / strict_audits.json, Distinguish no contact from a phase never reached.</p>'
 body+='<h2 id="subgroups">Object, part, occlusion and obstacle count</h2><p>Cells show strict successes / attempts, mean time over strict successes and raw pickups.</p>'
 for field,values in s['subgroups'].items():
  body+='<h3>'+html.escape(field)+'</h3>'+table(['Group',*names.values()],[[label,*[f'Strict {cells[m]["strict_task"]["successes"]}/{cells[m]["n"]}, {fmt(cells[m]["strict_task"]["mean_s"])} s, Physical {cells[m]["pickups"]}' for m in names]] for label,cells in values.items()])
 body+='<h2>Reconstruction coverage</h2>'+table(['Method','Mean initial','Mean final','Mean gain','Camera distance 0.25 / 0.5 / 0.75 / 1 m mean'],[[names[m],fmt(x['coverage']['initial_coverage']['mean'],4),fmt(x['coverage']['final_coverage']['mean'],4),fmt(x['coverage']['coverage_gain']['mean'],4),' / '.join(fmt(x['coverage_at_m'][str(b)]['mean'],4) for b in [.25,.5,.75,1.])] for m,x in s['groups'].items()])
 body+='<p>Coverage was computed for all 2,000 trials. The error list is empty. Per-frame curves and depth-to-pose alignment errors are retained.</p>'
 body+='<h2 id="audit">Validation, exceptions and original records</h2><p>All 2,000 trials remain. In case 264 (trial 327) the target rose only 0.074 mm by controller termination. A lift about 3.28 s later during recording does not count. The offline audit now uses the terminal physics step. No simulation, threshold, algorithm or evaluator changed.</p>'
 body+=table(['Method','Cases','Labeled depth frames','Physics frames','View decisions'],[[names[m],x['cases'],x['observation_frames'],x['physics_frames'],x['view_decisions']] for m,x in v['recording_counts'].items()])
 body+='<p>Metric checks passed'+str(sum(len(x) for x in a['checks'].values()))+' checks. See recording_inventory.json for sensor data, candidate evidence, scores, plans and physics paths. Empty lists mark frames without contact.</p><ul>'
 for file in sorted(OUT.glob('*.json')):body+=f'<li><a href="{file.name}">{file.name}</a></li>'
 for file in ['source_restoration.json','offline_analysis_revision_001.json','reporting_policy_amendment_20261130.json']:body+=f'<li><a href="../{file}">{file}</a></li>'
 body+='</ul><h2>Scope and historical reference</h2><p>The first four arms change view ranking on v3.3. The fifth ports the score to a backend with different feedback, candidates, stopping and planning. This is a system comparison on 400 development scenes, with one run per configuration per scene.</p><p>Earlier v3.3 report, pickups 326/400, Strict 322/400, mean pickup time 19.059 s. Replicated VOI on v3.3, pickups 317/400, Strict 315/400, Only aggregate historical results are available for comparison.</p>'
 body+='<details><summary>Definitions and resampling</summary><pre>'+html.escape(json.dumps(s['definitions'],ensure_ascii=False,indent=2))+'</pre></details>'
 page='<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width"><title>2000 trials · Audited task success and metrics</title><style>body{font:16px/1.65 system-ui;max-width:1600px;margin:30px auto;padding:24px;color:#17212b}h1,h2,h3{line-height:1.25}h2{margin-top:48px}nav{padding:14px;background:#eaf2f5}a{color:#145a86}.scroll{overflow-x:auto;margin:20px 0}table{border-collapse:collapse;width:100%;font-size:14px}th,td{padding:9px;border:1px solid #ccd5dd;text-align:left;white-space:nowrap}th{background:#eaf2f5}tbody tr:nth-child(even){background:#f7f9fa}pre{white-space:pre-wrap;overflow-wrap:anywhere}details{margin-top:32px}</style>'+body+'</html>'
 archive=BASE/'offline_revision_001'/'index.before_presentation_revision.html'
 if not archive.exists():shutil.copy2(OUT/'index.html',archive)
 (OUT/'index.html').write_text(page)
 receipt=dict(created_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),scope='presentation only, read accepted JSON metrics',source=str(Path(__file__)),source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),index_sha256=hashlib.sha256(page.encode()).hexdigest(),prior_index=str(archive),data_changed=False)
 (BASE/'offline_presentation_revision_001.json').write_text(json.dumps(receipt,indent=2)+'\n')
 print('STRICT PRIMARY REPORT RENDERED')
if __name__=='__main__':main()
