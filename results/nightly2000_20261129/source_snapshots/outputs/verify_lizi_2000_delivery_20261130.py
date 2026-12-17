"""Independent artifact/count/source verification after offline analysis; no simulations."""
from pathlib import Path
from itertools import combinations
from collections import Counter
from html.parser import HTMLParser
import hashlib,json,math,statistics,datetime,importlib.util
ROOT=Path(__file__).resolve().parents[1];BASE=ROOT/'outputs/lizi_score_current400_20261129';OUT=BASE/'results'
def read(p):return json.loads(p.read_text())
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def close(a,b):assert math.isclose(a,b,rel_tol=1e-10,abs_tol=1e-10),(a,b)
def main():
 required=['index.html','summary.json','paired.json','contacts.json','execution_funnel.json','validation.json','failures.json','cases.json','coverage_errors.json','view_decisions.json','recording_inventory.json','strict_audits.json','metric_acceptance.json','outcome_boundary_discrepancies.json']
 assert all((OUT/n).is_file() and (OUT/n).stat().st_size for n in required)
 s=read(OUT/'summary.json');cases=read(OUT/'cases.json');p=read(OUT/'paired.json');c=read(OUT/'contacts.json');v=read(OUT/'validation.json');f=read(OUT/'execution_funnel.json');audit=read(OUT/'strict_audits.json');fails=read(OUT/'failures.json');acceptance=read(OUT/'metric_acceptance.json')
 order=read(BASE/'case_order.json');fixture=read(ROOT/'benchmarks/occlusion/multi400.json')['trials'];assert order==[r['case_id'] for r in fixture]
 assert len(cases)==5 and sum(map(len,cases.values()))==2000
 rawpaths={'voi_teammate':ROOT/'outputs/lizi_voi_v3_repro400_20261129/trial_records.json','voi_current':BASE/'trial_records.json'}
 rawpaths.update({m+'_teammate':ROOT/f'outputs/lizi_backend_views1600_20261129/{m}/trial_records.json' for m in ['focused','geometry','region']})
 totals={}
 for method,rows in cases.items():
  raw=read(rawpaths[method]);assert len(rows)==len(raw)==400 and [r['case_id'] for r in rows]==[r['case_id'] for r in raw]==order
  assert len(set(order))==400 and Counter(r['object_id'] for r in rows)==Counter({r['object_id']:80 for r in rows})
  assert sorted(Counter(r['part_label'] for r in rows).values())==[40]*10
  assert sorted(Counter(r['band'] for r in rows).values())==[133,133,134] and Counter(r['obstacle_count'] for r in rows)=={2:200,3:200}
  assert [r['backend_seed'] for r in rows]==[r['backend_seed'] for r in cases['voi_teammate']]
  for r,original,a in zip(rows,raw,audit[method]):
   assert r['case_id']==a['case_id'] and r['physical']==original['physical_success']==a['physical']
   assert r['task_success']==a['task_success'] and r['task_success']<=r['part_success']<=r['physical']
   assert r['clean_task_success']<=r['task_success'] and (r['failure'] is None)==bool(r['task_success'])
   shares=a['force_shares'];part=bool(r['physical'] and shares is not None and all(shares[str(finger)]>=.5 for finger in [9,10]))
   assert bool(r['part_success'])==part
   direction=original['task'];angle=a['angle_deg']
   direction_ok=direction=='unconstrained' or (angle is not None and ((direction=='top' and angle<=30) or (direction=='side' and 60<=angle<=120)))
   assert bool(r['task_success'])==bool(part and direction_ok)
   assert bool(r['clean_task_success'])==bool(r['task_success'] and not a['phase_contact_frames'])
   if method=='voi_current':assert r['moveit_calls']==sum(bool(p['moveit_called']) for d in original['path_decisions'] for p in d['paths'])
   close(r['task_s'],original['official']['search_time']+original['official'].get('grasp_time',0))
   for key in ['initial_coverage','final_coverage','coverage_gain','coverage_at_m','coverage_curve','maximum_depth_pose_alignment_s']:assert key in r
   assert 0<=r['initial_coverage']<=r['final_coverage']<=1
   curve=r['coverage_curve']['coverage'];assert len(curve)==r['view_frames'] and all(a<=b for a,b in zip(curve,curve[1:]))
  for outcome in ['physical','task_success','part_success','clean_task_success']:
   good=[r for r in rows if r[outcome]];stat=s['groups'][method]['outcomes'][outcome];assert stat['successes']==len(good) and stat['n']==400
   close(stat['rate'],len(good)/400);close(stat['mean_s'],statistics.mean(r['task_s'] for r in good));close(stat['median_s'],statistics.median(r['task_s'] for r in good))
   z=1.959963984540054;rate=len(good)/400;center=(rate+z*z/800)/(1+z*z/400);radius=z*math.sqrt(rate*(1-rate)/400+z*z/(4*400**2))/(1+z*z/400)
   close(stat['wilson95'][0],center-radius);close(stat['wilson95'][1],center+radius)
   for field in ['observation_m','total_joint_rad','observation_camera_m','observation_joint_rad','execution_joint_rad']:
    d=stat['own_success_distributions'][field];assert d['n']==len(good);close(d['mean'],statistics.mean(r[field] for r in good))
  assert len(fails[method])==400-s['primary_table'][method]['successes']
  assert f[method]['arm_motion_started']==sum(r['entered'] and r['execution_joint_rad']>0 for r in rows)
  totals[method]=dict(physical=sum(r['physical'] for r in rows),strict=sum(r['task_success'] for r in rows),strict_mean_s=s['primary_table'][method]['mean_s'])
 assert s['primary_outcome']=='task_success' and s['total_nightly_trials']==2000
 assert len(p)==len(c)==10
 for left,right in combinations(cases,2):
  key=left+'__'+right;pair=p[key]
  for metric in ['physical','task_success','part_success','clean_task_success']:
   x=pair['teammate_metrics'][metric];diff=[a[metric]-b[metric] for a,b in zip(cases[left],cases[right])]
   close(x['delta'],statistics.mean(diff));assert (x['wins'],x['losses'],x['ties'])==(sum(d>0 for d in diff),sum(d<0 for d in diff),sum(d==0 for d in diff))
  for outcome,timekey in [('physical','common_physical_success_time'),('task_success','common_strict_task_success_time')]:
   selected=[(a,b) for a,b in zip(cases[left],cases[right]) if a[outcome] and b[outcome]];t=pair[timekey];assert t['n']==len(selected)
   close(t['left'],statistics.mean(a['task_s'] for a,b in selected));close(t['right'],statistics.mean(b['task_s'] for a,b in selected))
   assert sum(t['difference'][k] for k in ['wins','losses','ties'])==len(selected)
  counts=dict(all_cases=400,both_entered=sum(a['entered'] and b['entered'] for a,b in zip(cases[left],cases[right])),common_success=pair['common_physical_success_time']['n'])
  assert all(x['n']==counts[cohort] for cohort,metrics in c[key]['cohorts'].items() for x in metrics.values())
  assert all(x['n']==pair['common_strict_task_success_time']['n'] for x in c[key]['common_strict_task_success'].values())
 assert read(OUT/'coverage_errors.json')==[] and not acceptance['missing'] and all(all(x.values()) for x in acceptance['checks'].values())
 assert v['valid'] and v['all_contract_items_verified']
 mismatch=read(OUT/'outcome_boundary_discrepancies.json');assert len(mismatch)==1 and mismatch[0]['case_id']==264 and not mismatch[0]['audit_snapshot_physical'] and mismatch[0]['recording_tail_physical']
 assert not next(r for r in cases['voi_current'] if r['case_id']==264)['task_success']
 class Links(HTMLParser):
  def __init__(self):super().__init__();self.hrefs=[]
  def handle_starttag(self,tag,attrs):
   if tag=='a':self.hrefs.extend(v for k,v in attrs if k=='href')
 parser=Links();page=(OUT/'index.html').read_text();parser.feed(page)
 assert 'Strict task success (primary)' in page and page.index('Strict task success (primary)')<page.index('Outcome definitions')
 assert all((OUT/h).exists() for h in parser.hrefs if not h.startswith('#'))
 spec=importlib.util.spec_from_file_location('source_verifier',ROOT/'outputs/run_lizi_score_current400_20261129.py');module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module);module.verify()
 restoration=read(BASE/'source_restoration.json');assert restoration['unchanged']
 revision=read(BASE/'offline_analysis_revision_001.json');assert all(sha(Path(k))==h for k,h in revision['revision_source_sha256'].items())
 assert sha(ROOT/'outputs/analyze_lizi_score_current400_20261129.py')==revision['old_sha256']
 receipt=dict(valid=True,verified_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),total_simulations=2000,groups=totals,independent_count_time_rate_Wilson_and_cohort_checks=True,all_original_source_hashes_unchanged=True,metric_contract_items=sum(len(x) for x in acceptance['checks'].values()),html_links_valid=True,original_failure_preserved=True,simulations_rerun=0,files={n:sha(OUT/n) for n in required},verifier_sha256=sha(Path(__file__)))
 (OUT/'delivery_validation.json').write_text(json.dumps(receipt,indent=2)+'\n');print(json.dumps(receipt,indent=2))
if __name__=='__main__':main()
