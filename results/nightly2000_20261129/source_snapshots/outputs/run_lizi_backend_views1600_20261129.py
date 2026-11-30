"""Four registered view strategies with the identical teammate v3.3 execution stack.
The already-started unchanged v3.3 reproduction is arm one, never rerun here.
"""
from pathlib import Path
import argparse,datetime,fcntl,hashlib,importlib.util,json,os,signal,subprocess,sys,time,zipfile
MAIN=Path(__file__).resolve().parents[1]
ROOT=MAIN.parent/'active_grasp_lizi_voi_v3_repro_20261129'
BASE=MAIN/'outputs/lizi_backend_views1600_20261129'
FIRST=MAIN/'outputs/lizi_voi_v3_repro400_20261129'
ADAPTER=MAIN/'outputs/lizi_backend_view_adapter_20261129.py'
ANALYSIS=MAIN/'outputs/analyze_lizi_backend_views1600_20261129.py'
METHODS=['voi_v33','focused','geometry','region'];PORT='12640'
sys.path.insert(0,str(ROOT/'benchmarks/occlusion'))
from register_voi_v3_3_multi400 import schedule
from register_voi_multi400 import materialize_rows,check_assets
spec=importlib.util.spec_from_file_location('repro_helpers',MAIN/'outputs/run_lizi_voi_v3_repro400_20261129.py');R=importlib.util.module_from_spec(spec);spec.loader.exec_module(R)
read,write,sha,now=R.read,R.write,R.sha,R.now

def state(**v):
 write(BASE/'batch_status.json',dict(updated_utc=now(),runner_pid=os.getpid(),total_trials=1600,**v));print(json.dumps(v),flush=True)
def registration():return read(BASE/'registration.json')
def stages(m):return registration()['arms'][m]['stages']
def count_stage(m,st):
 count=0
 for p in sorted((BASE/m/st['name']).glob('attempt_*/completed_trials.txt')):count+=int(p.read_text())
 return count

def collect(m,st=None):
 if m=='voi_v33':return R.collect()
 rows=[]
 for stage in ([st] if st else stages(m)):
  expected=read(BASE/m/stage['name']/'experiment_plan.json')['trials'];got=[]
  for run in sorted((BASE/m/stage['name']).glob('attempt_*')):
   got.extend(dict(r,recording_directory=str(run),recording_global_trial=r['global_trial']) for r in R.available(run))
  assert [r['case_id'] for r in got]==[r['case_id'] for r in expected[:len(got)]]
  rows.extend(got)
 assert len({r['case_id'] for r in rows})==len(rows)
 if st is None:assert [r['case_id'] for r in rows]==read(FIRST/'case_order.json')[:len(rows)]
 return rows

def verify():
 R.verify();reg=registration()
 assert sha(ADAPTER)==reg['adapter_sha256']
 for m in METHODS[1:]:
  for st in stages(m):
   assert sha(BASE/m/st['name']/'experiment_plan.json')==st['plan_sha256']
   assert sha(BASE/m/st['name']/'protocol.json')==st['protocol_sha256']

def register():
 BASE.mkdir(parents=True,exist_ok=False)
 R.verify();suite=read(ROOT/'benchmarks/occlusion/multi400.json')
 preset=read(ROOT/'cfg/contact_regions/approach_repair.json')['runtime_overrides'];assets=check_assets()
 shared=schedule(suite,preset);arms={'voi_v33':dict(directory=str(FIRST),existing_run=True,stages=read(FIRST/'registration.json')['stages'])}
 for m in METHODS[1:]:
  arm=BASE/m;arm.mkdir();manifest=[]
  for name,original in shared.items():
   rows=[dict(r,view_scoring=m) for r in original]
   out=arm/name;materialize_rows(suite,assets,rows,out)
   protocol=read(out/'protocol.json');protocol['source_sha256'][os.path.relpath(ADAPTER,ROOT)]=sha(ADAPTER)
   for n,h in read(FIRST/'registration.json')['runtime_source_sha256'].items():
    if n.startswith('data/graspgen/checkpoints/'):protocol['source_sha256'][n]=h
   write(out/'protocol.json',protocol)
   with zipfile.ZipFile(out/'registered_source.zip','a',zipfile.ZIP_DEFLATED) as z:z.write(ADAPTER,'local_view_adapter.py')
   manifest.append(dict(name=name,n=50,plan_sha256=sha(out/'experiment_plan.json'),protocol_sha256=sha(out/'protocol.json')))
   a=read(FIRST/name/'experiment_plan.json')['trials'];b=read(out/'experiment_plan.json')['trials']
   for left,right in zip(a,b):assert {k for k in left.keys()|right.keys() if left.get(k)!=right.get(k)}=={'config','view_scoring'}
  arms[m]=dict(directory=str(arm),stages=manifest)
  write(arm/'status.json',dict(state='registered',completed=0,total=400))
 reg=dict(commit=R.COMMIT,branch='origin/lizi-voi-v3',checkout=str(ROOT),registered_utc=now(),total_trials=1600,
  method_order=METHODS,arms=arms,adapter_sha256=sha(ADAPTER),suite_sha256=sha(ROOT/'benchmarks/occlusion/multi400.json'),
  orchestration_sha256={str(Path(__file__)):sha(Path(__file__)),str(ANALYSIS):sha(ANALYSIS)},
  expected_results=['index.html','summary.json','paired.json','cases.json','validation.json','failures.json','execution_funnel.json','contacts.json'])
 write(BASE/'registration.json',reg)
 write(BASE/'fairness.json',dict(same_400_cases=True,same_order=True,same_seeds=True,same_assets_annotations=True,same_physics=True,
  identical_pinned_runtime=True,shared_execution=True,shared_early_stopping=True,shared_recovery_budget=True,
  shared_candidate_generation_filtering=True,shared_camera_safety=True,shared_lazy_planning=True,
  parameter_difference='Only view_scoring field. Keep internal method=focused, information=focused and observation_protocol=voi_g4 in every arm because those names gate non-scoring behavior.',
  view_difference='VOI v3.3 uses released mode-dependent ranking. Baselines replace only voi_view_order with the retained geometry/region/focused information score, descending with stable ties; no VOI motion/novelty/escape terms are added to baseline scores.',
  baseline_scope='Historical information scores ported to the common v3.3 control stack. These are not replays of historical full systems.',
  common_budgets='80 observations, common search/recovery limits, <=4 feasible camera-safety checks per decision; same stay-confirm and early-clearance conditions.',
  first_arm_scope='Unmodified branch reproduction; reused here once. No successful completed case is rerun.',
  limitations=['Sequential arms, no runtime randomization; asynchronous planning may vary.','400 cases are reused development data.','One run per strategy does not quantify repeated-run variance.','Published teammate v3.3 per-case raw results are absent; only aggregate reproduction comparison is available.'],
  primary='Physical pickup; obstacle contact alone does not negate pickup.',time='Own physical-success search_time+grasp_time plus common-success pairwise time and motion.',counts=read(FIRST/'fairness.json')['counts']))
 write(BASE/'notification_state.json',dict(last_reported_completed=0,reported_milestones=[],final_reported=False))
 verify();state(state='registered',completed_trials=read(FIRST/'batch_status.json').get('completed_trials',0))

def run_stage(m,st,resume,lock):
 verify();done=collect(m,st)
 if len(done)==50:return
 attempts=list((BASE/m/st['name']).glob('attempt_*'))
 if attempts and not resume:raise RuntimeError('Previous attempt retained; inspect infrastructure before --resume')
 out=BASE/m/st['name']/f'attempt_{len(attempts)+1:03d}'
 pending=read(BASE/m/st['name']/'experiment_plan.json')['trials'][len(done):]
 rows=[dict(r,global_trial=i,config=r['scene_id']+'.yaml') for i,r in enumerate(pending,1)]
 materialize_rows(read(ROOT/'benchmarks/occlusion/multi400.json'),check_assets(),rows,out)
 protocol=read(out/'protocol.json');protocol['source_sha256'][os.path.relpath(ADAPTER,ROOT)]=sha(ADAPTER)
 for n,h in read(FIRST/'registration.json')['runtime_source_sha256'].items():
  if n.startswith('data/graspgen/checkpoints/'):protocol['source_sha256'][n]=h
 write(out/'protocol.json',protocol)
 with zipfile.ZipFile(out/'registered_source.zip','a',zipfile.ZIP_DEFLATED) as z:z.write(ADAPTER,'local_view_adapter.py')
 original=read(BASE/m/st['name']/'protocol.json')['source_sha256']
 assert all(protocol['source_sha256'].get(n)==h for n,h in original.items() if not n.startswith('../') and not n.startswith('outputs/'))
 script=(ROOT/'scripts/part_grasp/run.sh').read_text().replace('PART_REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"',f'PART_REPO="{ROOT}"')
 script=script.replace('python "$PART_REPO/scripts/part_grasp/run_trials.py"',f'python "{ADAPTER}"');(out/'run.sh').write_text(script)
 completed_before=sum(count_stage(m,s) for s in stages(m) if s['name']<st['name'])+len(done)
 with (out/'run.log').open('x') as log:
  proc=subprocess.Popen(['bash',str(out/'run.sh'),str(out),PORT],cwd=ROOT,env=dict(os.environ,DISPLAY=':1',LIZI_VIEW_SCORING=m),stdout=log,stderr=subprocess.STDOUT,start_new_session=True,pass_fds=(lock.fileno(),))
  write(BASE/'supervisor.json',dict(runner_pid=os.getpid(),child_pid=proc.pid,method=m,stage=st['name'],attempt=str(out),updated_utc=now()))
  offset=0;last=-1;last_change=time.monotonic()
  try:
   while proc.poll() is None:
    p=out/'completed_trials.txt';local=int(p.read_text()) if p.exists() else 0;n=completed_before+local
    if n!=last:last=n;last_change=time.monotonic()
    write(BASE/m/'status.json',dict(state='running',completed=n,total=400,stage=st['name'],attempt=str(out),updated_utc=now()))
    state(state='running',method=m,stage=st['name'],attempt=str(out),completed_trials=400*METHODS.index(m)+n,seconds_since_progress=round(time.monotonic()-last_change,1))
    server=out/'server.log'
    if server.exists():
     with server.open('rb') as f:f.seek(offset);chunk=f.read();offset=max(0,f.tell()-80)
     if b'process has died' in chunk:raise RuntimeError('ROS process died; retained server.log')
    time.sleep(30)
  finally:R.stop(proc)
 if proc.returncode:raise RuntimeError(f'{m} attempt exited {proc.returncode}: {out}')
 verify();assert len(collect(m,st))==50
 write(BASE/m/st['name']/'status.json',dict(state='complete',completed=50,total=50,updated_utc=now()))

def main(args):
 if not (BASE/'registration.json').exists():register()
 with (BASE/'driver.lock').open('a') as lock:
  fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
  if args.prepare_only:return
  try:
   while True:
    first=read(FIRST/'batch_status.json');n=first.get('completed_trials',0)
    if first['state']=='complete':
     assert n==400 and read(FIRST/'source_restoration.json')['unchanged'];break
    if first['state']=='failed':raise RuntimeError('v3.3 prerequisite failed; inspect its preserved logs and resume it first')
    state(state='waiting_for_v33',method='voi_v33',completed_trials=n);time.sleep(30)
   for m in METHODS[1:]:
    for st in stages(m):run_stage(m,st,args.resume,lock)
    rows=collect(m);assert len(rows)==400;write(BASE/m/'trial_records.json',rows)
    write(BASE/m/'status.json',dict(state='complete',completed=400,total=400,pickups=sum(r['physical_success'] for r in rows),updated_utc=now()))
   state(state='simulations_complete',completed_trials=1600)
   with (BASE/'analysis.log').open('a') as log:subprocess.run([sys.executable,'-u',str(ANALYSIS)],cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,check=True)
   verify()
   for name in registration()['expected_results']:assert (BASE/'results'/name).is_file(),name
   state(state='complete',completed_trials=1600,analysis_complete=True)
  except BaseException as e:
   state(state='failed',completed_trials=read(FIRST/'batch_status.json').get('completed_trials',0)+sum(count_stage(m,s) for m in METHODS[1:] for s in stages(m)),error=repr(e));raise
  finally:
   try:verify();bad=[]
   except BaseException as e:bad=[repr(e)]
   write(BASE/'source_restoration.json',dict(restored=not bad,unchanged=not bad,no_source_installation=True,mismatches=bad,checked_utc=now()))
if __name__=='__main__':
 parser=argparse.ArgumentParser();parser.add_argument('--prepare-only',action='store_true');parser.add_argument('--resume',action='store_true')
 def interrupt(sig,frame):raise KeyboardInterrupt(f'signal {sig}')
 signal.signal(signal.SIGINT,interrupt);signal.signal(signal.SIGTERM,interrupt)
 main(parser.parse_args())
