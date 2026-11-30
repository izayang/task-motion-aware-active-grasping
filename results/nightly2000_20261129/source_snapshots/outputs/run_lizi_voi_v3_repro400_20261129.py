"""Reproduce the pinned teammate v3.3 release on its original eight 50-case stages.
Only orchestration is local: branch algorithms, seeds, physics and schedule are unchanged.
No automatic retry of completed trials. --resume is for inspected infrastructure failures.
"""
from pathlib import Path
from collections import Counter
import argparse,copy,datetime,fcntl,hashlib,json,os,signal,subprocess,sys,time
MAIN=Path(__file__).resolve().parents[1]
ROOT=MAIN.parent/'active_grasp_lizi_voi_v3_repro_20261129'
BASE=MAIN/'outputs/lizi_voi_v3_repro400_20261129'
COMMIT='0084d3b54b0315eb3779449222ebe975baea7cfd'
PORT='12630'
ANALYSIS=MAIN/'outputs/analyze_lizi_voi_v3_repro400_20261129.py'
sys.path[:0]=[str(ROOT/'benchmarks/occlusion')]
import register_voi_v3_3_multi400 as released
from register_voi_multi400 import materialize_rows, check_assets

def read(p):return json.loads(p.read_text())
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def now():return datetime.datetime.now(datetime.timezone.utc).isoformat()
def write(p,v):
 p.parent.mkdir(parents=True,exist_ok=True);tmp=p.with_suffix(p.suffix+'.tmp')
 tmp.write_text(json.dumps(v,indent=2,ensure_ascii=False,allow_nan=False)+'\n');tmp.replace(p)
def state(**v):
 write(BASE/'batch_status.json',dict(updated_utc=now(),runner_pid=os.getpid(),total_trials=400,**v))
 print(json.dumps(v,ensure_ascii=False),flush=True)
def available(run):
 if not (run/'trial_records.json').exists():return []
 rows=read(run/'trial_records.json')
 meta=read(run/'state_recordings.json') if (run/'state_recordings.json').exists() else []
 assert len(rows)<=len(meta)+1,(run,len(rows),len(meta))
 # Completion is never silently discarded: controller records require flushed physics metadata.
 if len(rows)>len(meta):raise RuntimeError(f'Completed controller record lacks flushed physics metadata: {run}')
 assert [x['trial'] for x in meta[:len(rows)]]==list(range(len(rows)))
 plan=read(run/'experiment_plan.json')['trials']
 for i,(r,e) in enumerate(zip(rows,plan),1):
  assert r['global_trial']==i and all(r[k]==v for k,v in e.items()),(run,i)
 return rows

def collect(stage=None):
 rows=[]
 stages=read(BASE/'registration.json')['stages'] if stage is None else [stage]
 for st in stages:
  expected=read(BASE/st['name']/'experiment_plan.json')['trials'];got=[]
  for run in sorted((BASE/st['name']).glob('attempt_*')):
   got.extend(dict(r,recording_directory=str(run),recording_global_trial=r['global_trial']) for r in available(run))
  assert [r['case_id'] for r in got]==[r['case_id'] for r in expected[:len(got)]],st['name']
  rows.extend(got)
 ids=[r['case_id'] for r in rows];assert len(ids)==len(set(ids))
 if stage is None:assert ids==read(BASE/'case_order.json')[:len(ids)]
 return rows

def verify():
 reg=read(BASE/'registration.json')
 assert subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip()==COMMIT
 bad=[n for n,h in reg['runtime_source_sha256'].items() if not (ROOT/n).is_file() or sha(ROOT/n)!=h]
 assert not bad,bad
 for st in reg['stages']:
  assert sha(BASE/st['name']/'experiment_plan.json')==st['plan_sha256']
  assert sha(BASE/st['name']/'protocol.json')==st['protocol_sha256']
 assert sha(MAIN/'benchmarks/occlusion/multi400.json')==reg['suite_sha256']

def register():
 assert subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip()==COMMIT
 assert not subprocess.check_output(['git','status','--porcelain'],cwd=ROOT,text=True).strip()
 assert (ROOT/'benchmarks/occlusion/multi400.json').read_bytes()==(MAIN/'benchmarks/occlusion/multi400.json').read_bytes()
 released.register(BASE)
 reg=read(BASE/'registration.json');suite=read(ROOT/'benchmarks/occlusion/multi400.json')
 rows=[r for st in reg['stages'] for r in read(BASE/st['name']/'experiment_plan.json')['trials']]
 assert [r['case_id'] for r in rows]==[r['case_id'] for r in suite['trials']]
 preserved=['case_id','scene_id','backend_seed','object_id','target_index','part_task','part_task_name','allowed_parts','task','band','obstacle_count']
 for r,original in zip(rows,suite['trials']):
  assert all(r[k]==original[k] for k in preserved)
  assert r['observation_protocol']=='voi_g4' and r['voi_early_stop'] and r['approach_occluder_soft_rank']
  assert r['strict_audit'] and r['run_seed']==r['backend_seed']
 hashes={}
 for st in reg['stages']:
  hashes.update(read(BASE/st['name']/'protocol.json')['source_sha256'])
 for folder in ['launch','tools','scripts/contact_smoke','assets/franka','third_party']:
  for p in (ROOT/folder).rglob('*'):
   if p.is_file() and p.suffix in ('.py','.sh','.yaml','.launch','.urdf','.xacro','.pth','.so','.cpp','.h'):
    hashes[str(p.relative_to(ROOT))]=sha(p)
 hashes['cfg/local.sh']=sha(ROOT/'cfg/local.sh')
 reg.update(registered_utc=now(),branch='origin/lizi-voi-v3',commit=COMMIT,checkout=str(ROOT),total_trials=400,
  runtime_source_sha256=hashes,orchestration_sha256={str(Path(__file__)):sha(Path(__file__)),str(ANALYSIS):sha(ANALYSIS)},
  process_seed=suite['seed'],port=PORT,stage_size=50,gui=False,original_checkout=str(MAIN),
  main_head=subprocess.check_output(['git','rev-parse','HEAD'],cwd=MAIN,text=True).strip(),
  expected_results=['index.html','summary.json','paired.json','validation.json','failures.json','cases.json','execution_funnel.json','published_comparison.json','contacts.json'])
 write(BASE/'registration.json',reg)
 write(BASE/'case_order.json',[r['case_id'] for r in rows])
 old=read(MAIN/'outputs/github_views_new_backend400_20261126/focused/experiment_plan.json')['trials']
 differences={k:dict(focused=old[0].get(k),v33=rows[0].get(k)) for k in old[0].keys()|rows[0].keys() if old[0].get(k)!=rows[0].get(k) and k not in ('config','global_trial')}
 counts={k:dict(Counter(str(r[k]) for r in rows)) for k in ['object_id','band','obstacle_count']}
 assert counts['band']==dict(light=133,moderate=133,heavy=134)
 assert counts['obstacle_count']=={'2':200,'3':200}
 assert set(counts['object_id'].values())=={80}
 tasks=Counter((r['object_id'],r['part_task']) for r in rows);assert len(tasks)==10 and set(tasks.values())=={40}
 changed=subprocess.check_output(['git','diff','--name-only','3bc7cfc',COMMIT,'--','src','runtime','scripts/part_grasp','cfg','benchmarks/occlusion'],cwd=ROOT,text=True).splitlines()
 write(BASE/'fairness.json',dict(same_fixture_assets_annotations=True,same_case_order=True,same_case_seeds=True,counts=counts,
  task_counts={a+'/'+b:n for (a,b),n in tasks.items()},preserved_fields=preserved,
  configuration='Unmodified released register_voi_v3_3_multi400.schedule and materialize_rows; 8x50 stages, fresh ROS, GUI false, full strict recording.',
  differences_vs_prior_focused=differences,changed_files_vs_prior_focused=changed,
  scope='Full VOI-TAMP v3.3 system reproduction. View selection, stopping, candidate screening, full-arm scoring and IK repair differ; not a view-only ablation.',
  primary='Physical pickup; obstacle contact alone is not failure.',secondary='Strict part/direction success and clean task success using branch released offline audit.',
  time='Own physical-success search_time+grasp_time; historical focused common-success paired time also reported.',
  limitations=['One new 400-case run does not estimate repeated-run variance.','Teammate v3.3 public repository contains aggregate summaries, not its per-case raw records; aggregate replication can be checked but per-case repeat agreement cannot be computed without those records.','Historical focused per-case pairing is a system comparison, not same-version repeatability.','The shared 400-case benchmark is reused development data.','Async MoveIt planning and hardware/runtime differences can affect timings and outcomes.']))
 write(BASE/'notification_state.json',dict(last_reported_completed=0,reported_milestones=[],final_reported=False))
 verify();state(state='registered',completed_trials=0)

def stop(proc):
 if proc.poll() is not None:return
 os.killpg(proc.pid,signal.SIGINT)
 try:proc.wait(timeout=40)
 except subprocess.TimeoutExpired:
  os.killpg(proc.pid,signal.SIGTERM)
  try:proc.wait(timeout=15)
  except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()

def run_stage(st,resume):
 verify();done=collect(st)
 if len(done)==st['n']:return
 previous=list((BASE/st['name']).glob('attempt_*'))
 if previous and not resume:raise RuntimeError('Previous attempt retained; inspect error before --resume')
 pending=read(BASE/st['name']/'experiment_plan.json')['trials'][len(done):]
 rows=[dict(r,global_trial=i,config=r['scene_id']+'.yaml') for i,r in enumerate(pending,1)]
 out=BASE/st['name']/f'attempt_{len(previous)+1:03d}'
 materialize_rows(read(ROOT/'benchmarks/occlusion/multi400.json'),check_assets(),rows,out)
 old=read(BASE/st['name']/'protocol.json')['source_sha256'];new=read(out/'protocol.json')['source_sha256']
 assert all(new.get(n)==h for n,h in old.items() if not n.startswith(('../','outputs/')))
 with (out/'run.log').open('x') as log:
  proc=subprocess.Popen(['bash',str(ROOT/'scripts/part_grasp/run.sh'),str(out),PORT],cwd=ROOT,env=dict(os.environ,DISPLAY=':1'),stdout=log,stderr=subprocess.STDOUT,start_new_session=True,pass_fds=(LOCK.fileno(),))
  write(BASE/'supervisor.json',dict(runner_pid=os.getpid(),child_pid=proc.pid,stage=st['name'],attempt=str(out),updated_utc=now()))
  offset=0;last_n=-1;last_change=time.monotonic()
  try:
   while proc.poll() is None:
    count_path=out/'completed_trials.txt'
    local_n=int(count_path.read_text()) if count_path.exists() else 0
    n=sum(s['n'] for s in read(BASE/'registration.json')['stages'] if s['name']<st['name'])+len(done)+local_n
    if n!=last_n:last_n=n;last_change=time.monotonic()
    state(state='running',stage=st['name'],attempt=str(out),completed_trials=n,seconds_since_progress=round(time.monotonic()-last_change,1))
    write(BASE/st['name']/'status.json',dict(status='running',completed=len(done)+local_n,total=st['n'],updated_utc=now()))
    server=out/'server.log'
    if server.exists():
     with server.open('rb') as f:f.seek(offset);chunk=f.read();offset=max(0,f.tell()-80)
     if b'process has died' in chunk:raise RuntimeError('ROS process died; inspect retained server.log')
    time.sleep(30)
  finally:stop(proc)
 if proc.returncode:raise RuntimeError(f'Attempt exited {proc.returncode}: {out}')
 verify();completed=collect(st);assert len(completed)==st['n']
 write(BASE/st['name']/'status.json',dict(status='complete',completed=st['n'],total=st['n'],pickups=sum(r['physical_success'] for r in completed),updated_utc=now()))
 write(BASE/st['name']/'trial_records.json',completed)

def main(args):
 global LOCK
 if not (BASE/'registration.json').exists():register()
 with (BASE/'driver.lock').open('a') as LOCK:
  fcntl.flock(LOCK,fcntl.LOCK_EX|fcntl.LOCK_NB)
  try:
   verify()
   if args.prepare_only:return
   for st in read(BASE/'registration.json')['stages']:run_stage(st,args.resume)
   records=collect();assert len(records)==400;write(BASE/'trial_records.json',records)
   state(state='simulations_complete',completed_trials=400)
   with (BASE/'analysis.log').open('a') as log:subprocess.run([sys.executable,'-u',str(ANALYSIS)],cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,check=True)
   for name in read(BASE/'registration.json')['expected_results']:assert (BASE/'results'/name).is_file(),name
   verify();state(state='complete',completed_trials=400,analysis_complete=True)
  except BaseException as e:
   state(state='failed',completed_trials=len(collect()),error=repr(e));raise
  finally:
   try:verify();bad=[]
   except BaseException as e:bad=[repr(e)]
   write(BASE/'source_restoration.json',dict(restored=not bad,unchanged=not bad,no_source_installation=True,isolated_checkout=True,mismatches=bad,checked_utc=now()))

if __name__=='__main__':
 parser=argparse.ArgumentParser();parser.add_argument('--resume',action='store_true');parser.add_argument('--prepare-only',action='store_true')
 def interrupt(sig,frame):raise KeyboardInterrupt(f'signal {sig}')
 signal.signal(signal.SIGINT,interrupt);signal.signal(signal.SIGTERM,interrupt)
 main(parser.parse_args())
