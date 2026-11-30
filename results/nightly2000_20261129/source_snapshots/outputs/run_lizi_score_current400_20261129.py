"""Queue one view-only port after all registered teammate-backend 1600 work.
No source installation. No completed case rerun; inspected failures use --resume.
"""
from pathlib import Path
import argparse,copy,datetime,fcntl,hashlib,json,os,signal,subprocess,sys,time,zipfile
import xml.etree.ElementTree as ET
ROOT=Path(__file__).resolve().parents[1]
BASE=ROOT/'outputs/lizi_score_current400_20261129'
PREVIOUS=ROOT/'outputs/lizi_backend_views1600_20261129'
PACKAGE=ROOT/'outputs/lizi_score_on_current_20261129'
ADAPTER=ROOT/'outputs/lizi_score_current_adapter_20261129.py'
ANALYSIS=ROOT/'outputs/analyze_lizi_score_current400_20261129.py'
TESTS=ROOT/'outputs/check_lizi_score_current_20261129.py'
HEAD='3bc7cfcd273dab02629aeff19af9e4326e5ee7fd'
PORT='12650'
def read(p):return json.loads(p.read_text())
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def now():return datetime.datetime.now(datetime.timezone.utc).isoformat()
def write(p,x):
    p.parent.mkdir(parents=True,exist_ok=True);tmp=p.with_suffix(p.suffix+'.tmp')
    tmp.write_text(json.dumps(x,indent=2,ensure_ascii=False,allow_nan=False)+'\n');tmp.replace(p)
def state(**x):
    write(BASE/'batch_status.json',dict(updated_utc=now(),runner_pid=os.getpid(),total_trials=400,total_nightly_trials=2000,**x))
    print(json.dumps(x),flush=True)
def verify():
    reg=read(BASE/'registration.json')
    assert subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip()==HEAD
    bad=[n for n,h in reg['source_sha256'].items() if not (ROOT/n).is_file() or sha(ROOT/n)!=h]
    assert not bad,bad
    if reg.get('prepared'):
        assert sha(BASE/'registered/experiment_plan.json')==reg['plan_sha256']
        assert sha(BASE/'registered/environment.launch')==reg['launch_sha256']
def register():
    assert subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip()==HEAD
    assert not subprocess.check_output(['git','status','--porcelain'],cwd=ROOT,text=True).strip()
    paths=[ROOT/n for n in subprocess.check_output(['git','ls-files','src','runtime','scripts','launch','tools','cfg','benchmarks/occlusion'],cwd=ROOT,text=True).splitlines()]
    paths += [Path(__file__),ADAPTER,ANALYSIS,TESTS]+list(PACKAGE.glob('*.py'))+list(PACKAGE.glob('*.json'))
    paths += [ROOT/'outputs'/n for n in ['analyze_all_coupled_ablations_20261125.py','analyze_obstacle_ablation_20261124.py','view_mechanism_metrics_20261124.py','analyze_backend_execution400_20261128.py']]
    paths += [ROOT/'outputs/view_comparison_20261124_metrics.json']
    paths += [ROOT/'cfg/local.sh'] if (ROOT/'cfg/local.sh').exists() else []
    hashes={str(p.relative_to(ROOT)):sha(p) for p in paths if p.is_file()}
    for n,h in read(PACKAGE/'metric_contract.json')['source_sha256'].items():
        assert sha(Path(n))==h;hashes[os.path.relpath(n,ROOT)]=h
    fixture=read(ROOT/'benchmarks/occlusion/multi400.json');order=[r['case_id'] for r in fixture['trials']]
    assert len(order)==len(set(order))==400
    write(BASE/'case_order.json',order)
    write(BASE/'registration.json',dict(registered_utc=now(),prepared=False,head=HEAD,total_trials=400,
        teammate_score_commit='0084d3b54b0315eb3779449222ebe975baea7cfd',source_sha256=hashes,
        prerequisite=str(PREVIOUS),port=PORT,suite_sha256=sha(ROOT/'benchmarks/occlusion/multi400.json'),
        expected_results=['index.html','summary.json','paired.json','contacts.json','execution_funnel.json','validation.json','failures.json','cases.json','coverage_errors.json','view_decisions.json','recording_inventory.json']))
    write(BASE/'fairness.json',dict(same_original_400_cases_order_seeds_assets_annotations=True,
        unchanged_current_candidate_generation=True,unchanged_current_execution=True,
        unchanged_current_stop_and_quality_history_part_gates=True,
        unchanged_current_observation_safety_and_exhaustive_path_planning=True,
        unchanged_obstacle_sizes_and_physics=True,no_source_installation=True,
        view_scoring='Pinned teammate VOI v3.3 A/B/C1/C2 utilities, including motion, novelty, shadow, contact verification and six midpoint refinements. Replace current final view score, including its motion/corridor terms, without adding these twice.',
        feedback_bridge='Current blocked_until mapped to rejected tracks/approach axes; current bounded recovery state mapped to the VOI recovery indicator. No teammate rejection, recovery-budget or early-stop mechanism is installed.',
        candidates_and_maps='Score sees current candidate priorities, compatible contact hypotheses, measured maps, and current camera IK results. Generation and actual planning/execution are unchanged.',
        stage_schedule='One 400-case current-backend run with fresh ROS; a failure resumes only the remaining prefix in a new attempt. Teammate-backend groups use their released eight 50-case stages.',
        primary='Physical pickup; incidental obstacle contact does not negate pickup.',
        time='Own physical-success search_time+grasp_time and common-success paired time/motion.',
        comparisons=['New VOI/current versus previously completed focused/current: same current backend, different scoring, historical sequential comparison.',
                     'New VOI/current versus VOI/teammate in preceding 1600: shared scoring rules, backend and available feedback/candidates/stopping/planning differ. Not a single executor-function ablation.'],
        limitations=['Reused development cases, not held-out validation.','One run does not estimate repeated-run variance.','Read-only feedback bridge makes this an explicit score port, not an unmodified teammate system.','Sequential runtime and stage schedules differ; do not attribute every timing difference to one algorithm component.']))
    write(BASE/'notification_state.json',dict(last_reported_completed=0,reported_milestones=[],final_reported=False))
    state(state='registered_waiting',completed_trials=0)
def prepare():
    verify();reg=read(BASE/'registration.json')
    if reg.get('prepared'):return
    with (BASE/'preflight.log').open('a') as log:
        subprocess.run(['bash','-c','source tools/env.sh\npython '+str(TESTS)],cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,check=True)
        subprocess.run(['bash','-c','source tools/env.sh\npython benchmarks/occlusion/prepare.py --suite multi400 --method focused --output '+str(BASE/'registered')],cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,check=True)
    out=BASE/'registered';plan=read(out/'experiment_plan.json')
    historical=read(ROOT/'outputs/github_views_new_backend400_20261126/focused/experiment_plan.json')['trials']
    for a,b in zip(plan['trials'],historical):
        assert {k for k in a.keys()|b.keys() if a.get(k)!=b.get(k)}<={'config'}
        a['view_scoring']='teammate_voi_v33_on_current'
    assert [r['case_id'] for r in plan['trials']]==read(BASE/'case_order.json')
    plan['experiment']='Teammate v3.3 view scoring / current execution backend / original paired 400'
    write(out/'experiment_plan.json',plan)
    launch=ET.parse(out/'environment.launch')
    for param in launch.iter('param'):
        if param.get('name')=='gui':param.set('value','false')
    launch.write(out/'environment.launch',encoding='utf-8',xml_declaration=True)
    verify()
    protocol=read(out/'protocol.json');hashes=reg['source_sha256']
    hashes.update({n:sha(ROOT/n) for n in protocol['source_sha256'] if not n.startswith(str(out.relative_to(ROOT))+'/')})
    hashes.update({str(p.relative_to(ROOT)):sha(p) for p in (out/'assets').rglob('*') if p.is_file()})
    hashes.update({os.path.relpath(r['config'],ROOT):sha(Path(r['config'])) for r in plan['trials']})
    for directory in ['third_party/robot_helpers','third_party/trac_ik','third_party/vgn','assets/franka']:
        for p in (ROOT/directory).rglob('*'):
            if p.is_file() and p.suffix in ('.py','.so','.urdf','.xacro','.yaml','.cpp','.h'):
                hashes[str(p.relative_to(ROOT))]=sha(p)
    # Checkpoint checks deferred until no timed prerequisite simulation runs.
    expected=read(ROOT/'outputs/lizi_voi_v3_repro400_20261129/registration.json')['runtime_source_sha256']
    for n,h in expected.items():
        if n.startswith('data/graspgen/checkpoints/'):
            assert sha(ROOT/n)==h;hashes[n]=h
    reg.update(prepared=True,prepared_utc=now(),source_sha256=hashes,plan_sha256=sha(out/'experiment_plan.json'),launch_sha256=sha(out/'environment.launch'))
    write(BASE/'registration.json',reg)
    write(out/'protocol.json',dict(source_sha256=hashes,plan_sha256=reg['plan_sha256']))
    with zipfile.ZipFile(BASE/'registered_source.zip','w',zipfile.ZIP_DEFLATED) as z:
        for n in sorted(hashes):
            if not n.endswith('.pth'):z.write(ROOT/n,n)
        for p in (ROOT/'benchmarks/occlusion/annotations').iterdir():z.write(p,'data/contact_regions/annotations/'+p.name)
    verify()
def collect():
    rows=[]
    for run in sorted(BASE.glob('attempt_*')):
        if not (run/'trial_records.json').exists():continue
        raw=read(run/'trial_records.json');meta=read(run/'state_recordings.json')
        assert len(meta)>=len(raw) and [r['trial'] for r in meta[:len(raw)]]==list(range(len(raw)))
        plan=read(run/'experiment_plan.json')['trials']
        for r,p in zip(raw,plan):
            assert all(r.get(k)==v for k,v in p.items())
            rows.append(dict(r,recording_directory=str(run),recording_global_trial=r['global_trial'],global_trial=r['registered_global_trial']))
    assert [r['case_id'] for r in rows]==read(BASE/'case_order.json')[:len(rows)]
    assert len({r['case_id'] for r in rows})==len(rows)
    return rows
def stop(proc):
    if proc.poll() is not None:return
    os.killpg(proc.pid,signal.SIGINT)
    try:proc.wait(timeout=40)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid,signal.SIGTERM)
        try:proc.wait(timeout=15)
        except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
def run(resume,lock):
    verify();done=collect()
    if len(done)==400:return
    attempts=list(BASE.glob('attempt_*'))
    if attempts and not resume:raise RuntimeError('Inspect preserved failure before --resume')
    out=BASE/f'attempt_{len(attempts)+1:03d}';out.mkdir()
    plan=read(BASE/'registered/experiment_plan.json');plan['trials']=plan['trials'][len(done):]
    for i,r in enumerate(plan['trials'],1):r['registered_global_trial']=r['global_trial'];r['global_trial']=i
    plan['planned_trials']=len(plan['trials']);write(out/'experiment_plan.json',plan)
    (out/'environment.launch').write_bytes((BASE/'registered/environment.launch').read_bytes())
    reg=read(BASE/'registration.json');write(out/'protocol.json',dict(source_sha256=reg['source_sha256'],plan_sha256=sha(out/'experiment_plan.json')))
    (out/'registered_source.zip').symlink_to(BASE/'registered_source.zip')
    script=(ROOT/'scripts/part_grasp/run.sh').read_text().replace('PART_REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"',f'PART_REPO="{ROOT}"')
    script=script.replace('python "$PART_REPO/scripts/part_grasp/run_trials.py"',f'python "{ADAPTER}"')
    (out/'run.sh').write_text(script)
    with (out/'run.log').open('x') as log:
        proc=subprocess.Popen(['bash',str(out/'run.sh'),str(out),PORT],cwd=ROOT,env=dict(os.environ,DISPLAY=':1'),stdout=log,stderr=subprocess.STDOUT,start_new_session=True,pass_fds=(lock.fileno(),))
        write(BASE/'supervisor.json',dict(runner_pid=os.getpid(),child_pid=proc.pid,attempt=str(out),updated_utc=now()))
        offset=0;last=-1;last_change=time.monotonic()
        try:
            while proc.poll() is None:
                p=out/'completed_trials.txt';n=len(done)+(int(p.read_text()) if p.exists() else 0)
                if n!=last:last=n;last_change=time.monotonic()
                state(state='running',attempt=str(out),completed_trials=n,seconds_since_progress=round(time.monotonic()-last_change,1))
                server=out/'server.log'
                if server.exists():
                    with server.open('rb') as f:f.seek(offset);chunk=f.read();offset=max(0,f.tell()-80)
                    if b'process has died' in chunk:raise RuntimeError('ROS process died; preserved server.log')
                time.sleep(30)
        finally:stop(proc)
    if proc.returncode:raise RuntimeError(f'Attempt exited {proc.returncode}: {out}')
    verify();rows=collect();assert len(rows)==400;write(BASE/'trial_records.json',rows)
def main(args):
    BASE.mkdir(exist_ok=True)
    with (BASE/'driver.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        if not (BASE/'registration.json').exists():register()
        if args.register_only:return
        try:
            while True:
                previous=read(PREVIOUS/'batch_status.json')
                if previous['state']=='complete' and previous.get('completed_trials')==1600:
                    restoration=PREVIOUS/'source_restoration.json'
                    if restoration.exists() and read(restoration).get('unchanged') and read(PREVIOUS/'results/validation.json').get('valid'):break
                # Waiting through a recoverable prerequisite failure does not
                # authorize proceeding; the monitor handles that failure.
                state(state='waiting_for_1600',completed_trials=0,prerequisite_state=previous['state'],prerequisite_completed=previous.get('completed_trials',0))
                time.sleep(30)
            state(state='preparing_after_1600',completed_trials=len(collect()))
            prepare();run(args.resume,lock)
            state(state='simulations_complete',completed_trials=400)
            with (BASE/'analysis.log').open('a') as log:
                subprocess.run(['bash','-c','source tools/env.sh\npython -u '+str(ANALYSIS)],cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,check=True)
            verify()
            for name in read(BASE/'registration.json')['expected_results']:assert (BASE/'results'/name).is_file(),name
            assert read(BASE/'results/validation.json')['valid']
            state(state='complete',completed_trials=400,analysis_complete=True)
        except BaseException as e:
            state(state='failed',completed_trials=len(collect()),error=repr(e));raise
        finally:
            try:verify();bad=[]
            except BaseException as e:bad=[repr(e)]
            write(BASE/'source_restoration.json',dict(unchanged=not bad,restored=not bad,no_source_installation=True,mismatches=bad,checked_utc=now()))
if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--resume',action='store_true');parser.add_argument('--register-only',action='store_true')
    def interrupt(sig,frame):raise KeyboardInterrupt(f'signal {sig}')
    signal.signal(signal.SIGINT,interrupt);signal.signal(signal.SIGTERM,interrupt)
    main(parser.parse_args())
