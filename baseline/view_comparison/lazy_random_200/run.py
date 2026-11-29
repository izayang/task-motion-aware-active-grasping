"""Sequential runner. Completed pairs survive interruption; verify before continuing."""
import copy
import fcntl
import json
import subprocess
import sys
from pathlib import Path
from register import RAW,ROOT,HERE,read,save,sha,materialize,check_assets
sys.path.insert(0,str(ROOT/'tools/reporting'))
from strict_metrics import verify,contacts
from audit_proposal_pilot import audit

def verified_pair_rows(run, partial=False):
    if partial:
        if not (run/'trial_records.json').exists():return []
        audit(run,True)
        rows=read(run/'partial_audit.json')
        n=len(rows)//2*2
        rows=rows[:n]
        resets=[json.loads(s) for s in (run/'reset_checks.jsonl').read_text().splitlines()[:n]]
        assert len(resets)==n and all(c['trial']==i and not any(v for k,v in c.items() if k!='trial') for i,c in enumerate(resets,1))
        for i,r in enumerate(rows,1):
            assert r['trial']==i
            r.update(contacts(run,r))
        save(run/'prefix_audit.json',rows)
    else:
        verify(run)
        rows=read(run/'strict_results.json')['rows']
        assert len(rows)==read(run/'experiment_plan.json')['planned_trials']
    if not rows:return []
    params=read(run/'effective_parameters.json')
    assert not params['bt_sim']['gui'] and read(run/'compute.json')['cuda_available']
    assert params['nbv_grasp']['max_views']==80 and read(run/'experiment_plan.json')['seed']==270295
    records=read(run/'trial_records.json')
    for i,(r,a) in enumerate(zip(records,rows)):
        arm=r['observation_protocol'];assert arm==a['arm']==r['ablation_arm'] and arm in ('random_nbv','lazy_g4')
        assert r['method']=='focused' and not r['approach_backup'] and not r['check_final_approach']
        assert r['case_id']==a['case_id'] and a['physics_sha256']==sha(run/a['physics_file'])
        assert not any('approach_backup' in e for e in r['validation_trace'])
        for d in r['path_decisions']:
            obj=d['view_objective'];assert obj['method']==arm and obj['order_wall_s']>=0 and obj['plan_wall_s']>=0
        if i%2:
            prev=records[i-1]
            assert (prev['case_id'],prev['backend_seed'],prev['task'])==(r['case_id'],r['backend_seed'],r['task']) and prev['ablation_arm']!=arm
    return rows

def create_suffix(run, rows, name):
    suite=read(ROOT/'benchmarks/occlusion/multi400.json')
    pending=copy.deepcopy(rows)
    for i,r in enumerate(pending,1):r.update(global_trial=i,config=r['scene_id']+'.yaml')
    target=RAW/name
    materialize(dict(trials=pending,scenes=suite['scenes'],seed=270295,reference_algorithm_commit=suite['reference_algorithm_commit']),
        check_assets(),target,name,trial_overrides=pending,gui=False)
    orig=read(run/'protocol.json')['source_sha256']; new=read(target/'protocol.json')['source_sha256']
    assert all(new[k]==v for k,v in orig.items() if not k.startswith('outputs/'))
    return target

def run_all():
    reg=read(HERE/'registration.json')
    assert sha(HERE/'protocol.md')==reg['protocol_sha256']
    for st in reg['stages']:
        stage=st['name'];base=RAW/stage
        assert sha(base/'protocol.json')==st['protocol_sha256'] and sha(base/'experiment_plan.json')==st['plan_sha256']
        target=read(base/'experiment_plan.json')['trials']
        cursor=base/'checkpoint.json'
        state=read(cursor) if cursor.exists() else dict(parts=[],active=stage,kept=0)
        while state['kept']<len(target):
            run=RAW/state['active'];plan=read(run/'experiment_plan.json')['trials']
            fresh=not any((run/f).exists() for f in ('controller.log','server.log','trial_records.json'))
            if fresh:
                with (run/'launch_console.log').open('w') as stream:
                    proc=subprocess.run(['bash',str(ROOT/'scripts/part_grasp/run.sh'),str(run),'12467'],stdout=stream,stderr=subprocess.STDOUT)
                if proc.returncode:print('Interrupted',run,proc.returncode,flush=True)
            records=read(run/'trial_records.json') if (run/'trial_records.json').exists() else []
            complete=len(records)==len(plan)
            rows=verified_pair_rows(run,partial=not complete)
            for j,r in enumerate(records[:len(rows)],state['kept']):
                assert all(r[k]==target[j][k] for k in ('ablation_arm','pair_number','backend_seed','case_id','task'))
            state['parts'].append(dict(directory=run.name,n=len(rows),audit='strict_results.json' if complete else 'prefix_audit.json',protocol_sha256=sha(run/'protocol.json')))
            state['kept']+=len(rows)
            if state['kept']<len(target):
                if len(state['parts'])>=4:raise RuntimeError('Repeated interrupted processes: '+str(state))
                name=stage+'_resume'+str(len(state['parts']))
                state['active']=create_suffix(base,target[state['kept']:],name).name
            save(cursor,state)
        print('PHYSICALLY VERIFIED',stage,state['kept'],flush=True)
    subprocess.run([sys.executable,str(HERE/'report.py')],check=True)

if __name__=='__main__':
    with (RAW/'runner.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB);run_all()
