"""Retain four complete trials and register the unaltered suffix after SIGTERM."""
import copy
import json
import sys
from pathlib import Path
import yaml
from audit import HERE, ROOT, RAW, read, save, sha
sys.path.insert(0,str(ROOT/'tools/reporting'))
from audit_proposal_pilot import audit
from strict_metrics import contacts
sys.path.insert(0,str(ROOT/'benchmarks/occlusion'))
from prepare import check_assets, materialize


def main():
    run=RAW/'2'
    registration=read(HERE/'registration.json')
    plan=read(run/'experiment_plan.json')
    assert sha(run/'protocol.json')==registration['stages']['2']['protocol_sha256']
    rows=read(run/'trial_records.json')
    assert len(rows)==4 and len(plan['trials'])==60
    audit(run,True)
    verified=read(run/'partial_audit.json')
    checks=[json.loads(x) for x in (run/'reset_checks.jsonl').read_text().splitlines()][:len(rows)]
    assert [r['trial'] for r in checks]==[r['trial'] for r in verified]==[1,2,3,4]
    assert all(not any(v for k,v in c.items() if k!='trial') for c in checks)
    assert not any(r['final_checks_blocked']+r['approach_rechecks_blocked'] for r in verified)
    for r in verified:
        r.update(contacts(run,r))
    save(run/'prefix_strict_results.json',dict(rows=verified,reset_count=len(rows),snapshots=[]))
    remaining=copy.deepcopy(plan['trials'][len(rows):])
    scenes=read(ROOT/'results/strict_main_20261127/registration.json')['scenes']
    for i,row in enumerate(remaining,1):
        row['global_trial']=i
        row['config']=row['scene_id']+'.yaml'
    out=RAW/'2_resume'
    materialize(dict(trials=remaining,scenes=scenes,seed=plan['seed'],reference_algorithm_commit=plan['reference_algorithm_commit']),
                check_assets(),out,'2_resume',trial_overrides=remaining,gui=False)
    original=read(run/'protocol.json')['source_sha256']
    resumed=read(out/'protocol.json')['source_sha256']
    assert all(resumed[k]==h for k,h in original.items() if not k.startswith('outputs/'))
    save(HERE/'recovery.json',dict(reason='controller process received SIGTERM (143), underlying cause unknown',
        stage='2',kept_count=len(rows),unscored_incomplete_trial=5,
        interrupted_plan_sha256=sha(run/'experiment_plan.json'),resume_plan_sha256=sha(out/'experiment_plan.json'),
        resume_protocol_sha256=sha(out/'protocol.json'),process_seed=plan['seed'],
        prefix_sha256=sha(run/'trial_records.json'),retained_physics_sha256=[r['physics_sha256'] for r in verified]))


if __name__=='__main__':
    main()
