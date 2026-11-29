"""Independent all-attempt outcomes and continuous contact metrics."""
import argparse
from collections import Counter
import json
from pathlib import Path
import numpy as np
from audit_proposal_pilot import audit
from replay_strict_rejection import replay

def contacts(run,row):
    peaks=Counter();counts=Counter();displacements=[]
    with (run/row['physics_file']).open() as stream:
        for line in stream:
            f=json.loads(line)
            xyz=np.asarray([v[0] for v in f['objects'][1:]])
            if not displacements:
                origin=xyz.copy();displacements=[0.]*len(xyz)
            if f['phase'] in ('initialization','finished'):continue
            displacements=np.maximum(displacements,np.linalg.norm(xyz-origin,axis=1)).tolist()
            present=set()
            for c in f['contacts']:
                if c['body_a']==f['robot_uid']:uid,link=c['body_b'],c['link_a']
                elif c['body_b']==f['robot_uid']:uid,link=c['body_a'],c['link_b']
                else:continue
                if uid==f['target_uid'] and link in (9,10):continue
                if uid==f['support_uid']:kind='table'
                elif uid==f['target_uid']:kind='nonfinger_target'
                elif uid in f['object_uids'][1:]:kind='occluder'
                else:continue
                present.add(kind);peaks[kind]=max(peaks[kind],c['normal_force_n'])
            counts.update(present)
    return dict(peak_normal_force_N=dict(peaks),contact_seconds={k:v/60 for k,v in counts.items()},
                max_screen_translation_m=displacements)

def verify(run,preflight=False, prefix=None):
    partial = prefix is not None
    audit(run, partial, limit=prefix)
    rows=json.loads((run/('partial_audit.json' if partial else 'audited_trials.json')).read_text())
    if partial:
        assert len(rows) == prefix
    checks=[json.loads(x) for x in (run/'reset_checks.jsonl').read_text().splitlines()[:prefix]]
    assert [x['trial'] for x in checks]==[r['trial'] for r in rows]
    assert all(not any(v for k,v in x.items() if k!='trial') for x in checks)
    for r in rows:r.update(contacts(run,r))
    snapshots=[replay(p) for p in sorted(run.glob('reject_*.json')) if not p.name.endswith('_state.json')
               and (not partial or int(p.stem.split('_')[1]) <= prefix)]
    assert len(snapshots)==sum(r['final_checks_blocked']+r['approach_rechecks_blocked'] for r in rows)
    if preflight:
        arms = {r['arm'] for r in rows}
        assert arms in ({'G1','G2','G3','G4','G5'}, {'voi_g4','random_nbv'},
                        {'voi_g4_full','random_nbv'}, {'voi_g4_full','voi_g4','random_nbv'})
        assert snapshots and any(r['force_shares'] is not None for r in rows)
    data=dict(rows=rows,snapshots=snapshots,reset_count=len(checks))
    (run/('prefix_audit.json' if partial else 'strict_results.json')).write_text(json.dumps(data,indent=2)+'\n')
    print('Verified',len(rows),'trials and',len(snapshots),'rejection snapshots')
if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('run',type=Path);parser.add_argument('--preflight',action='store_true')
    args=parser.parse_args();verify(args.run,args.preflight)
