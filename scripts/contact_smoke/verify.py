"""Verify frozen inputs, paired resets and phase-resolved contact evidence."""
import argparse
from collections import Counter, defaultdict
import hashlib
import json
from pathlib import Path
import subprocess
import numpy as np

ROOT=Path(__file__).resolve().parents[2]


def main():
    p=argparse.ArgumentParser();p.add_argument('run',type=Path);a=p.parse_args()
    base=a.run.resolve();out=base/'analysis';out.mkdir(exist_ok=True)
    plan=json.loads((base/'experiment_plan.json').read_text())
    protocol=json.loads((base/'protocol.json').read_text())
    records=json.loads((base/'trial_records.json').read_text())
    recordings=json.loads((base/'state_recordings.json').read_text())
    sha=lambda f:hashlib.sha256(f.read_bytes()).hexdigest()
    changed=[name for name,digest in protocol['source_sha256'].items() if sha(ROOT/name)!=digest]
    assert not changed,changed
    assert sha(base/'experiment_plan.json')==protocol['plan_sha256']
    assert len(records)==len(recordings)==plan['planned_trials']
    assert not list(base.glob('infrastructure_failure_*.json'))
    assert not subprocess.check_output(['git','-C',str(ROOT/'active_grasp_original'),'status','--porcelain']).strip()
    resets=defaultdict(list);contact_rows=[]
    for row,registered,meta in zip(records,plan['trials'],recordings):
        assert all(row[k]==v for k,v in registered.items())
        path=base/meta['state_file']
        with path.open() as stream:first=json.loads(next(stream))
        assert first['step']==0
        resets[row['scene_id']].append((row['method'],first))
        counts=defaultdict(Counter)
        with (base/meta['physics_file']).open() as stream:
            for line in stream:
                f=json.loads(line);robot=f['robot_uid'];target=f['target_uid'];support=f['support_uid']
                support_hit=nonfinger=False
                for c in f['contacts']:
                    if c['body_a']==robot:other,link=c['body_b'],c['link_a']
                    elif c['body_b']==robot:other,link=c['body_a'],c['link_b']
                    else:continue
                    support_hit |= other==support
                    nonfinger |= other==target and link not in (9,10)
                counts[f['phase']]['support_contact_steps']+=int(support_hit)
                counts[f['phase']]['nonfinger_target_contact_steps']+=int(nonfinger)
        if row['method']=='author_aligned':
            assert row['grasp_execution_profile']=='activegrasp'
            if row['executor'].get('execution_profile')=='activegrasp':
                assert not row['executor']['full_action_preflight']
                assert row['executor']['physical_contacts']
                assert Path(row['executor']['implementation']).resolve()==ROOT/'src/active_grasp/controller.py'
            assert all(v['result']=='selected_for_author_execution' for v in row['validation_trace'])
        elif row['method']=='current_relaxed':assert row['grasp_execution_profile']=='checked'
        contact_rows.append(dict(trial=row['global_trial'],method=row['method'],scene=row['scene_id'],phases=counts))
    reset_rows=[]
    for scene,items in resets.items():
        reference=items[0][1]
        for method,first in items[1:]:
            dpos=float(np.max(np.abs(np.asarray(first['objects'][0][0])-reference['objects'][0][0])))
            dquat=float(np.max(np.abs(np.asarray(first['objects'][0][1])-reference['objects'][0][1])))
            dq=float(np.max(np.abs(np.asarray(first['joints'])-reference['joints'])))
            assert max(dpos,dquat,dq)<1e-10,(scene,method,dpos,dquat,dq)
            reset_rows.append(dict(scene=scene,method=method,reference=items[0][0],position_max_difference_m=dpos,
                quaternion_max_difference=dquat,joint_max_difference_rad=dq))
    result=dict(trials=len(records),frozen_sources_unchanged=True,original_repo_clean=True,
        compute=json.loads((base/'compute.json').read_text()),paired_resets=reset_rows,contacts_by_phase=contact_rows)
    (out/'reproducibility_checks.json').write_text(json.dumps(result,indent=2)+'\n')
    print('Verified',len(records),'trials, frozen code/assets, paired resets and original repository.')


if __name__=='__main__':main()
