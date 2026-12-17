"""Offline-only check that the declared free volume fits the physical scenes.

Loads hidden simulator geometry solely to audit the experimental assumption;
this script is never imported by the online controller. A contradiction makes
the prior-based experiment invalid, not a discarded inconvenient trial.
"""
import argparse
import json
from pathlib import Path
import sys
import numpy as np
import pybullet as p

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'runtime/occlusion_v2'))
from replay import Replay


def main():
    parser=argparse.ArgumentParser();parser.add_argument('run',type=Path)
    parser.add_argument('--historical-initial',action='store_true');a=parser.parse_args()
    run=a.run.resolve();plan=json.loads((run/'experiment_plan.json').read_text())
    spec=plan['workspace_prior'];lo,hi=np.asarray(spec['lower']),np.asarray(spec['upper'])
    if a.historical_initial:
        rows=json.loads((ROOT/'outputs/motion_cost_20261117/paired_time_v1/trial_records.json').read_text())
        scenes={r['scene_id'] for r in plan['trials']}
        rows=list({r['scene_id']:r for r in rows if r['scene_id'] in scenes}.values())
    else:rows=json.loads((run/'trial_records.json').read_text())
    records=[];p.connect(p.DIRECT)
    try:
        for row in rows:
            world=Replay(row['config']);max_z=-np.inf;violations=[];frames=0
            if a.historical_initial:
                stream=[dict(step=0,objects=[o['pose'] for o in row['audit']['initial_objects']])]
            else:
                stream=(json.loads(line) for line in (run/f"physics_trial_{row['global_trial']:02d}.jsonl").open())
            for frame in stream:
                if not a.historical_initial and frame['step']>row['audit']['physics_steps']:break
                frames+=1
                for uid,pose in zip(world.objects,frame['objects']):p.resetBasePositionAndOrientation(uid,*pose)
                for i in range(p.getNumBodies()):
                    uid=p.getBodyUniqueId(i)
                    if uid==world.arm:continue
                    for link in range(-1,p.getNumJoints(uid)):
                        box=np.asarray(p.getAABB(uid,link))
                        max_z=max(max_z,float(box[1,2]))
                        if (box[1]>lo).all() and (box[0]<hi).all() and len(violations)<10:
                            violations.append(dict(step=frame['step'],uid=uid,link=link,aabb=box.tolist()))
            records.append(dict(trial=row['global_trial'],scene=row['scene_id'],frames=frames,
                max_external_geometry_z_m=max_z,prior_consistent=not violations,violations=violations))
    finally:p.disconnect()
    output=dict(scope='Offline hidden-geometry audit, never supplied to online planning',
        historical_initial=a.historical_initial,prior=spec,all_consistent=all(r['prior_consistent'] for r in records),trials=records)
    dest=run/'analysis';dest.mkdir(exist_ok=True)
    name='prior_initial_geometry_audit.json' if a.historical_initial else 'prior_physics_audit.json'
    (dest/name).write_text(json.dumps(output,indent=2)+'\n')
    print(json.dumps({k:v for k,v in output.items() if k not in ('trials','prior')},indent=2))
    print('Maximum external geometry height:',max(r['max_external_geometry_z_m'] for r in records))
    assert output['all_consistent'],'Declared prior contradicted: this experiment cannot support prior-based claims'


if __name__=='__main__':main()
