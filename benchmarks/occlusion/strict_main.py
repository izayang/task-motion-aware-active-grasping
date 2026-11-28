"""Freeze geometry-only layout selection and the complete paired schedule."""
import argparse
import copy
import json
import math
import random
import sys
from pathlib import Path

import numpy as np
import pybullet as p
from scipy.spatial.transform import Rotation
from robot_helpers.bullet import BtCamera
from robot_helpers.spatial import Transform
from prepare import ROOT, HERE, materialize, check_assets, sha
sys.path.insert(0,str(ROOT/'scripts/part_grasp'))
from visible_sensor import VisiblePartRenderer

ARMS={'G1':('original','geometry',0.),'G2':('geometry','geometry',.25),
      'G3':('focused','focused',0.),'G4':('focused','focused',.25),'G5':('focused','focused',.25)}
BANDS={'light':(.2,.4),'moderate':(.4,.6),'heavy':(.6,.8)}
DEV={191,203,219,341,349,352,354,361,366}
DIRECTIONS={('025_mug','body','light'):'side',('025_mug','body','heavy'):'top',
            ('006_mustard_bottle','body','moderate'):'side',('006_mustard_bottle','cap','light'):'top',
            ('040_large_marker','body','moderate'):'top',('040_large_marker','cap','heavy'):'side',
            ('043_phillips_screwdriver','handle','light'):'top',('polyhaven_wooden_spoon','handle','heavy'):'side'}
BASE=ROOT/'outputs/strict_main_20261127'
REPORT=ROOT/'results/strict_main_20261127'
SEEDS=[270011,270029]

def measure(scene,row,sensors):
    p.resetSimulation()
    arm=p.loadURDF(str(ROOT/'assets/franka/panda_arm_hand.urdf'),useFixedBase=True)
    for j,q in enumerate(scene['q']):p.resetJointState(arm,j,q)
    for j in (9,10):p.resetJointState(arm,j,.04)
    center=np.array(scene['center'])
    p.loadURDF(str(ROOT/'assets/plane/model.urdf'),center,globalScaling=.3)
    bodies=[]
    for obj in scene['objects']:
        path=ROOT/obj['object_id']
        bodies.append(p.loadURDF(str(path/'model.urdf'),center+obj['xyz'],
            Rotation.from_euler('xyz',obj['rpy'],degrees=True).as_quat(),globalScaling=obj['scale']))
    target=bodies[0]
    oid=row['object_id']
    if oid not in sensors:sensors[oid]=VisiblePartRenderer(ROOT/scene['objects'][0]['object_id'],target)
    sensor=sensors[oid];sensor.uid=target
    camera=BtCamera(320,240,.96,.01,1.,arm,11,renderer=p.ER_TINY_RENDERER)
    state=p.getLinkState(arm,11,computeForwardKinematics=True)
    pose=Transform(Rotation.from_quat(state[5]),state[4])
    def pixels():
        _,d,mask=camera.get_image(pose)
        labels=sensor.label_visible(d,mask,pose,camera.intrinsic)
        return int((mask==target).sum()),int(np.isin(labels,row['allowed_parts']).sum())
    obj,part=pixels()
    for uid in bodies[1:]:p.resetBasePositionAndOrientation(uid,[10+uid,10,10],[0,0,0,1])
    total,ref=pixels()
    return dict(object_visible=obj,object_reference=total,part_visible=part,part_reference=ref,
                object_occlusion=1-obj/total if total else None,part_occlusion=1-part/ref if ref else None)

def select(fixture):
    rng=random.Random(271103);rows=[];scenes={};sensors={}
    p.connect(p.DIRECT)
    try:
        for oid,part in sorted({(x['object_id'],x['part_task']) for x in fixture['trials']}):
            for band,(lo,hi) in BANDS.items():
                pool=[r for r in fixture['trials'] if (r['object_id'],r['part_task'],r['band'])==(oid,part,band)
                      and r['case_id'] not in DEV and r['case_origin']=='new_seeded_layout']
                rng.shuffle(pool)
                for attempt in range(120):
                    r=copy.deepcopy(pool[attempt%len(pool)])
                    s=copy.deepcopy(fixture['scenes'][r['scene_id']])
                    angle=rng.choice([-1,1])*rng.uniform(2,10);a=math.radians(angle)
                    dx,dy=rng.uniform(-.005,.005),rng.uniform(-.005,.005)
                    for o in s['objects']:
                        x,y,z=o['xyz'];o['xyz']=[math.cos(a)*x-math.sin(a)*y+dx,math.sin(a)*x+math.cos(a)*y+dy,z]
                        o['rpy'][2]+=angle
                    m=measure(s,r,sensors)
                    if m['part_reference']>=12 and lo+.02<m['object_occlusion']<hi-.02:break
                else:raise RuntimeError((oid,part,band))
                name='strict_'+str(r['case_id'])
                r.update(scene_id=name,config=name+'.yaml',task=DIRECTIONS.get((oid,part,band),'unconstrained'),
                         calibration_occlusion=m['object_occlusion'],calibration_part_occlusion=m['part_occlusion'],
                         rendered=m,parent_band=band)
                scenes[name]=s;rows.append(r)
                print(name,oid,part,band,m['object_occlusion'],flush=True)
    finally:p.disconnect()
    return rows,scenes

def build(rows,scenes,stage,fixture,assets):
    rng=random.Random(275000+stage);order=rows.copy();rng.shuffle(order)
    trials=[];overrides=[]
    for row in order:
        arms=list(ARMS);rng.shuffle(arms)
        if stage==0 and row['case_id']==352:arms=['G5']*2
        for arm in arms:
            r=copy.deepcopy(row);method,mode,weight=ARMS[arm]
            seed=(SEEDS[max(stage-1,0)]+r['case_id'])
            r.update(global_trial=len(trials)+1,ablation_arm=arm,repeat=max(stage,1),backend_seed=seed,
                     run_seed=seed,cohort='preflight' if not stage else 'main',strict_audit=True)
            trials.append(r)
            overrides.append(dict(method=method,information=mode,check_final_approach=arm=='G5',
                                  motion_objective=dict(r['motion_objective'],weight=weight)))
    name=['preflight','batch1','batch2'][stage]
    materialize(dict(trials=trials,scenes=scenes,seed=SEEDS[max(stage-1,0)],
                     reference_algorithm_commit=fixture['reference_algorithm_commit']),assets,BASE/name,name,trial_overrides=overrides)
    return [(r['case_id'],r['ablation_arm'],r['run_seed']) for r in trials]

def main():
    fixture=json.loads((HERE/'multi400.json').read_text());assets=check_assets()
    if sys.argv[1]=='preflight':
        pilot=json.loads((ROOT/'outputs/proposal_paired_20261127/experiment_plan.json').read_text())
        import yaml
        rows=[];scenes={}
        for case in (203,352):
            r=next(x.copy() for x in pilot['trials'] if x['case_id']==case)
            s=yaml.safe_load(Path(r['config']).read_text())
            for o in s['objects']:
                path=Path(o['object_id'])
                o['object_id']=str(path.relative_to(ROOT)) if 'screens' in path.parts else 'data/contact_regions/simulation/'+r['object_id']
            r['config']=r['scene_id']+'.yaml';scenes[r['scene_id']]=s;rows.append(r)
        build(rows,scenes,0,fixture,assets);return
    rows,scenes=select(fixture)
    schedule={str(i):build(rows,scenes,i,fixture,assets) for i in (1,2)}
    REPORT.mkdir(parents=True,exist_ok=True)
    manifest=dict(layouts=rows,scenes=scenes,schedule=schedule,seed_offsets=SEEDS,arms=ARMS,
        excluded_case_ids=sorted(DEV),promotion=dict(clean_gain_min=.05,clean_gain_ci_lower_exclusive=0,
        task_difference_ci_lower_min=-.05,p90_time_ratio_max=1.10),analysis='Equal-weight layout means; paired layout bootstrap 100000 draws, seed 271103; wins/ties/losses. Primary G4-G2 task, G5-G4 clean. All attempts.')
    file=REPORT/'registration.json';file.write_text(json.dumps(manifest,indent=2)+'\n')
    (REPORT/'registration.sha256').write_text(sha(file)+'  registration.json\n')

if __name__=='__main__':main()
