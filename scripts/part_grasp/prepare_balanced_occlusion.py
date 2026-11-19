"""Register paired scenes only after measured object AND task-part occlusion.

Offline scene construction: no grasp model, hidden geometry sent to a policy,
or trial outcomes. Thresholds and counts have one source in the supplied JSON.
Historical experiment helper: requires the local contact_validation archive
and an existing measured scene pool. The normal demo does not use this helper.
"""
import argparse
import copy
from collections import Counter
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys
import zipfile

import numpy as np
import pybullet as p
from scipy.spatial.transform import Rotation
import yaml
from robot_helpers.bullet import BtPandaArm, BtPandaGripper, BtCamera
from robot_helpers.spatial import Transform
from visible_sensor import VisiblePartRenderer

ROOT=Path(__file__).resolve().parents[2]

def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--config',type=Path,default=ROOT/'cfg/contact_regions/occlusion_experiment.json')
    parser.add_argument('--reuse',type=Path,help='Reuse geometry only; never inspect prior grasp outcomes')
    args=parser.parse_args();out=args.output.resolve();cfg=json.loads(args.config.read_text())
    assert sum(x['count'] for x in cfg['bands'].values())==cfg['scene_count']
    assert all(sum(v[b] for v in cfg['object_counts'].values())==x['count'] for b,x in cfg['bands'].items())
    assert not (out/'experiment_plan.json').exists(),'Never overwrite a registered experiment'
    out.mkdir(parents=True,exist_ok=True)
    reference=ROOT/'outputs/stability_repair_20261119/contact_validation'
    source_plan=json.loads((reference/'experiment_plan.json').read_text())
    source_protocol=json.loads((reference/'protocol.json').read_text())
    templates={}
    for row in source_plan['trials']:
        if row['ablation_arm']=='baseline':templates.setdefault((row['object_id'],row['part_task']),row)
    shutil.copytree(reference/'occluder',out/'occluder',dirs_exist_ok=True)
    for oid,height in cfg['occluder_height_m'].items():
        if oid=='default':continue
        folder=out/f'occluder_{oid}';folder.mkdir(exist_ok=True)
        text=(reference/'occluder/model.urdf').read_text().replace('.04 .10 .18',f'.04 .10 {height}')
        (folder/'model.urdf').write_text(text)
    shutil.copyfile(reference/'planner_alias.yaml',out/'planner_alias.yaml')
    evaluation=json.loads((reference/'evaluation_protocol.json').read_text())
    evaluation['time_metrics']=['own-arm successful-pickup mean','own-arm specified-part-success mean','observation frames','view decisions']
    evaluation['collision_rule']=cfg['pickup_success']
    (out/'evaluation_protocol.json').write_text(json.dumps(evaluation,ensure_ascii=False,indent=2)+'\n')
    (out/'scene_requirements.json').write_text(json.dumps(cfg,ensure_ascii=False,indent=2)+'\n')
    cases=json.loads((out/'cases.json').read_text()) if (out/'cases.json').exists() else []
    schedule_path=out/'scene_schedule.json'
    if schedule_path.exists():
        schedule=json.loads(schedule_path.read_text())
    else:
        assert args.reuse is not None,'Supply the existing measured scene pool'
        pool=json.loads((args.reuse/'cases.json').read_text())
        schedule=[];allocation_rng=np.random.default_rng(cfg['scene_seed']+17)
        for band,rule in cfg['bands'].items():
            extra=0
            edges=np.linspace(rule['min'],rule['max'],5)
            for oid,counts in cfg['object_counts'].items():
                candidates=[c for c in pool if c['object_id']==oid and c['preflight']['band']==band]
                assert len(candidates)==counts[band]
                quotas=list(cfg['within_band_sampling']['per_object_base_quarter_counts'])
                if len(candidates)==7:
                    quotas[1+extra%2]+=1;extra+=1
                assert sum(quotas)==len(candidates)
                allocation_rng.shuffle(candidates);kept=[];remaining=[];missing=[]
                for quarter in range(4):
                    available=[c for c in candidates if edges[quarter]<=c['preflight']['initial_external_occlusion']<edges[quarter+1]]
                    selected=available[:quotas[quarter]]
                    kept.extend((c,quarter,True) for c in selected)
                    remaining.extend(available[quotas[quarter]:])
                    missing.extend([quarter]*(quotas[quarter]-len(selected)))
                allocation_rng.shuffle(remaining);allocation_rng.shuffle(missing)
                for c,quarter,reuse in kept+[(c,q,False) for c,q in zip(remaining,missing)]:
                    lower,upper=float(edges[quarter]),float(edges[quarter+1])
                    desired=float(allocation_rng.uniform(lower+.0075,upper-.0075)) if not reuse else c['preflight']['initial_external_occlusion']
                    schedule.append(dict(source=c,quarter=quarter,interval=[lower,upper],desired=desired,reuse=reuse))
        schedule.sort(key=lambda s:s['source']['case_id'])
        assert len(schedule)==cfg['scene_count']
        schedule_path.write_text(json.dumps(schedule,ensure_ascii=False,indent=2)+'\n')
        print('SCHEDULE',dict(reused=sum(s['reuse'] for s in schedule),adjusted=sum(not s['reuse'] for s in schedule)),flush=True)
    # Keep every completed scene. Allocate the remaining low-overlap slots to
    # smaller visible task parts first: otherwise a >=25% task-part requirement
    # can make a low whole-object overlap slot geometrically unachievable.
    # This uses ONLY setup masks, never previous trial outcomes or grasp scores.
    completed_ids={c['case_id'] for c in cases}
    for band in cfg['bands']:
        for oid in cfg['object_counts']:
            pending=[s for s in schedule if not s['reuse'] and s['source']['case_id'] not in completed_ids and s['source']['object_id']==oid and s['source']['preflight']['band']==band]
            slots=sorted([(s['desired'],s['quarter'],s['interval']) for s in pending])
            pending.sort(key=lambda s:s['source']['preflight']['task_part_reference_pixels']/s['source']['preflight']['target_reference_pixels'])
            for s,(desired,quarter,interval) in zip(pending,slots):
                s.update(desired=desired,quarter=quarter,interval=interval)
    schedule_path.write_text(json.dumps(schedule,ensure_ascii=False,indent=2)+'\n')
    # Resume already accepted SETUP scenes without rerunning any grasp trial.
    preparation_seed=cfg['scene_seed']+100003*len(cases)
    rng=np.random.default_rng(preparation_seed);sensors={};rejections=Counter();attempts=0
    with (out/'preparation_sessions.jsonl').open('a') as f:
        f.write(json.dumps(dict(resumed_accepted_scenes=len(cases),preparation_seed=preparation_seed,source_sha256=sha(__file__),preview_images=False))+'\n')

    def settle(uids):
        quiet=0;required=round(60*cfg['stationary_duration_s'])
        for k in range(1200):
            p.stepSimulation()
            velocities=[p.getBaseVelocity(u) for u in uids]
            quiet=quiet+1 if all(np.linalg.norm(v)<cfg['stationary_linear_m_s'] and np.linalg.norm(w)<cfg['stationary_angular_rad_s'] for v,w in velocities) else 0
            if quiet>=required:return (k+1)/60
        return None

    def generate(template,band,desired,interval,source,resample_yaw=False):
        scene=yaml.safe_load(Path(source['config']).read_text());rule=cfg['bands'][band]
        if resample_yaw:scene['objects'][0]['rpy'][2]=float(rng.uniform(-180,180))
        height=cfg['occluder_height_m'].get(template['object_id'],cfg['occluder_height_m']['default'])
        obstacle=out/(f'occluder_{template["object_id"]}' if template['object_id'] in cfg['occluder_height_m'] else 'occluder')
        scene['objects'][1]['object_id']=str(obstacle)
        p.resetSimulation();p.setPhysicsEngineParameter(fixedTimeStep=1/60,numSubSteps=4);p.setGravity(0,0,-9.81)
        arm=BtPandaArm(ROOT/'assets/franka/panda_arm_hand.urdf');gripper=BtPandaGripper(arm)
        for i,q in enumerate(scene['q']):p.resetJointState(arm.uid,i,q,0)
        arm.set_desired_joint_positions(scene['q'])
        for i in (9,10):p.resetJointState(arm.uid,i,.04,0)
        gripper.set_desired_width(.08)
        center=np.asarray(scene['center']);p.loadURDF(str(ROOT/'assets/plane/model.urdf'),center,globalScaling=.3)
        target=p.loadURDF(str(Path(scene['objects'][0]['object_id'])/'model.urdf'),center+scene['objects'][0]['xyz'],Rotation.from_euler('xyz',scene['objects'][0]['rpy'],degrees=True).as_quat())
        screen=p.loadURDF(str(obstacle/'model.urdf'),[5,5,5])
        if settle([target]) is None:return None,'target_not_stationary'
        if p.getClosestPoints(arm.uid,target,distance=.001):return None,'initial_robot_target_contact'
        camera=BtCamera(320,240,.96,.01,1.,arm.uid,11,renderer=p.ER_TINY_RENDERER)
        state=p.getLinkState(arm.uid,11,computeForwardKinematics=1)
        pose=Transform(Rotation.from_quat(state[5]),state[4])
        sensor=sensors.get(template['object_id'])
        if sensor is None:
            sensor=VisiblePartRenderer(scene['objects'][0]['object_id'],target);sensors[template['object_id']]=sensor
        sensor.uid=target
        ref_rgb,ref_depth,ref_mask=camera.get_image(pose)
        ref_labels=sensor.label_visible(ref_depth,ref_mask,pose,camera.intrinsic)
        ref_total=int((ref_mask==target).sum());ref_part=int(np.isin(ref_labels,template['allowed_parts']).sum())
        if ref_total<cfg['minimum_target_reference_pixels']:return None,'reference_target_too_small'
        if ref_part<cfg['minimum_task_part_reference_pixels']:return None,'part_self_hidden_or_too_small'
        target_pos=np.asarray(p.getBasePositionAndOrientation(target)[0])
        normal=np.asarray(state[4])[:2]-target_pos[:2];normal/=np.linalg.norm(normal)
        tangent=np.array([-normal[1],normal[0]])
        best=[]
        for _ in range(3):
            distance=float(rng.uniform(.075,.15))
            angle=float(np.arctan2(normal[1],normal[0])+rng.uniform(-.45,.45))
            quat=Rotation.from_euler('z',angle).as_quat()
            coarse=[]
            for offset in np.linspace(-.14,.14,41):
                location=np.r_[target_pos[:2]+normal*distance+tangent*offset,center[2]+height/2]
                p.resetBasePositionAndOrientation(screen,location,quat)
                visible=int((camera.get_image(pose)[2]==target).sum());ratio=1-visible/ref_total
                coarse.append((abs(ratio-desired),offset))
            # Refine near the best measured overlap, not near a grasp score.
            for _,offset in sorted(coarse)[:3]:
                for offset2 in np.linspace(offset-.007,offset+.007,9):
                    location=np.r_[target_pos[:2]+normal*distance+tangent*offset2,center[2]+height/2]
                    p.resetBasePositionAndOrientation(screen,location,quat)
                    if p.getClosestPoints(target,screen,distance=cfg['minimum_initial_object_gap_m']):continue
                    if p.getClosestPoints(arm.uid,screen,distance=.001):continue
                    rgb,depth,mask=camera.get_image(pose)
                    visible=int((mask==target).sum());ratio=1-visible/ref_total
                    if not interval[0]<=ratio<interval[1] or abs(ratio-desired)>cfg['target_ratio_tolerance']:continue
                    if visible<cfg['minimum_target_visible_pixels']:continue
                    labels=sensor.label_visible(depth,mask,pose,camera.intrinsic)
                    part=int(np.isin(labels,template['allowed_parts']).sum());part_ratio=1-part/ref_part
                    if part_ratio<cfg['minimum_task_part_external_occlusion']:continue
                    best.append((abs(ratio-desired),location,quat))
                    break
                if best:break
            if best:break
        if not best:return None,'no_measured_object_and_part_overlap'
        _,location,quat=min(best,key=lambda x:x[0])
        p.resetBasePositionAndOrientation(screen,location,quat);p.resetBaseVelocity(screen,[0,0,0],[0,0,0])
        seconds=settle([target,screen])
        if seconds is None:return None,'scene_not_stationary'
        if p.getClosestPoints(target,screen,distance=cfg['minimum_initial_object_gap_m']):return None,'settled_object_gap'
        if any(p.getClosestPoints(arm.uid,u,distance=.001) for u in [target,screen]):return None,'settled_robot_contact'
        for u in [target,screen]:
            lo,hi=np.asarray(p.getAABB(u))
            if np.any(lo[:2]<[.205,-.295]) or np.any(hi[:2]>[.795,.295]):return None,'outside_table'
        # Re-measure AFTER settling, using one identical camera pose for both images.
        state=p.getLinkState(arm.uid,11,computeForwardKinematics=1);pose=Transform(Rotation.from_quat(state[5]),state[4])
        rgb,depth,mask=camera.get_image(pose);labels=sensor.label_visible(depth,mask,pose,camera.intrinsic)
        saved=p.getBasePositionAndOrientation(screen);p.resetBasePositionAndOrientation(screen,[5,5,5],saved[1])
        ref_rgb,ref_depth,ref_mask=camera.get_image(pose);ref_labels=sensor.label_visible(ref_depth,ref_mask,pose,camera.intrinsic)
        p.resetBasePositionAndOrientation(screen,*saved)
        visible=int((mask==target).sum());reference_total=int((ref_mask==target).sum())
        allowed=int(np.isin(labels,template['allowed_parts']).sum());reference_part=int(np.isin(ref_labels,template['allowed_parts']).sum())
        ratio=1-visible/reference_total;part_ratio=1-allowed/reference_part if reference_part else -1
        if not interval[0]<=ratio<interval[1] or abs(ratio-desired)>cfg['target_ratio_tolerance']:return None,'settled_band_mismatch'
        if reference_part<cfg['minimum_task_part_reference_pixels'] or part_ratio<cfg['minimum_task_part_external_occlusion']:return None,'settled_part_overlap_mismatch'
        settled=[p.getBasePositionAndOrientation(u) for u in [target,screen]]
        for obj,(xyz,q) in zip(scene['objects'],settled):
            obj['xyz']=(np.asarray(xyz)-center).tolist();obj['rpy']=Rotation.from_quat(q).as_euler('xyz',degrees=True).tolist()
        audit=dict(initial_external_occlusion=ratio,initial_task_part_external_occlusion=part_ratio,
            target_pixels=visible,target_reference_pixels=reference_total,task_part_pixels=allowed,task_part_reference_pixels=reference_part,
            desired_occlusion=desired,settling_sim_s=seconds,settled_poses=settled,camera_pose=pose.as_matrix().tolist(),
            band=band,target_yaw_resampled=resample_yaw,geometry_or_outcome_used_by_policy=False,grasp_model_used_for_selection=False)
        return (scene,audit,rgb,ref_rgb,labels,ref_labels),None

    p.connect(p.DIRECT)
    try:
        for specification in schedule:
                source=specification['source'];n=source['case_id']
                if any(c['case_id']==n for c in cases):continue
                oid=source['object_id'];band=source['preflight']['band']
                template=templates[(oid,source['part_task'])]
                if specification['reuse']:
                    scene=yaml.safe_load(Path(source['config']).read_text())
                    folder=f'occluder_{oid}' if oid in cfg['occluder_height_m'] else 'occluder'
                    scene['objects'][1]['object_id']=str(out/folder)
                    audit=copy.deepcopy(source['preflight'])
                    result=(scene,audit,None,None,None,None)
                else:
                    result=None
                if not result:
                    for attempt in range(100):
                        attempts+=1;result,reason=generate(template,band,specification['desired'],specification['interval'],source,resample_yaw=(attempt>=5))
                        if result:break
                        rejections[reason]+=1
                        if (attempt+1)%5==0:print('RETRY',n,attempt+1,reason,flush=True)
                    else:raise RuntimeError(f'Cannot build admissible scene {oid} {template["part_task"]} {band}; {dict(rejections)}')
                scene,audit,rgb,ref_rgb,labels,ref_labels=result
                audit.update(quarter=specification['quarter'],quarter_interval=specification['interval'],reused_scene=specification['reuse'],source_scene_id=source['scene_id'])
                scene_id=f'case_{n:03d}_{oid}';path=out/f'{scene_id}.yaml';path.write_text(yaml.safe_dump(scene,sort_keys=False))
                # Store numeric admission evidence only; no preview renders saved.
                cases.append(dict(case_id=n,scene_id=scene_id,object_id=oid,object_name=template['object_name'],part_task=template['part_task'],part_task_name=template['part_task_name'],allowed_parts=template['allowed_parts'],config=str(path),backend_seed=cfg['backend_seed_base']+n,preflight=audit))
                (out/'cases.json').write_text(json.dumps(cases,ensure_ascii=False,indent=2)+'\n')
                print('REUSE' if specification['reuse'] else 'ADJUST',n,oid,template['part_task'],band,f'object={audit["initial_external_occlusion"]:.3f}',f'part={audit["initial_task_part_external_occlusion"]:.3f}',flush=True)
    finally:p.disconnect()
    assert len(cases)==cfg['scene_count']
    assert Counter(c['preflight']['band'] for c in cases)=={k:v['count'] for k,v in cfg['bands'].items()}
    distributions={}
    for band,rule in cfg['bands'].items():
        group=[c for c in cases if c['preflight']['band']==band]
        expected=Counter(s['quarter'] for s in schedule if s['source']['preflight']['band']==band)
        actual=Counter(c['preflight']['quarter'] for c in group)
        assert actual==expected
        values=[c['preflight']['initial_external_occlusion'] for c in group]
        center=(rule['min']+rule['max'])/2
        assert abs(float(np.median(values))-center)<=cfg['within_band_sampling']['maximum_median_error']
        distributions[band]=dict(count=len(group),quarter_counts=[actual[i] for i in range(4)],min=min(values),max=max(values),median=float(np.median(values)),mean=float(np.mean(values)))
    order=rng.permutation(len(cases)).tolist();rows=[]
    for i,j in enumerate(order):
        c=cases[j];arms=cfg['arms'] if i%2==0 else cfg['arms'][::-1]
        for arm in arms:
            row=copy.deepcopy(templates[(c['object_id'],c['part_task'])]);row.update(global_trial=len(rows)+1,case_id=c['case_id'],scene_id=c['scene_id'],config=c['config'],backend_seed=c['backend_seed'],ablation_arm=arm,contact_refinement=(arm=='contact_refinement'),repeat=1,band=c['preflight']['band'],calibration_occlusion=c['preflight']['initial_external_occlusion'],calibration_part_occlusion=c['preflight']['initial_task_part_external_occlusion'])
            rows.append(row)
    for a,b in zip(rows[::2],rows[1::2]):assert {k for k in a if a[k]!=b[k]}=={'global_trial','ablation_arm','contact_refinement'}
    plan=copy.deepcopy(source_plan);plan.update(trials=rows,planned_trials=len(rows),experiment='Balanced measured occlusion: 33 light, 33 moderate, 34 heavy; paired candidate refinement',comparison_scope='Known supplied objects and visible part labels; same 100 measured occluded scenes for both arms; no training.',controls='Only contact_refinement differs. Same scene, backend seed, NBV, motion cost, execution, physics, stopping and outcome criteria.',limitations=['Whole-object external occlusion defines strata; task-part external occlusion is additionally at least 25%.','Task-part labels are ideal visible annotations, not learned recognition.','This compares candidate generation inside one active system, not active versus fixed observation.'],outcome_scope=cfg['pickup_success']+' '+cfg['primary_time'],dataset_seed=cfg['scene_seed'],case_execution_order=[cases[i]['case_id'] for i in order])
    (out/'experiment_plan.json').write_text(json.dumps(plan,ensure_ascii=False,indent=2)+'\n')
    launch=(reference/'environment.launch').read_text().replace(str(reference),str(out))
    launch=launch.replace(str(out/Path(source_plan['trials'][0]['config']).name),rows[0]['config'])
    (out/'environment.launch').write_text(launch)
    source_files=set(source_protocol['source_sha256'])|{str(args.config.resolve().relative_to(ROOT)),str(Path(__file__).relative_to(ROOT))}
    protocol=copy.deepcopy(source_protocol);protocol.update(source_sha256={n:sha(ROOT/n) for n in sorted(source_files)},plan_sha256=sha(out/'experiment_plan.json'),evaluation_protocol_sha256=sha(out/'evaluation_protocol.json'),scene_requirements_sha256=sha(out/'scene_requirements.json'),cases_sha256=sha(out/'cases.json'))
    # Do not inherit an unrelated old speedup revision from the template.
    protocol.pop('github_base_commit', None)
    protocol['template_archive']=str(reference)
    protocol['source_head_commit']=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip()
    protocol['source_revision_note']='Runtime source hashes define both arms; source_head_commit alone does not describe uncommitted changes.'
    protocol['scene_sha256']={str(f.relative_to(out)):sha(f) for f in [*out.glob('*.yaml'),*out.glob('occluder*/model.urdf')] if f.is_file()}
    (out/'protocol.json').write_text(json.dumps(protocol,ensure_ascii=False,indent=2)+'\n')
    with zipfile.ZipFile(out/'registered_source.zip','w',zipfile.ZIP_DEFLATED) as z:
        for name in protocol['source_sha256']:z.write(ROOT/name,name)
    summary=dict(accepted=len(cases),proposals_in_this_session=attempts,rejections_in_this_session=dict(rejections),band_counts=dict(Counter(c['preflight']['band'] for c in cases)),distributions=distributions,reused_scenes=sum(c['preflight']['reused_scene'] for c in cases),adjusted_scenes=sum(not c['preflight']['reused_scene'] for c in cases),minimum_object_occlusion=min(c['preflight']['initial_external_occlusion'] for c in cases),minimum_task_part_occlusion=min(c['preflight']['initial_task_part_external_occlusion'] for c in cases),grasp_network_or_outcome_used_for_selection=False)
    (out/'preflight_summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2)+'\n');print('REGISTERED',json.dumps(summary),flush=True)

if __name__=='__main__':main()
