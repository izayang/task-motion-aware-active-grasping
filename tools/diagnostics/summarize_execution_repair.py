"""Summarize paired physics, contact compliance, and execution-map provenance."""
import argparse,hashlib,json,statistics
from pathlib import Path
from collections import Counter
import numpy as np
ROOT=Path(__file__).resolve().parents[2]
def main():
 p=argparse.ArgumentParser();p.add_argument('batch',type=Path);p.add_argument('--out',type=Path,required=True)
 p.add_argument('--compare-arm',choices=['support','observed','obstacles'],default='observed');a=p.parse_args()
 batch=a.batch.resolve();out=a.out.resolve();out.mkdir(parents=True,exist_ok=True)
 plan=json.loads((batch/'experiment_plan.json').read_text());protocol=json.loads((batch/'protocol.json').read_text())
 assert hashlib.sha256((batch/'experiment_plan.json').read_bytes()).hexdigest()==protocol['plan_sha256']
 rows=json.loads((batch/'analysis/records.json').read_text());assert len(rows)==plan['planned_trials']
 phases={r['trial']:r for r in json.loads((batch/'analysis/phase_contact_audit.json').read_text())}
 for r in rows:
  contacts=[c for c in phases[r['global_trial']]['contacts_by_link_and_phase']
            if c['phase'] in ['observation','observation_motion','view_planning','grasp_validation','grasp_execution','finished']]
  r['collision_summary']={
   'occluder_any':any(c['kind']=='non_target' for c in contacts),
   'occluder_observation':any(c['kind']=='non_target' and c['phase'] in ['observation','observation_motion','view_planning'] for c in contacts),
   'occluder_grasp':any(c['kind']=='non_target' and c['phase']=='grasp_execution' for c in contacts),
   'palm_arm_table':any(c['kind']=='table' and c['link'] not in [9,10] for c in contacts),
   'finger_table':any(c['kind']=='table' and c['link'] in [9,10] for c in contacts),
   'target_nonfinger':any(c['kind']=='target_nonfinger' for c in contacts)}
  trace=json.loads((batch/f"backend_trace_{r['global_trial']:02d}.json").read_text())
  r['table_estimate']=trace[-1]['support_estimate'];r['selected_cartesian_world']=r['executor'].get('cartesian_world_ids')
  r['palm_guard_total_s']=sum(t.get('palm_guard_s',0) for t in trace)
  r['support_estimation_total_s']=trace[-1].get('support_estimation_total_s')
  r['executed_grasp']='pregrasp_start_ros_s' in r['executor']
  candidates=[c for v in r['validation_trace'] for c in v.get('candidates',[])]
  r['planning_checks']=dict(attempts=len(candidates),results=dict(Counter(c['result'] for c in candidates)),
                           wall_s=sum(c['wall_s'] for c in candidates))
  max_occluder_pen=0.;target_occluder=False;before_close_displacement=0.
  initial=np.array(r['audit']['initial_objects'][r['target_index']]['pose'][0])
  close=r['executor'].get('close_command_ros_s')
  for line in Path(r['physics_file']).open():
   f=json.loads(line)
   if f['phase']=='initialization':continue
   if close is not None and f['epoch_s']<=close:
    before_close_displacement=max(before_close_displacement,float(np.linalg.norm(np.array(f['objects'][0][0])-initial)))
   for c in f['contacts']:
    bodies={c['body_a'],c['body_b']}
    obstacles=set(f['object_uids'])-{f['target_uid']}
    if f['robot_uid'] in bodies and bodies&obstacles:
     max_occluder_pen=max(max_occluder_pen,-c['distance_m'])
    if f['target_uid'] in bodies and bodies&obstacles:target_occluder=True
  r['collision_summary'].update(target_occluder=target_occluder)
  r['max_robot_occluder_penetration_mm']=1000*max_occluder_pen
  r['target_displacement_before_closure_mm']=1000*before_close_displacement if close is not None else None
 methods={}
 for arm in dict.fromkeys(r['execution_repair'] for r in rows):
  group=[r for r in rows if r['execution_repair']==arm]
  methods[arm]=dict(n=len(group),executed=sum(r['executed_grasp'] for r in group),pickup=sum(r['physical_success'] for r in group),
   task=sum(r['primary_part_success'] for r in group),mean_s=statistics.mean(r['total_task_s'] for r in group),
   median_s=statistics.median(r['total_task_s'] for r in group),mean_frames=statistics.mean(r['vgn_calls'] for r in group),
   mean_palm_guard_s=statistics.mean(r['palm_guard_total_s'] for r in group),
   mean_support_estimation_s=(statistics.mean(r['support_estimation_total_s'] for r in group)
       if all(r['support_estimation_total_s'] is not None for r in group) else None),
   mean_candidate_plan_s=statistics.mean(r['planning_checks']['wall_s'] for r in group),
   candidate_planning_attempts=sum(r['planning_checks']['attempts'] for r in group),
   missing_table=sum(r['table_estimate'].get('height_m') is None for r in group),
   max_occluder_penetration_mm=max(r['max_robot_occluder_penetration_mm'] for r in group),
   occluder_penetration_above_5mm=sum(r['max_robot_occluder_penetration_mm']>5 for r in group),
   contacts={key:sum(r['collision_summary'][key] for r in group) for key in group[0]['collision_summary']},
   failures=dict(Counter(r['official']['result'] for r in group if not r['primary_part_success'])),
   objects={oid:dict(n=len(rs:=[r for r in group if r['object_id']==oid]),pickup=sum(r['physical_success'] for r in rs),
      task=sum(r['primary_part_success'] for r in rs),mean_s=statistics.mean(r['total_task_s'] for r in rs))
      for oid in dict.fromkeys(r['object_id'] for r in group)})
 key=lambda r:(r['scene_id'],r['part_task'],r['repeat'])
 old={key(r):r for r in rows if r['execution_repair']=='off'};new={key(r):r for r in rows if r['execution_repair']==a.compare_arm}
 assert old and new and old.keys()==new.keys(),'Both compared arms must contain the same complete scene/task/repeat set'
 pairs=[]
 fields=['backend','backend_seed','information','allowed_parts','task','stability_window','motion_objective',
   'finger_contact_guard','support_cost_weight','support_best_stable','fast_contacts','author_complete_approach',
   'author_candidate_limit','contact_path_samples','config']
 for k in old.keys()&new.keys():
  left,right=old[k],new[k]
  assert left.get('known_table_prior')==right.get('known_table_prior'),(k,'known_table_prior')
  assert left.get('collect_execution_environment')==right.get('collect_execution_environment'),(k,'collect_execution_environment')
  for field in fields:assert left[field]==right[field],(k,field)
  qerr=float(np.max(abs(np.array(left['audit']['initial_q'])-right['audit']['initial_q'])))
  poseerr=max(float(np.max(abs(np.r_[x['pose'][0],x['pose'][1]]-np.r_[y['pose'][0],y['pose'][1]])))
      for x,y in zip(left['audit']['initial_objects'],right['audit']['initial_objects']))
  pairs.append(dict(scene=k,old_trial=left['global_trial'],new_trial=right['global_trial'],
    old_success=left['primary_part_success'],new_success=right['primary_part_success'],
    old_s=left['total_task_s'],new_s=right['total_task_s'],initial_joint_max_error_rad=qerr,
    initial_object_pose_max_abs_difference=poseerr))
 joint=[p for p in pairs if p['old_success'] and p['new_success']]
 paired=dict(comparison_arm=a.compare_arm,n=len(pairs),both_success=len(joint),new_only=sum(p['new_success'] and not p['old_success'] for p in pairs),
   old_only=sum(p['old_success'] and not p['new_success'] for p in pairs),
   mean_time_change_on_joint_success_s=statistics.mean(p['new_s']-p['old_s'] for p in joint) if joint else None,
   initial_joint_max_error_rad=max((p['initial_joint_max_error_rad'] for p in pairs),default=0),
   initial_object_pose_max_abs_difference=max((p['initial_object_pose_max_abs_difference'] for p in pairs),default=0))
 result=dict(batch=str(batch.relative_to(ROOT)),methods=methods,paired=paired,pairs=sorted(pairs,key=lambda p:p['old_trial']))
 (out/'summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
 details=[{k:r[k] for k in ['global_trial','execution_repair','scene_id','object_id','part_task','physical_success',
     'primary_part_success','total_task_s','vgn_calls','official','collision_summary','table_estimate','selected_cartesian_world',
     'executed_grasp','max_robot_occluder_penetration_mm','target_displacement_before_closure_mm','planning_checks']}
     for r in rows]
 (out/'trial_details.json').write_text(json.dumps(details,ensure_ascii=False,indent=2)+'\n')
 print(json.dumps(result['methods'],ensure_ascii=False,indent=2));print(json.dumps(paired,indent=2))
if __name__=='__main__':main()
