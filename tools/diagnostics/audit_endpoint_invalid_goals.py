"""Compare reconstructed MoveIt contacts with same-q Bullet clearances for new goals."""
import argparse
import copy
import json
from pathlib import Path

import moveit_commander
import numpy as np
import pybullet as pb
import rospy
import yaml
from scipy.spatial import cKDTree
from trac_ik_python.trac_ik import IK

from robot_helpers.ros.conversions import from_pose_msg, to_pose_msg
from active_grasp.policy import solve_ik
from audit_invalid_grasp_goals import CONTACT
from replay_execution_collision import (EEF, FRAME, ROOT, Replay, Transform, install_reconstruction,
                                        rebuild, state)

HAND = ('panda_hand','panda_leftfinger','panda_rightfinger')


def audit(run,row,event,hits,replay,solver):
    meshes,matched,actual,target_points=rebuild(run,row,event)
    support=event['map']['execution_support']
    install_reconstruction(replay,event,meshes,target_points,not support['replaced_local_hull'],
                           support['fit']['top_padding_m']*1000)
    objects={o.id:o for o in replay.snapshot().world.collision_objects}
    cfg=yaml.safe_load(Path(row['config']).read_text())
    rec=next(r for r in json.loads((run/'state_recordings.json').read_text()) if r['trial']+1==row['global_trial'])
    with (run/rec['physics_file']).open() as stream:
        frames=[f for line in stream if (f:=json.loads(line))['phase']=='grasp_validation']
    rosdir=Path(row.get('continuation_directory',run))
    roslog=(rosdir/'ros_logs/latest/rosout.log').read_text(errors='replace')
    messages=[]
    for line in roslog.splitlines():
        fields=line.split(maxsplit=3)
        if len(fields)==4 and fields[2]=='/move_group':
            messages.append((float(fields[0]),fields[3]))
    results=[]
    tree=cKDTree(target_points)
    base=pb.getBasePositionAndOrientation(replay.robot)
    for c in hits:
        stage=c['executor']['planning_stages']['pregrasp'];timestamp=stage['epoch_s']
        frame=min(frames,key=lambda f:abs(f['epoch_s']-timestamp))
        end=timestamp+c['planning_wall_s']
        msgs=[m for t,m in messages if timestamp<=t<=end]
        goal=replay.target(c)*Transform.t_[0,0,-.06]
        q=None
        screened=event.get('prescreen',{}).get('probes',[])
        recorded=[a['pregrasp_q'] for a in screened if a['track_id']==c['track_id'] and 'pregrasp_q' in a]
        seeds=[*recorded,frame['joints'][:7],cfg['q'],row['observation_trace'][event['frame']-1]['q']]
        limits=solver.get_joint_limits()
        seeds.extend(np.random.default_rng(431).uniform(*limits,size=(16,7)).tolist())
        for seed_index,seed in enumerate(seeds):
            q=solve_ik(seed,goal,solver)
            if q is not None:break
        hand_only=q is None
        scene=objects
        if hand_only:
            q=cfg['q']
        pb.resetBasePositionAndOrientation(replay.robot,*base)
        replay.set_bullet(q,(.04,.04))
        if hand_only:
            # Rigidly relocate the world relative to a reference arm, and only
            # interpret hand/world pairs. The displaced arm has no physical meaning.
            xyz,quat=pb.getLinkState(replay.robot,replay.links[EEF],computeForwardKinematics=True)[4:6]
            shift=Transform.from_list([*quat,*xyz])*goal.inv()
            scene=copy.deepcopy(objects)
            for o in scene.values():
                o.pose=to_pose_msg(shift*from_pose_msg(o.pose))
            physical_base=shift.inv()*Transform.from_list([*base[1],*base[0]])
            pb.resetBasePositionAndOrientation(replay.robot,physical_base.translation,physical_base.rotation.as_quat())
        replay.world(list(scene.values()),replay.acm)
        baseline=replay.check(state(q))
        if hand_only:
            # Query each object separately to avoid unrelated arm contacts
            # exhausting MoveIt's finite contact report.
            contacts=[]
            for o in scene.values():
                replay.world([o],replay.acm)
                contacts.extend(con for con in replay.check(state(q))['contacts']
                                if o.id in con['pair'] and any(link in con['pair'] for link in HAND))
            for con in contacts:
                con['xyz_m']=shift.inv().apply(con['xyz_m']).tolist()
            baseline=dict(valid=not contacts,contacts=contacts)
        ids={name for con in baseline['contacts'] for name in con['pair'] if name in objects}
        replay.world([o for name,o in scene.items() if name not in ids],replay.acm)
        removed=None if hand_only else replay.check(state(q))
        replay.set_bullet(q,(.04,.04))
        links={v:k for k,v in replay.links.items()}
        table=pb.loadURDF(str(ROOT/'assets/plane/model.urdf'),cfg['center'],globalScaling=.3)
        bodies={'table':table}
        for obj,uid,pose in zip(cfg['objects'],frame['object_uids'],frame['objects'],strict=True):
            body=pb.loadURDF(str(Path(obj['object_id'])/'model.urdf'),globalScaling=obj['scale'])
            pb.resetBasePositionAndOrientation(body,*pose)
            name='target' if uid==frame['target_uid'] else f'occluder_{uid}'
            bodies[name]=body
        physical={}
        for name,body in bodies.items():
            pairs=pb.getClosestPoints(replay.robot,body,distance=.5)
            per_link={}
            for p in pairs:
                link=links.get(p[3])
                if link is not None and (not hand_only or link in HAND):
                    per_link[link]=min(per_link.get(link,1e5),p[8]*1000)
            physical[name]=per_link
            pb.removeBody(body)
        overlap={}
        for name,mesh in meshes:
            if name in ids:
                overlap[name]=float(np.mean(tree.query(mesh.vertices)[0]<=.012))
        results.append(dict(case=row['case_id'],method=row['method'],track=c['track_id'],rank=c['rank'],
            goal_position=goal.translation.tolist(),q=None if hand_only else list(q),hand_only=hand_only,seed_index=seed_index,recorded_pregrasp_seed=bool(recorded),
            hand_z_bounds={name:[pb.getAABB(replay.robot,replay.links[name])[i][2] for i in (0,1)] for name in HAND},
            mesh_counts_match=matched,
            missing_world_ids=sorted(set(stage['world_ids'])-objects.keys()),frame_offset_s=frame['epoch_s']-timestamp,
            matched_goal_tree_failure=any('Unable to sample any valid states for goal tree' in m for m in msgs),
            original_pairs=[m.groups() for msg in msgs if (m:=CONTACT.search(msg))],moveit=baseline,
            without_contact_objects=removed,physical_mm=physical,reconstructed_hull_fraction_within_12mm_of_target=overlap,
            logged_target_hull_fractions=event['map']['target_surface']['hull_vertex_observation_fraction']))
        print(row['case_id'],row['method'],c['track_id'],[con['pair'] for con in baseline['contacts']],
              {k:round(min(v.get(n,500) for n in HAND),2) for k,v in physical.items()},flush=True)
    pb.resetBasePositionAndOrientation(replay.robot,*base)
    return results


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source',type=Path)
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    moveit_commander.roscpp_initialize([])
    rospy.init_node('audit_endpoint_invalid_goals',anonymous=True)
    pb.connect(pb.DIRECT)
    replay=Replay()
    solver=IK(FRAME,EEF,timeout=.25,epsilon=1e-5,solve_type='Distance')
    results=[]
    try:
        for run in sorted(args.source.glob('shard-*')):
            for row in json.loads((run/'trial_records.json').read_text()):
                if not row['feedback_trace']:continue
                ids={t['track_id'] for t in row['feedback_trace'][0].get('recheck_pool',[]) if t['origin']=='new_pose'}
                event=row['validation_trace'][-1]
                hits=[c for c in event['candidates'] if c['track_id'] in ids and c.get('planning_failure',{}).get('moveit_error_code')==-27]
                if hits:results.extend(audit(run,row,event,hits,replay,solver))
        assert len(results)==9
        args.output.write_text(json.dumps(results,indent=2)+'\n')
    finally:
        replay.update(replay.original)
        pb.disconnect()
        moveit_commander.roscpp_shutdown()
