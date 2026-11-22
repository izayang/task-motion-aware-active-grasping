"""Check sampled pregrasp IK states for archived goal failures in rebuilt scenes."""
import argparse
from collections import Counter
import itertools
import json
from pathlib import Path
import time

import moveit_commander
import pybullet as bullet
import rospy
from trac_ik_python.trac_ik import IK

from active_grasp.policy import solve_ik
from robot_helpers.spatial import Transform
from audit_invalid_grasp_goals import category
from replay_execution_collision import (ARM, EEF, FRAME, URDF, ArmConfigurations, Replay,
    RobotSelfMask, install_reconstruction, rebuild, state)


def probe(source, attempts, replay, solver, model):
    outcomes = []
    for (shard,number), batch in itertools.groupby(attempts,key=lambda a:(a['shard'],a['trial'])):
        run=source/shard
        row=next(r for r in json.loads((run/'trial_records.json').read_text()) if r['global_trial']==number)
        event=row['validation_trace'][-1]
        support=event['map']['execution_support']
        meshes,matched,_,points=rebuild(run,row,event)
        install_reconstruction(replay,event,meshes,points,not support['replaced_local_hull'],
                               support['fit']['top_padding_m']*1000)
        q0=next((a['executor']['planned_trajectories']['pregrasp']['points'][0]['q']
                 for a in event['candidates']
                 if 'pregrasp' in a['executor'].get('planned_trajectories',{})), None)
        reference_source='recorded_pregrasp_start'
        if q0 is None:
            q0=row['observation_trace'][event['frame']-1]['q']
            reference_source='last_observation'
        observed_ids={o.id for o in replay.snapshot().world.collision_objects}
        for old in batch:
            candidate=event['candidates'][old['rank']]
            goal=replay.target(candidate)*Transform.t_[0,0,-.06]
            primary=solve_ik(q0,goal,solver)
            alternatives=model.sample(goal,q0 if primary is None else primary,time.monotonic()+.5)
            configs=([('reference',primary)] if primary is not None else [])
            configs.extend(('alternate',a['q']) for a in alternatives)
            checks=[dict(kind=kind,q=list(q),**replay.check(state(q))) for kind,q in configs]
            categories=set()
            for check in checks:
                for contact in check['contacts']:
                    a,b=contact['pair']
                    categories.add(category((a,'Robot link' if a.startswith('panda_') else 'Object',
                                             b,'Robot link' if b.startswith('panda_') else 'Object')))
            missing=set(candidate['executor']['planning_stages']['pregrasp']['world_ids'])-observed_ids
            outcomes.append(dict(case=old['case'],method=old['method'],rank=old['rank'],
                                 mesh_counts_match=matched,missing_geometry=sorted(missing),
                                 seed_source=reference_source,categories=sorted(categories),checks=checks))
        print(f'Probed case {row["case_id"]} {row["method"]}',flush=True)
    summary=dict(n=len(outcomes), checks=sum(len(r['checks']) for r in outcomes),
                 trials_with_matching_mesh_counts=sum(r['mesh_counts_match'] for r in outcomes),
                 references_valid=sum(any(c['kind']=='reference' and c['valid'] for c in r['checks'])
                                      for r in outcomes),
                 alternate_valid=sum(any(c['kind']=='alternate' and c['valid'] for c in r['checks'])
                                     for r in outcomes),
                 invalid_reference_valid_alternate=sum(any(c['kind']=='reference' and not c['valid'] for c in r['checks'])
                     and any(c['kind']=='alternate' and c['valid'] for c in r['checks']) for r in outcomes),
                 by_categories=dict(Counter('+'.join(r['categories']) or 'no_logged_contact' for r in outcomes)))
    return dict(summary=summary,attempts=outcomes)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('source',type=Path)
    p.add_argument('--output',type=Path,required=True)
    args=p.parse_args()
    attempts=json.loads((args.source/'invalid_goal_collisions.json').read_text())['attempts']
    moveit_commander.roscpp_initialize([])
    rospy.init_node('probe_invalid_grasp_goals',anonymous=True)
    bullet.connect(bullet.DIRECT)
    replay=Replay()
    try:
        result=probe(args.source,attempts,replay,IK(FRAME,EEF),ArmConfigurations(RobotSelfMask(URDF,padding=0.)))
        args.output.write_text(json.dumps(result,indent=2)+'\n')
        print(result['summary'],flush=True)
    finally:
        replay.update(replay.original)
        bullet.disconnect()
        moveit_commander.roscpp_shutdown()
