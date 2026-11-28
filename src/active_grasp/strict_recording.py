"""Instrumentation for the registered strict evaluation only."""
import json
import os
from pathlib import Path
import random
import time
import uuid

import numpy as np

def arm_trial(controller, inspector, item, run):
    import rospy
    from moveit_msgs.msg import PlanningSceneComponents as C
    from active_grasp.srv import Seed
    rospy.ServiceProxy('seed',Seed)(item['run_seed'])
    random.seed(item['run_seed'])
    np.random.seed(item['run_seed'])
    controller.strict_rejection_dir=run
    controller.strict_trial=item['global_trial']
    policy=controller.policy
    activate=policy.activate
    def verify(*args,**kwargs):
        result=activate(*args,**kwargs)
        scene=inspector.get_scene(C(components=C.WORLD_OBJECT_NAMES|C.OCTOMAP|C.ROBOT_STATE_ATTACHED_OBJECTS)).scene
        audit=dict(trial=item['global_trial'],world=[o.id for o in scene.world.collision_objects],
                   attached=[o.object.id for o in scene.robot_state.attached_collision_objects],
                   octomap_bytes=len(scene.world.octomap.octomap.data),
                   tsdf_weight_nonzero=int(np.count_nonzero(np.asarray(policy.tsdf.o3dvol.extract_volume_tsdf())[:,1])),
                   initial_views=len(policy.views))
        with (run/'reset_checks.jsonl').open('a') as f:f.write(json.dumps(audit)+'\n')
        assert not any(v for k,v in audit.items() if k!='trial'),audit
        return result
    policy.activate=verify
    return lambda:setattr(policy,'activate',activate)

def store_rejection(controller,trajectory,points,check):
    run=controller.strict_rejection_dir
    key=f'reject_{controller.strict_trial:03d}_{uuid.uuid4().hex}'
    traj=trajectory.joint_trajectory
    payload=dict(trial=controller.strict_trial,joint_names=list(traj.joint_names),check=check,
        points=[dict(t=x.time_from_start.to_sec(),q=list(x.positions),dq=list(x.velocities),
                     ddq=list(x.accelerations)) for x in traj.points])
    np.save(run/(key+'_surfaces.npy'),points)
    tmp=run/(key+'.tmp')
    tmp.write_text(json.dumps(payload))
    tmp.replace(run/(key+'.json'))
    req=run/'capture.request'
    tmp.write_text(key);tmp.replace(req)
    deadline=time.monotonic()+4
    while not (run/(key+'_state.json')).exists():
        if time.monotonic()>deadline:raise RuntimeError('Missing simulator acknowledgement '+key)
        time.sleep(.002)
    return key
