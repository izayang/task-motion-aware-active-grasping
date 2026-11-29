"""Replay the archived rejected path kinematically in PyBullet DIRECT (no ROS/MoveIt)."""
import argparse
import json
import math
from pathlib import Path

import pybullet as p

ROOT=Path(__file__).resolve().parents[2]

def replay(event):
    state=json.loads(event.with_name(event.stem+'_state.json').read_text())
    plan=json.loads(event.read_text())
    cfg=state['config']
    frame=state['frame']
    assert state['trial']==plan['trial'] and plan['check']['blocked']
    assert event.with_suffix('.bullet').stat().st_size and event.with_name(event.stem+'_surfaces.npy').stat().st_size
    p.connect(p.DIRECT)
    try:
        arm=p.loadURDF(str(ROOT/'assets/franka/panda_arm_hand.urdf'),useFixedBase=True)
        support=p.loadURDF(str(ROOT/'assets/plane/model.urdf'),globalScaling=.3)
        objects=[p.loadURDF(str(Path(o['object_id'])/'model.urdf'),globalScaling=o['scale']) for o in cfg['objects']]
        for uid,pose,vel in zip([arm,support,*objects],state['poses'],state['velocities']):
            p.resetBasePositionAndOrientation(uid,*pose);p.resetBaseVelocity(uid,*vel)
        for j,(q,v) in enumerate(zip(frame['joints'],state['joint_velocities'])):p.resetJointState(arm,j,q,v)
        initial_error=math.dist(p.getLinkState(arm,11,computeForwardKinematics=True)[4],frame['camera_link_xyz'])
        assert initial_error<1e-5,initial_error
        names=[p.getJointInfo(arm,j)[1].decode() for j in range(p.getNumJoints(arm))]
        assert names==state['joint_names']
        indices=[names.index(n) for n in plan['joint_names']]
        times=[r['t'] for r in plan['points']]
        assert times and times==sorted(times)
        touched=set()
        for pt in plan['points']:
            assert len(indices)==len(pt['q'])
            for j,q in zip(indices,pt['q']):p.resetJointState(arm,j,q)
            p.performCollisionDetection()
            for i,uid in enumerate([support,*objects]):
                if p.getContactPoints(arm,uid):touched.add(i)
        return dict(event=event.name,samples=len(times),duration=times[-1],initial_camera_error_m=initial_error,
                    touched_body_indices=sorted(touched),mode='kinematic waypoint replay; no dynamic counterfactual')
    finally:p.disconnect()

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('event',type=Path)
    print(json.dumps(replay(parser.parse_args().event)))
