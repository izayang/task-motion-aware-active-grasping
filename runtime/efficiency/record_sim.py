"""External scene schedule and read-only state recording for original ActiveGrasp.

Uses a constant-size completion sidecar, avoiding growing JSON parsing in the physics loop.
Only the YAML configuration path changes between trials. The author reset,
selection, VGN pre-screen, policy, controller and physics are executed unchanged.
"""
import json
import os
from pathlib import Path
import runpy
import sys
import threading
import time

import pybullet as p
import rospy
from std_msgs.msg import String
from active_grasp.simulation import Simulation, YamlScene

ROOT = Path(__file__).resolve().parents[2]
# The author simulator uses the same shared cancellation adapter in all groups.
sys.argv[1]=str(ROOT/'runtime/feedback/sim_entry.py')
OUT = Path(os.environ['BASELINE_OUTPUT'])
PLAN = json.loads((OUT / 'experiment_plan.json').read_text())
original_reset = Simulation.reset
original_step = Simulation.step
original_init = Simulation.__init__
lock = threading.RLock()
trial = -1
active = False
handle = None
steps = 0
start_time = None
initial_z = None
metadata = []
closed = False
physics_handle = None
phase = 'initialization'
subscribers = []


def phase_cb(msg):
    global phase
    item=json.loads(msg.data)
    if item['trial']==trial:phase=item['phase']


def init(self,*args,**kwargs):
    original_init(self,*args,**kwargs)
    subscribers.append(rospy.Subscriber('/executor_audit/phase',String,phase_cb,queue_size=50))


def capture_physics(self):
    if not active or closed:return
    # Evaluation only. These observations are never sent to the controller.
    contacts=[dict(body_a=c[1],body_b=c[2],link_a=c[3],link_b=c[4],
                   point_a=c[5],point_b=c[6],distance_m=c[8],normal_force_n=c[9])
              for c in p.getContactPoints() if c[9]>.01]
    frame=dict(step=steps,wall_elapsed_s=time.monotonic()-start_time,
               epoch_s=time.time(),phase=phase,robot_uid=int(self.arm.uid),
               target_uid=int(self._baseline_target_uid),support_uid=int(self.scene.support_uid),
               object_uids=[int(u) for u in self.scene.object_uids],
               camera_link_xyz=p.getLinkState(self.arm.uid,11,computeForwardKinematics=1)[4],
               joints=[x[0] for x in p.getJointStates(self.arm.uid,range(p.getNumJoints(self.arm.uid)))],
               objects=[p.getBasePositionAndOrientation(u) for u in self.scene.object_uids],contacts=contacts)
    if PLAN['trials'][trial].get('strict_audit') and (OUT/'capture.request').exists():
        key=(OUT/'capture.request').read_text()
        joints=p.getJointStates(self.arm.uid,range(p.getNumJoints(self.arm.uid)))
        bodies=[self.arm.uid,self.scene.support_uid,*self.scene.object_uids]
        state=dict(frame=frame,trial=trial+1,config=self.scene.scene,body_ids=bodies,
                   poses=[p.getBasePositionAndOrientation(u) for u in bodies],
                   velocities=[p.getBaseVelocity(u) for u in bodies],joint_velocities=[j[1] for j in joints],
                   joint_names=[p.getJointInfo(self.arm.uid,j)[1].decode() for j in range(len(joints))])
        p.saveBullet(str(OUT/(key+'.bullet')))
        tmp=OUT/(key+'_state.tmp');tmp.write_text(json.dumps(state))
        (OUT/'capture.request').unlink()
        tmp.replace(OUT/(key+'_state.json'))
    physics_handle.write(json.dumps(frame,separators=(',',':'))+'\n')
    metadata[-1]['physics_frames']+=1


def finish():
    global active, handle, physics_handle
    with lock:
        active = False
        if handle is not None:
            handle.close()
            handle = None
        if physics_handle is not None:
            physics_handle.close()
            physics_handle=None
        temp = OUT / 'state_recordings.tmp'
        temp.write_text(json.dumps(metadata, indent=2) + '\n')
        temp.replace(OUT / 'state_recordings.json')


def capture(self):
    with lock:
        if not active or closed:
            return
        uid = self._baseline_target_uid
        joints = [x[0] for x in p.getJointStates(self.arm.uid, range(p.getNumJoints(self.arm.uid)))]
        contacts = {c[3] for c in p.getContactPoints(self.arm.uid, uid) if c[9] > .01}
        frame = dict(step=steps, wall_elapsed_s=time.monotonic() - start_time, joints=joints,
                     objects=[p.getBasePositionAndOrientation(u) for u in self.scene.object_uids],
                     target_lift_m=p.getBasePositionAndOrientation(uid)[0][2] - initial_z,
                     bilateral_contact={9, 10}.issubset(contacts))
        handle.write(json.dumps(frame, separators=(',', ':')) + '\n')
        metadata[-1]['frames'] += 1


def reset(self):
    global trial, active, handle, steps, start_time, initial_z, physics_handle, phase
    finish()
    trial += 1
    item = PLAN['trials'][trial]
    assert isinstance(self.scene, YamlScene)
    # Use the author's existing configuration interface; no custom scene generator.
    self.scene.config_path = Path(item['config'])
    bbox = original_reset(self)
    intended = self.scene.object_uids[item['target_index']]
    assert self._baseline_target_uid == intended, 'Original selector chose a different target.'
    initial_z = p.getBasePositionAndOrientation(intended)[0][2]
    steps = 0
    start_time = time.monotonic()
    filename = f'trial_{trial+1:02d}_{item["scene_id"]}.jsonl'
    handle = (OUT / filename).open('w')
    physics_filename=f'physics_trial_{trial+1:02d}.jsonl'
    physics_handle=(OUT/physics_filename).open('w')
    phase='initialization'
    metadata.append(dict(trial=trial, scene_id=item['scene_id'], repeat=item['repeat'],
                         state_file=filename, frames=0, nominal_sample_rate_hz=10,
                         target_index=item['target_index'], config=item['config'],
                         physics_file=physics_filename,physics_frames=0,physics_rate_hz=60))
    active = True
    capture(self)
    capture_physics(self)
    return bbox


def step(self):
    global steps
    original_step(self)
    if not active or closed:
        return
    steps += 1
    capture_physics(self)
    if steps % 6 == 0:
        capture(self)
        try:
            completed = int((OUT / 'completed_trials.txt').read_text())
        except (FileNotFoundError, ValueError):
            completed = 0
        if completed > trial:
            finish()


Simulation.reset = reset
Simulation.step = step
Simulation.__init__ = init
try:
    runpy.run_path(str(ROOT / 'runtime/baseline/observe_sim.py'), run_name='__main__')
finally:
    with lock:
        closed = True
        finish()
