"""Read-only measurements around unmodified author Simulation methods.

Every original method is called exactly once and its return is passed through.
Measurements never feed scene selection, camera control or grasp selection.
"""
import json
import os
from pathlib import Path
import runpy
import sys

import numpy as np
import pybullet as p
import rospy
from std_srvs.srv import Trigger, TriggerResponse
from active_grasp.simulation import Simulation

output = Path(os.environ['BASELINE_OUTPUT'])
current = None
records = []
services = []
original_init = Simulation.__init__
original_reset = Simulation.reset
original_target = Simulation.select_target
original_step = Simulation.step


def flush():
    tmp = output / 'simulation_audit.tmp'
    tmp.write_text(json.dumps(records, indent=2))
    tmp.replace(output / 'simulation_audit.json')


def audit(_request):
    # Snapshot at the end of controller.run, before the next reset.
    return TriggerResponse(success=current is not None, message=json.dumps(current))


def init(self, *args, **kwargs):
    original_init(self, *args, **kwargs)
    services.append(rospy.Service('/baseline/audit', Trigger, audit))


def select_target(self):
    uid = original_target(self)
    self._baseline_target_uid = uid
    return uid


def reset(self):
    global current
    current = None
    bbox = original_reset(self)
    uid = int(self._baseline_target_uid)
    z = p.getBasePositionAndOrientation(uid)[0][2]
    _, _, mask = self.camera.get_image()
    current = dict(trial=len(records), target_uid=uid, target_initial_z_m=z,
                   initial_visible_pixels=int((mask == uid).sum()),
                   object_count=len(self.scene.object_uids), physics_steps=0,
                   final_lift_m=0., max_lift_m=0., both_fingers_final=False,
                   consecutive_hold_steps=0, max_hold_steps=0,
                   first_bilateral_contact_angle_deg=None,
                   robot_support_contact_steps=0, nonfinger_target_contact_steps=0,
                   robot_other_object_contact_steps=0,
                   bbox_min=bbox.min.tolist(), bbox_max=bbox.max.tolist(),
                   initial_q=self.arm.get_state()[0].tolist(),
                   initial_objects=[dict(uid=int(u), pose=p.getBasePositionAndOrientation(u),
                                         name=p.getBodyInfo(u)[1].decode(errors='replace'))
                                    for u in self.scene.object_uids])
    records.append(current)
    flush()
    return bbox


def step(self):
    original_step(self)
    row = current
    if row is None:
        return
    uid = row['target_uid']
    dz = p.getBasePositionAndOrientation(uid)[0][2] - row['target_initial_z_m']
    contacts = [c for c in p.getContactPoints(self.arm.uid, uid) if c[9] > .01]
    links = {c[3] for c in contacts}
    both = {9, 10}.issubset(links)
    row['physics_steps'] += 1
    row['final_lift_m'] = dz
    row['max_lift_m'] = max(row['max_lift_m'], dz)
    row['both_fingers_final'] = both
    row['consecutive_hold_steps'] = row['consecutive_hold_steps'] + 1 if both and dz > .02 else 0
    row['max_hold_steps'] = max(row['max_hold_steps'], row['consecutive_hold_steps'])
    if both and row['first_bilateral_contact_angle_deg'] is None:
        state = p.getLinkState(self.arm.uid, 7, computeForwardKinematics=1)
        axis = np.array(p.getMatrixFromQuaternion(state[5])).reshape(3, 3)[:, 2]
        row['first_bilateral_contact_angle_deg'] = float(np.rad2deg(np.arccos(np.clip(-axis[2], -1, 1))))
    row['nonfinger_target_contact_steps'] += int(bool(links - {9, 10}))
    row['robot_support_contact_steps'] += int(any(c[9] > .01 for c in p.getContactPoints(self.arm.uid, self.scene.support_uid)))
    row['robot_other_object_contact_steps'] += int(any(
        c[9] > .01 for u in self.scene.object_uids if u != uid for c in p.getContactPoints(self.arm.uid, u)))
    if row['physics_steps'] % 60 == 0:
        flush()


Simulation.__init__ = init
Simulation.select_target = select_target
Simulation.reset = reset
Simulation.step = step
entry = sys.argv.pop(1)
sys.argv[0] = entry
try:
    runpy.run_path(entry, run_name='__main__')
finally:
    flush()
