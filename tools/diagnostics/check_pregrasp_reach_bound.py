"""Compute a necessary Panda wrist reach bound for archived Cartesian goals."""
import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from active_grasp.expanded_map import RobotSelfMask
from active_grasp.graspgen_geometry import author_postprocessed_pose


class WristBound:
    def __init__(self,urdf):
        joints=ET.parse(urdf).getroot()
        def offset(i):
            node=joints.find(f"joint[@name='panda_joint{i}']/origin")
            return np.fromstring(node.get('xyz'),sep=' ')
        self.shoulder=offset(1)
        self.max_reach=np.hypot(np.linalg.norm(offset(3)),np.linalg.norm(offset(4)))+np.linalg.norm(offset(5))
        self.radius=np.linalg.norm(offset(7))
        self.wrist_offset=offset(8)[2]

    def excess(self,xyz,z):
        """Joint 6 lies on a circle about joint 7 in the plane normal to tool Z."""
        shoulder_to_circle=xyz-self.wrist_offset*z-self.shoulder
        axial=shoulder_to_circle@z
        radial=np.linalg.norm(shoulder_to_circle-axial*z)
        return float(np.hypot(axial,radial-self.radius)-self.max_reach)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source',type=Path)
    parser.add_argument('pairs',type=Path)
    args=parser.parse_args()
    urdf=Path('assets/franka/panda_arm_hand.urdf')
    robot=RobotSelfMask(urdf,padding=0)
    wrist=WristBound(urdf)
    joints=ET.parse(urdf).getroot()
    limits=[joints.find(f"joint[@name='panda_joint{i}']/limit") for i in range(1,8)]
    rng=np.random.default_rng(20261122)
    maximum=-float('inf')
    for q in rng.uniform([float(l.get('lower')) for l in limits],[float(l.get('upper')) for l in limits],size=(512,7)):
        ee=robot.transforms(q)['panda_link8']
        maximum=max(maximum,wrist.excess(ee[:3,3],ee[:3,2]))
    if maximum>1e-6:raise ValueError('Reach bound rejected a known FK pose')
    rows={(r['case_id'],r['method']):r for run in args.source.glob('shard-*') for r in json.loads((run/'trial_records.json').read_text())}
    results=[]
    for a in json.loads(args.pairs.read_text()):
        row=rows[a['case'],a['method']]
        candidate=row['validation_trace'][-1]['candidates'][a['rank']]
        pose=author_postprocessed_pose(candidate['pose'])
        # The actual EE/grasp offset is a rotation about Z plus translation along Z.
        z=pose[:3,2]
        excess=wrist.excess(a['goal_position'],z)
        results.append(dict(case=a['case'],method=a['method'],track=a['track'],excess_mm=1000*excess))
    out=dict(shoulder_to_joint6_upper_m=wrist.max_reach,fk_checks=512,maximum_fk_excess_m=maximum,goals=results)
    args.pairs.with_name('wrist_bound.json').write_text(json.dumps(out,indent=2)+'\n')
