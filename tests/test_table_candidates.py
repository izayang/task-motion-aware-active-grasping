"""Plane projection uses the same robot and symmetry as actual execution."""
import sys
from pathlib import Path
from types import ModuleType
import unittest
import numpy as np
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[1]
pkg=ModuleType('active_grasp');pkg.__path__=[str(ROOT/'src/active_grasp')];sys.modules['active_grasp']=pkg
from active_grasp.support_grasp_cost import SupportGraspCost
from active_grasp.table_candidates import project_above_table,propose


class PlaneProjectionTests(unittest.TestCase):
    def test_surface_contact_is_free_but_penetration_has_small_soft_cost(self):
        default=SupportGraspCost();surface=SupportGraspCost(palm_tolerance=0.,finger_tolerance=0.)
        pose=np.eye(4);pose[:3,:3]=np.diag([1.,-1.,-1.]);pose[2,3]=.3
        _,g=surface.evaluate(pose,.2);pose[2,3]+=.2-g['finger_min_z_m']
        self.assertAlmostEqual(surface.evaluate(pose,.2)[0],0.,places=10)
        pose[2,3]-=.001
        self.assertAlmostEqual(default.evaluate(pose,.2)[0],0.)
        cost,info=surface.evaluate(pose,.2)
        self.assertAlmostEqual(cost,.0005,places=10)
        self.assertFalse(info['hard_rejection'])

    def test_projection_respects_author_symmetry_and_robot(self):
        model=SupportGraspCost();rotate=Rotation.from_euler('z',-90,degrees=True).as_matrix()
        poses=np.repeat(np.eye(4)[None],40,axis=0)
        poses[:,:3,:3]=Rotation.random(40,random_state=3).as_matrix();poses[:,2,3]=.2
        shifted,delta=project_above_table(poses,.2,model.palm@rotate.T,model.fingers@rotate.T)
        self.assertTrue(np.all(delta>=0))
        for pose in shifted:
            _,g=model.evaluate(pose,.2)
            self.assertGreaterEqual(g['palm_min_z_m'],.202-1e-9)
            self.assertGreaterEqual(g['finger_min_z_m'],.2005-1e-9)

    def test_no_invisible_or_unlabelled_part_proposals(self):
        model=SupportGraspCost();r=Rotation.from_euler('z',-90,degrees=True).as_matrix()
        poses,sources=propose(np.array([[0.,0.,.21]]),np.array([2]),[1],np.empty((0,4,4)),
            .2,model.palm@r.T,model.fingers@r.T)
        self.assertEqual(len(poses),0)


if __name__=='__main__':unittest.main()
