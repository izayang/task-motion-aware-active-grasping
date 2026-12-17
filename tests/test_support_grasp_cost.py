import unittest
import numpy as np
from active_grasp.support_grasp_cost import estimate_support,SupportGraspCost
from active_grasp.table_candidates import refine_contacts
from active_grasp.graspgen_geometry import contact_evidence
from scipy.spatial.transform import Rotation


class SupportCostTests(unittest.TestCase):
    def test_contact_refinement_preserves_bilateral_evidence_and_table_clearance(self):
        model=SupportGraspCost(palm_tolerance=0,finger_tolerance=0)
        rot=Rotation.from_euler('z',-90,degrees=True).as_matrix()
        parent=np.diag([1.,-1.,-1.,1.]);parent[:3,3]=[.5,0,.32]
        points=np.array([[.49,0,.22],[.51,0,.22]])
        poses,_=refine_contacts(points,np.ones(2,int),[1],[parent],[.9],.2,
                               model.palm@rot.T,model.fingers@rot.T)
        self.assertGreater(len(poses),0)
        self.assertLessEqual(len(poses),160)
        self.assertTrue(all(e['compatible'] for e in contact_evidence(points,np.ones(2,int),poses,[1])))
        self.assertTrue(all(model.evaluate(p,.2)[0]<1e-7 for p in poses))
        # Contact points straddling allowed/forbidden parts cannot seed proposals.
        denied,_=refine_contacts(points,np.array([1,2]),[1],[parent],[.9],.2,
                                model.palm@rot.T,model.fingers@rot.T)
        self.assertEqual(len(denied),0)
    def test_support_is_estimated_from_non_target_observation(self):
        # Camera looks down from 1m; table at .2m, central target at .3m.
        depth=np.full((100,100),.8);labels=np.zeros((100,100),int)
        depth[40:60,40:60]=.7;labels[40:60,40:60]=1
        pose=np.diag([1.,-1.,-1.,1.]);pose[2,3]=1.
        h,meta=estimate_support(depth,labels,pose,dict(fx=100,fy=100,cx=50,cy=50),
            np.array([-.1,-.1,.2]),np.array([.1,.1,.4]))
        self.assertAlmostEqual(h,.2);self.assertGreater(meta['samples'],50)
        h,_=estimate_support(depth,np.ones_like(labels),pose,dict(fx=100,fy=100,cx=50,cy=50),
            np.array([-.1,-.1,.2]),np.array([.1,.1,.4]))
        self.assertIsNone(h)

    def test_known_hand_intrusion_is_soft_cost_and_unknown_support_is_neutral(self):
        model=SupportGraspCost();pose=np.eye(4);pose[2,3]=.1
        low,meta=model.evaluate(pose,.2);pose[2,3]=.4
        high,_=model.evaluate(pose,.2)
        self.assertGreater(low,0);self.assertEqual(high,0)
        self.assertFalse(meta['hard_rejection'])
        self.assertEqual(model.evaluate(pose,None)[0],0)


if __name__=='__main__':unittest.main()
