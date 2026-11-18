"""Regression equivalence for compute changes; information behavior invariants."""
import unittest
import copy
import numpy as np
from scipy.spatial.transform import Rotation
from active_grasp.fast_contact import fast_contact_evidence,fast_finger_veto
from active_grasp.finger_contact_geometry import FingerContactGeometry
from active_grasp.graspgen_geometry import contact_evidence,CandidateMemory
from active_grasp.focused_contact import observed_part_scale,deficit_gain,combine_focused


class FocusedEfficiencyTests(unittest.TestCase):
    def test_compiled_contacts_match_reference_including_forbidden_parts(self):
        rng=np.random.default_rng(45)
        points=rng.uniform([-.05,-.03,.055],[.05,.03,.12],(3500,3))
        labels=rng.integers(1,4,len(points))
        poses=np.repeat(np.eye(4)[None],72,axis=0)
        poses[:,:3,:3]=Rotation.from_euler('xyz',rng.normal(0,.15,(72,3))).as_matrix()
        poses[:,:3,3]=rng.normal(0,.006,(72,3))
        a=contact_evidence(points,labels,poses,[1,3]);b=fast_contact_evidence(points,labels,poses,[1,3])
        finger=FingerContactGeometry()
        ra=finger.veto_known_forbidden(points,labels,poses,a,[1,3])
        rb=fast_finger_veto(finger,points,labels,poses,b,[1,3])
        self.assertEqual(ra,rb)
        for x,y in zip(a,b):
            self.assertEqual(x['compatible'],y['compatible']);self.assertEqual(x['labels'],y['labels'])
            self.assertAlmostEqual(x['width'],y['width'],places=13)
            np.testing.assert_allclose(x['points'],y['points'],atol=1e-13)
            self.assertEqual(x.get('finger_mesh_forbidden'),y.get('finger_mesh_forbidden'))

    def test_pool_acceleration_preserves_identity_and_history(self):
        rng=np.random.default_rng(17)
        a=CandidateMemory(window=3,capacity=16);b=CandidateMemory(window=3,capacity=16,accelerated=True)
        for step in range(5):
            poses=np.repeat(np.eye(4)[None],100,axis=0)
            poses[:,:3,3]=rng.uniform(-.015,.015,(100,3))
            poses[:,:3,:3]=Rotation.from_euler('xyz',rng.uniform(-.2,.2,(100,3))).as_matrix()
            scores=rng.uniform(.4,1,100);evidence=[dict(compatible=True)]*100
            old=rng.uniform(.5,1,len(a.records));ev=[dict(compatible=True)]*len(old)
            for m in (a,b):m.update(old,copy.deepcopy(ev),poses,scores,copy.deepcopy(evidence))
            self.assertEqual([r['id'] for r in a.records],[r['id'] for r in b.records])
            self.assertEqual([r['history'] for r in a.records],[r['history'] for r in b.records])
            np.testing.assert_array_equal([r['pose'] for r in a.records],[r['pose'] for r in b.records])

    def test_weak_side_improvement_is_more_useful_than_strong_side(self):
        prior=[.8,.1]
        self.assertGreater(deficit_gain([.8,.3],prior,[1.]),deficit_gain([1.,.1],prior,[1.]))
        self.assertEqual(deficit_gain([.8,.1],prior,[1.]),0.)
        self.assertEqual(deficit_gain([1.,1.],[1.,1.],[1.]),0.)
        # Repeated path sightings are merged by max; they cannot add information.
        q=np.max([[.8,.3],[.8,.3]],axis=0)
        self.assertEqual(deficit_gain(q,prior,[1.]),deficit_gain([.8,.3],prior,[1.]))

    def test_thin_part_does_not_inherit_full_object_scale(self):
        rng=np.random.default_rng(4)
        rod=rng.uniform([-.003,-.003,-.08],[.003,.003,.08],(500,3))
        body=rng.uniform(-.05,.05,(500,3))
        self.assertLess(observed_part_scale(rod),observed_part_scale(body))
        self.assertGreaterEqual(observed_part_scale(rod),.0075*1.5)
        self.assertLessEqual(observed_part_scale(body),.025)
        np.testing.assert_allclose(combine_focused([1,3],[0,0],[0,0]),[.25,.75])


if __name__=='__main__':unittest.main()
