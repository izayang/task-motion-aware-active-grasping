"""Geometric checks for contact visibility and task-dependent observation."""
from pathlib import Path
from types import SimpleNamespace
import sys
import unittest
import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/active_grasp'))
from task_contact_score import (contact_hypotheses,predicted_visibility,
    observed_quality,contact_utilities,combine_information)


class ContactInformationTest(unittest.TestCase):
    def test_task_changes_contacts_without_changing_prediction(self):
        p=SimpleNamespace(qual=np.zeros((24,24,24)),rot=np.zeros((4,24,24,24)),width=np.full((24,24,24),4.))
        for ids,rotation in [((8,8,12),Rotation.from_euler('x',180,degrees=True)),
                             ((18,8,12),Rotation.from_euler('x',90,degrees=True))]:
            p.qual[ids]=.7;p.rot[(slice(None),)+ids]=rotation.as_quat()
        top=contact_hypotheses(p,.01,np.eye(4),np.zeros(3),np.ones(3),'top')
        side=contact_hypotheses(p,.01,np.eye(4),np.zeros(3),np.ones(3),'side')
        self.assertEqual(top['grasp_count'],1);self.assertEqual(side['grasp_count'],1)
        np.testing.assert_allclose(top['normals'][:,2],0.,atol=1e-7)
        np.testing.assert_allclose(abs(side['normals'][:,2]),1.)
        self.assertFalse(np.allclose(top['points'],side['points']))
        all_directions=contact_hypotheses(p,.01,np.eye(4),np.zeros(3),np.ones(3),'unconstrained')
        self.assertEqual(all_directions['grasp_count'],2)

    def test_only_an_intervening_surface_blocks_the_contact(self):
        c=np.zeros(3);points=np.array([[0.,0.,1.]])
        self.assertFalse(predicted_visibility(c,points,np.array([[0.,0.,.5]]))[0])
        self.assertTrue(predicted_visibility(c,points,np.array([[0.,0.,1.5]]))[0])
        self.assertTrue(predicted_visibility(c,points,np.array([[.03,0.,.5]]))[0])

    def test_past_depth_confirms_contact_and_removes_repeat_information(self):
        points=np.array([[0.,0.,1.]]);normals=np.array([[0.,0.,-1.]])
        intr=dict(width=10,height=10,fx=10,fy=10,cx=5,cy=5)
        pose=np.eye(4);depth=np.ones((10,10))
        prior=observed_quality(points,normals,[pose],[depth],intr)
        np.testing.assert_allclose(prior,[1.])
        hidden=observed_quality(points,normals,[pose],[depth*.5],intr)
        np.testing.assert_allclose(hidden,[0.])
        h=dict(points=points,normals=normals,weights=np.ones(1),grasp_count=1,raw_compatible_count=1)
        score,_=contact_utilities(h,[pose],np.empty((0,3)),[pose],[depth],intr)
        np.testing.assert_allclose(score,[0.])

    def test_task_information_can_reverse_geometric_ranking(self):
        g=np.array([1.,3.])
        self.assertEqual(int(np.argmax(g)),1)
        self.assertEqual(int(np.argmax(combine_information(g,[1.,0.]))),0)
        np.testing.assert_allclose(combine_information(g,[0.,0.]),g/g.sum())


if __name__=='__main__':
    unittest.main()
