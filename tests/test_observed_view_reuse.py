"""Do not ask the robot to reacquire contact evidence already in saved depth."""
import unittest
from pathlib import Path
from unittest.mock import patch
import numpy as np
from scipy.spatial.transform import Rotation
import active_grasp
active_grasp.__path__.append(str(Path(__file__).resolve().parents[1]/'src/active_grasp'))
from active_grasp.focused_contact import observed_view_matches,focused_utilities


class ObservedViewReuseTests(unittest.TestCase):
    def test_translation_and_orientation_both_must_match(self):
        p=np.eye(4);translated=p.copy();translated[0,3]=.006
        rotated=p.copy();rotated[:3,:3]=Rotation.from_euler('z',2,degrees=True).as_matrix()
        self.assertEqual(observed_view_matches([p,translated,rotated],[p]),[[0],[],[]])

    def test_empty_history_does_not_discount_a_view(self):
        self.assertEqual(observed_view_matches([np.eye(4)],[]),[[]])

    def test_saved_depth_overrules_optimistic_ray_prediction_at_revisited_pose(self):
        # Both hypotheses can be new. Reprojecting the stored depth confirms
        # only one contact; the coarse geometry predictor incorrectly says both
        # contacts will be visible if the robot returns to the SAME pose.
        pose=np.eye(4);new_view=pose.copy();new_view[0,3]=.1
        tracks=[dict(id=19,pose=pose,priority=.9,evidence=dict(points=np.array([[-.02,0,.5],[.02,0,.5]])))]
        args=(tracks,[pose,new_view],np.empty((0,3)),np.empty((0,3)),[pose],[np.ones((2,2))],{})
        with patch('active_grasp.focused_contact.observed_quality',return_value=np.array([.8,0.])),patch('active_grasp.focused_contact.contact_quality',return_value=np.array([.9,.9])):
            raw,_,_=focused_utilities(*args)
            fixed,meta,_=focused_utilities(*args,reuse_view_evidence=True)
        self.assertGreater(raw[0],0);self.assertEqual(fixed[0],0);self.assertEqual(fixed[1],raw[1])
        self.assertEqual(meta['observed_view_reuse']['matched_frames'],[[1],[]])


if __name__=='__main__':unittest.main()
