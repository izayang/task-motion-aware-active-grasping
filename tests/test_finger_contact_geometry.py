import unittest
import numpy as np
from active_grasp.finger_contact_geometry import FingerContactGeometry
from active_grasp.graspgen_geometry import contact_evidence


class FingerContactTests(unittest.TestCase):
    def test_observed_forbidden_proximal_surface_cannot_pass_tip_only_rule(self):
        points=np.array([[-.01,0,.10],[.01,0,.10],[.035,0,.075]])
        labels=np.array([1,1,2]);poses=[np.eye(4)]
        evidence=contact_evidence(points,labels,poses,[1])
        self.assertTrue(evidence[0]['compatible'])
        geometry=FingerContactGeometry()
        self.assertEqual(geometry.veto_known_forbidden(points,labels,poses,evidence,[1]),1)
        self.assertFalse(evidence[0]['compatible'])

    def test_no_unseen_geometry_requirement_is_added(self):
        points=np.array([[-.01,0,.10],[.01,0,.10]])
        labels=np.array([1,1]);poses=[np.eye(4)]
        evidence=contact_evidence(points,labels,poses,[1])
        self.assertEqual(FingerContactGeometry().veto_known_forbidden(points,labels,poses,evidence,[1]),0)
        self.assertTrue(evidence[0]['compatible'])


if __name__=='__main__':unittest.main()
