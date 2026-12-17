import unittest
import numpy as np
from active_grasp.contact_imagination import hypothesize_contacts


class ContactImaginationTests(unittest.TestCase):
    def setUp(self):
        self.intr=dict(fx=100,fy=100,cx=50,cy=50,width=100,height=100)
        self.points=np.array([[-.01,0,.1],[-.008,0,.101]])

    def infer(self,points=None,labels=None,depth=None):
        return hypothesize_contacts(self.points if points is None else points,
            [1,1] if labels is None else labels,[np.eye(4)],[.9],[1],
            [] if depth is None else [np.eye(4)],[] if depth is None else [depth],self.intr)

    def test_opposite_contact_is_speculative_and_does_not_mutate_observation(self):
        original=self.points.copy();h,m=self.infer()
        np.testing.assert_allclose(h['points'],[[.01,0,.1]])
        np.testing.assert_array_equal(self.points,original)
        self.assertFalse(m['execution_evidence'])

    def test_free_ray_refutes_hypothesis_but_occlusion_does_not(self):
        h,m=self.infer(depth=np.full((100,100),.3));self.assertEqual(m['rejected_free'],1)
        self.assertEqual(len(h['points']),0)
        h,m=self.infer(depth=np.full((100,100),.08));self.assertEqual(len(h['points']),1)

    def test_forbidden_or_already_bilateral_contacts_are_not_imagined_as_missing(self):
        h,_=self.infer(labels=[2,2]);self.assertEqual(len(h['points']),0)
        h,_=self.infer(points=np.array([[-.01,0,.1],[.01,0,.1]]),labels=[1,2])
        self.assertEqual(len(h['points']),0)


if __name__=='__main__':unittest.main()
