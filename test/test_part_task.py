"""Guard visible-only memory, bilateral semantics, and optional directions."""
import unittest
from types import SimpleNamespace
import numpy as np
from active_grasp.part_task import PartTask,ObservedPartMap,contact_estimates


class PartTaskTests(unittest.TestCase):
    def test_map_keeps_past_visible_points_without_filling_hidden_surface(self):
        m=ObservedPartMap();K=SimpleNamespace(fx=100.,fy=100.,cx=0.,cy=0.)
        m.integrate(np.full((2,2),.5),np.array([[1,0],[0,0]]),np.eye(4),K)
        self.assertEqual(len(m.points),1)
        m.integrate(np.full((2,2),.5),np.array([[0,0],[0,2]]),np.eye(4),K)
        self.assertEqual(set(m.labels),{1,2});self.assertEqual(len(m.points),2)
        self.assertEqual(len(m.allowed_points(PartTask('handle',(1,)))),1)

    def test_nearby_allowed_part_cannot_override_closer_forbidden_surface(self):
        m=ObservedPartMap();m.points=np.array([[0,.02,.045],[0,-.02,.045],[.004,.02,.045]])
        m.labels=np.array([2,1,1]);m.tree=__import__('scipy').spatial.cKDTree(m.points)
        keep,e=contact_estimates([[0,0,0]],[np.eye(3)],[.04],m,PartTask('handle',(1,)))
        self.assertFalse(keep[0]);self.assertEqual(set(e['labels'][0]),{1,2})
        keep,_=contact_estimates([[0,0,0]],[np.eye(3)],[.04],m,PartTask('union',(1,2)))
        self.assertTrue(keep[0])

    def test_no_visible_part_never_authorizes_a_grasp(self):
        keep,_=contact_estimates([[0,0,0]],[np.eye(3)],[.04],ObservedPartMap(),PartTask('handle',(1,)))
        self.assertFalse(keep[0])

    def test_direction_defaults_to_unconstrained(self):
        self.assertEqual(PartTask('handle',(1,)).approach,'unconstrained')
        self.assertEqual(PartTask('handle',(1,),'side').approach,'side')
        with self.assertRaises(ValueError):PartTask('handle',(1,),'front_left')


if __name__=='__main__':unittest.main()
