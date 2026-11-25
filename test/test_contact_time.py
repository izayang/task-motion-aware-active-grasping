from types import SimpleNamespace
import unittest
from unittest.mock import patch
import numpy as np
from active_grasp import contact_time as m
from active_grasp.focused_contact import combine_focused

class ContactTimeTests(unittest.TestCase):
    def setUp(self):
        self.c=SimpleNamespace(rule='discounted_gain',metric='trajectory_time',weight=.25,reference_cost=1.,exponent=1.)
        self.paths=[dict(duration_s=9.),dict(duration_s=6.)]
        self.region=np.array([2.,1.]);self.contacts=np.array([.2,.1])
        self.info=combine_focused([1.,1.],self.region,self.contacts)
    def run_cost(self,progress):
        return m.contact_time_costs(self.info,self.region,self.contacts,progress,self.paths,self.c)
    def test_endpoint_only_exactly_retains_whole_path_cost(self):
        result=self.run_cost({0:[dict(t=9.,contact_gain=.2)],1:[dict(t=6.,contact_gain=.1)]})
        self.assertAlmostEqual(result[0]['equivalent_cost_s'],9.)
        self.assertAlmostEqual(result[1]['equivalent_cost_s'],6.)
    def test_earlier_same_evidence_receives_more_value(self):
        early=self.run_cost({0:[dict(t=3.,contact_gain=.2),dict(t=9.,contact_gain=.2)]})[0]
        late=self.run_cost({0:[dict(t=6.,contact_gain=.2),dict(t=9.,contact_gain=.2)]})[0]
        self.assertLess(early['equivalent_cost_s'],late['equivalent_cost_s'])
        self.assertLess(late['equivalent_cost_s'],9.)
        self.assertGreater(early['equivalent_cost_s'],3.) # geometry/region still at endpoint
    def test_duplicate_evidence_is_not_counted_twice(self):
        a=self.run_cost({0:[dict(t=3.,contact_gain=.2),dict(t=9.,contact_gain=.2)]})
        b=self.run_cost({0:[dict(t=3.,contact_gain=.2),dict(t=6.,contact_gain=.2),dict(t=9.,contact_gain=.2)]})
        self.assertEqual(a[0]['equivalent_cost_s'],b[0]['equivalent_cost_s'])
    def test_zero_region_matches_existing_mixture(self):
        region=np.zeros(2);information=combine_focused([0.,0.],region,self.contacts)
        result=m.contact_time_costs(information,region,self.contacts,{0:[dict(t=3.,contact_gain=.2),dict(t=9.,contact_gain=.2)]},self.paths,self.c)
        self.assertAlmostEqual(result[0]['equivalent_cost_s'],3.)
    def test_unqueried_path_gets_no_cost_override(self):
        self.assertEqual(set(self.run_cost({0:[dict(t=9.,contact_gain=.2)]})),{0})
        self.assertEqual(m.contact_time_costs(self.info,self.region,[0.,0.],{},self.paths,self.c),{})
    def test_bad_cumulative_evidence_is_rejected(self):
        with self.assertRaises(ValueError):self.run_cost({0:[dict(t=3.,contact_gain=.2),dict(t=9.,contact_gain=.1)]})
        with self.assertRaises(ValueError):self.run_cost({0:[dict(t=10.,contact_gain=.2)]})

    def test_controller_uses_discount_without_shortening_the_executed_path(self):
        from active_grasp.part_controller import PartGraspController
        from active_grasp.motion_cost import MotionCostConfig
        from robot_helpers.spatial import Transform
        import copy
        controller=object.__new__(PartGraspController)
        controller.contact_path_samples=True;controller.contact_time_discount=True
        controller.camera_safety_enabled=False
        controller.configure_motion_objective(MotionCostConfig(weight=.25,rule='discounted_gain',exponent=1.),
            cost_provider=lambda p:p.get('information_equivalent_cost_s',p['duration_s']))
        context=dict(prior=np.zeros(2),qualities=np.array([[.8,.8]]),weights=np.ones(1),
                     points=np.zeros((2,3)),normals=np.zeros((2,3)),scene=np.empty((0,3)),
                     target=np.empty((0,3)),intrinsic={})
        controller.policy=SimpleNamespace(focused_context=context,base_frame='base',cam_frame='camera',
            self_mask=SimpleNamespace(transforms=lambda q:dict(base=np.eye(4),camera=np.eye(4))))
        paths=[dict(feasible=True,checked=True,duration_s=6.,joint_path_rad=1.,
                    points=[dict(t=t,q=[0.]*7) for t in [0.,2.,4.,6.]])]
        original=copy.deepcopy(paths)
        with patch('active_grasp.focused_contact.contact_quality',return_value=np.array([.8,.8])):
            gains,metadata=controller.information_for_paths([Transform.identity()],paths,np.array([1.]),
                np.array([1.]),dict(contact_gains=[.8],region_gains=[1.]))
        self.assertLess(paths[0]['information_equivalent_cost_s'],6.)
        self.assertEqual(paths[0]['points'],original[0]['points'])
        self.assertEqual(paths[0]['duration_s'],6.)
        self.assertEqual(metadata['chosen'],0)
        self.assertTrue(metadata['time_discount'][0]['not_a_stopping_time_prediction'])

if __name__=='__main__':unittest.main()
