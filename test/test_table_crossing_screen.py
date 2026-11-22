import unittest
from unittest.mock import Mock, patch
import numpy as np
from active_grasp.observed_sweep_cost import ObservedHandSweepCost
import test_observed_motion_selection as selection_tests


class TableScreenTest(unittest.TestCase):
    def test_finite_footprint_and_clearance(self):
        model=object.__new__(ObservedHandSweepCost)
        model.grasp_hand=np.eye(4)
        model.hand_vertices=[np.array([[0.,0.,0.],[.01,.01,.04]])]
        prior=dict(height_m=0.,xy_min_m=[-.1,-.1],xy_max_m=[.1,.1])
        pose=np.eye(4)
        self.assertIsNotNone(model.strict_table_crossing(pose,prior))
        for pos in ([0.,0.,.2],[.2,0.,0.],[0.,0.,.048]):
            pose[:3,3]=pos
            self.assertIsNone(model.strict_table_crossing(pose,prior))

    def test_rejected_initial_candidate_does_not_consume_slot(self):
        selector=selection_tests.ObservedMotionSelectionTests()
        controller=selector.controller(1,cap=1)
        first=controller.eligible_candidates()[0]
        backup=dict(first,track_id=8)
        controller.screen_table_crossing=True
        controller.candidate_screening=True
        controller.policy.observed_sweep_model=Mock()
        controller.policy.observed_sweep_model.strict_table_crossing.side_effect=[{'link':'panda_hand'},{'link':'panda_hand'},None]
        def reject(c,*args):
            c.executor_log={}
            return 'no_motion_plan_found'
        with patch('active_grasp.candidate_screening.screen_candidates',return_value=([first,backup],{})):
            _,event,prepare=selector.run_selector(controller,reject)
        prepare.assert_called_once()
        self.assertEqual([c['track_id'] for c in event['candidates']],[8])
        self.assertEqual(list(event['table_crossing_rejections']),['0'])
