"""The restored controller must not leak a table source across trials."""
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import numpy as np

from active_grasp.graspgen_policy import GraspGenPartPolicy


class KnownTableInputTest(unittest.TestCase):
    def test_calibration_bypasses_estimation_and_resets_for_control(self):
        policy = object.__new__(GraspGenPartPolicy)
        policy.T = 12
        policy.base_frame = 'panda_link0'
        policy.support_cost_weight = 10.
        policy.intrinsic = SimpleNamespace(fx=1., fy=1., cx=0., cy=0.)
        policy.bbox = SimpleNamespace(min=np.zeros(3), max=np.ones(3))
        policy.pending_labels = np.zeros((2, 2), dtype=int)
        policy.known_table_prior = dict(frame_id='panda_link0', height_m=.2,
                                        xy_min_m=[.2, -.3], xy_max_m=[.8, .3])
        with patch('active_grasp.graspgen_policy.SupportGraspCost'), \
             patch('active_grasp.graspgen_policy.PartTaskPolicy.activate'), \
             patch('active_grasp.graspgen_policy.PartTaskPolicy.integrate'), \
             patch('active_grasp.graspgen_policy.estimate_support', return_value=(.19, {'source':'test'})) as estimate:
            pose = SimpleNamespace(as_matrix=lambda:np.eye(4))
            policy.activate(None, None)
            policy.integrate(np.ones((2, 2)), pose, np.zeros(7))
            self.assertEqual(policy.support_height, .2)
            estimate.assert_not_called()
            policy.support_cost_cache['old'] = 'old'
            policy.known_table_prior = None
            policy.activate(None, None)
            self.assertIsNone(policy.support_info)
            self.assertFalse(policy.support_cost_cache)
            policy.integrate(np.ones((2, 2)), pose, np.zeros(7))
            estimate.assert_called_once()
            self.assertEqual(policy.support_height, .19)


if __name__ == '__main__':
    unittest.main()
