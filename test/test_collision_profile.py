"""The relaxed phase disables only the extra evidence gate/dilation."""
import unittest
from types import SimpleNamespace
from unittest.mock import patch
from active_grasp.collision_profile import configure_collision_profile
from active_grasp.grasp_validation import GraspValidation


class CollisionProfileTests(unittest.TestCase):
    def test_relaxed_skips_depth_query_without_claiming_observed_free(self):
        controller = object.__new__(GraspValidation)
        configure_collision_profile(controller, 'observed_geometry_only')
        with patch('active_grasp.grasp_validation.corridor_evidence') as query:
            unknown, evidence = controller.corridor_evidence([])
        query.assert_not_called()
        self.assertEqual(unknown.shape, (0, 3))
        self.assertFalse(evidence['check_enabled'])
        self.assertEqual(evidence['free_samples'], 0)
        self.assertEqual(controller.environment_padding, 0.)

    def test_strict_restores_historical_gate_and_uses_sensor_evidence(self):
        controller = object.__new__(GraspValidation)
        controller.policy = SimpleNamespace()
        configure_collision_profile(controller, 'observed_geometry_only')
        config = configure_collision_profile(controller, 'strict_depth_evidence')
        self.assertEqual(controller.minimum_corridor_free, .9)
        self.assertEqual(controller.environment_padding, .0075)
        self.assertTrue(config['known_geometry_collision_check'])
        self.assertTrue(config['physical_contacts'])
        with patch('active_grasp.grasp_validation.corridor_evidence', return_value='queried') as query:
            self.assertEqual(controller.corridor_evidence(['path']), 'queried')
        query.assert_called_once_with(controller.policy, ['path'])


if __name__ == '__main__':
    unittest.main()
