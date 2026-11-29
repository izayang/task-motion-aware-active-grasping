import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

from active_grasp.observed_obstacles import check_final_approach
from active_grasp.recovery_observation import choose_recovery


class ProposalRecoveryTests(unittest.TestCase):
    def test_known_block_selects_new_track_without_reobserving(self):
        controller = Mock()
        controller.feedback_trace = [{}]
        controller.validation_trace = [{'candidates': [{'track_id': 2, 'result': 'known_geometry_blocked'}]}]
        controller.eligible_candidates.return_value = [{'track_id': 3}]
        choose_recovery(controller)
        self.assertEqual(controller.stop_reason, 'quality_history_stable')
        self.assertEqual(controller.feedback_trace[-1]['recovery_decision'], 'validate_alternative_now')

    def test_missing_plan_uses_only_samples_without_surface_or_free_evidence(self):
        pose = np.eye(4)
        pose[2, 3] = .4
        controller = Mock()
        controller.feedback_trace = [{}]
        controller.validation_trace = [{'candidates': [
            {'track_id': 1, 'result': 'no_motion_plan_found', 'pose': pose.tolist()}]}]
        controller.eligible_candidates.return_value = []
        controller.policy.support_height = .2
        def free(points, *args, **kwargs):
            return points[:, 1] < 0.
        with patch('active_grasp.recovery_observation.seen_free', side_effect=free), \
             patch('active_grasp.recovery_observation.obstacle_map') as obstacles:
            obstacles.return_value.surfaces.return_value = np.array([[0., .035, .345]])
            choose_recovery(controller)
        points = controller.unknown_points
        self.assertGreater(len(points), 0)
        self.assertTrue((points[:,1] > 0.).all())
        self.assertTrue((np.linalg.norm(points-[0.,.035,.345],axis=1) > .0075).all())
        self.assertEqual(controller.feedback_trace[0]['recovery_decision'], 'observe_approach')

    def test_final_approach_checks_hand_and_arm_on_the_obstacle_only_map(self):
        controller = Mock()
        controller.camera_safety.return_value.check.return_value = {'blocked': False}
        states = [[0.] * 7, [.05] * 7]
        trajectory = SimpleNamespace(joint_trajectory=SimpleNamespace(points=[
            SimpleNamespace(positions=q) for q in states]))
        with patch('active_grasp.observed_obstacles.obstacle_map') as obstacles:
            surface = obstacles.return_value.surfaces.return_value
            check_final_approach(controller,trajectory)
            controller.camera_safety.return_value.check.assert_called_once_with(surface, states, padding=0.)
