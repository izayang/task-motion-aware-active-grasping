import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

from active_grasp.observed_motion_selection import select_feasible_candidate
from robot_helpers.spatial import Transform


class ObservedMotionSelectionTests(unittest.TestCase):
    def controller(self, count, cap=4):
        cloud = SimpleNamespace(points=np.empty((0, 3)))
        candidates = [dict(track_id=i, quality=.9, voxel_index=(0, 0, 0),
                           grasp=SimpleNamespace(pose=Transform.identity(), width=.04))
                      for i in range(count)]
        policy = SimpleNamespace(world_tsdf=Mock(get_scene_cloud=Mock(return_value=cloud)),
            world_origin=np.zeros(3), support_height=.2, views=[0]*12, known_table_prior={})
        return SimpleNamespace(policy=policy, eligible_candidates=lambda: candidates,
            author_candidate_limit=cap, motion_check_budget_s=1.5, validation_trace=[],
            phase_callback=Mock(), observed_execution_collision=True)

    def run_selector(self, controller, prepare, clock=None):
        with patch('active_grasp.observed_execution.ObservedExecutionScene'), patch(
            'active_grasp.observed_execution.prepare_observed_action', side_effect=prepare
        ) as prepare_mock, patch('active_grasp.observed_motion_selection.time.monotonic',
                                 side_effect=clock or (lambda: 0.)):
            result = select_feasible_candidate(controller)
        return result, controller.validation_trace[-1], prepare_mock

    def test_pool_and_cap_are_recorded_from_actual_queue(self):
        for count, expected in ((4, 'pool_exhausted'), (5, 'candidate_cap_reached')):
            with self.subTest(count=count):
                controller = self.controller(count)
                def reject(c, *_args):
                    c.executor_log = {}
                    return 'no_motion_plan_found'

                result, event, prepare = self.run_selector(controller, reject)
                self.assertIsNone(result)
                self.assertEqual(event['stop_trigger'], expected)
                self.assertEqual(event['remaining_primary_track_ids'], list(range(4, count)))
                self.assertEqual(prepare.call_count, 4)
                self.assertEqual(controller.validation_terminal_reason, 'planning_budget_exhausted')

    def test_time_gate_preserves_undispatched_candidate(self):
        controller = self.controller(2)
        now = 0.

        def reject(c, *_args):
            nonlocal now
            c.executor_log = {}
            now = 1.38
            return 'no_motion_plan_found'

        _, event, prepare = self.run_selector(controller, reject, lambda: now)
        self.assertEqual(event['stop_trigger'], 'time_budget_exceeded')
        self.assertEqual(event['blocked_plan_dispatch']['track_id'], 1)
        self.assertEqual(event['remaining_primary_track_ids'], [1])
        prepare.assert_called_once()

    def test_strict_approach_failure_can_use_same_pose_with_another_ik(self):
        controller = self.controller(1)
        controller.arm_configurations = True
        controller.postprocess = lambda pose: pose
        controller.T_grasp_ee = Transform.identity()
        reference = [.1]*7
        alternative = [.2]*7
        controller.arm_configuration_model = Mock(sample=Mock(return_value=[{'q': alternative}]))
        controller.action_feasibility_model = Mock(evaluate=Mock(return_value=dict(
            gross_table_blocked=False, table_severity=0., deep_arm_points=0)))
        point = SimpleNamespace(time_from_start=SimpleNamespace(to_sec=lambda: .2), positions=alternative)
        trajectory = SimpleNamespace(joint_trajectory=SimpleNamespace(points=[point]))

        def prepare(c, _grasp, _scene, pregrasp_joints=None):
            c.executor_log = {}
            if pregrasp_joints is None:
                c.executor_log['pregrasp_end_joints'] = reference
                return 'strict_approach_plan_incomplete'
            return dict(pre=trajectory, approach=trajectory, retreat=trajectory, target=Transform.identity())

        result, event, calls = self.run_selector(controller, prepare)
        self.assertIsNotNone(result)
        self.assertEqual(calls.call_count, 2)
        self.assertEqual(calls.call_args.kwargs['pregrasp_joints'], alternative)
        self.assertEqual(controller.arm_configuration_model.sample.call_args.args[1], reference)
        self.assertEqual(event['candidates'][0]['alternative_ik_trigger'], 'strict_approach_plan_incomplete')
        self.assertEqual(event['selected_rank'], 1)


if __name__ == '__main__':
    unittest.main()
