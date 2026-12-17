"""Ensure an observation failure cannot leave a camera motion active."""
from pathlib import Path
import sys
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import active_grasp
active_grasp.__path__.append(str(Path(__file__).resolve().parents[1]/'src/active_grasp'))
from active_grasp.planned_camera import PlannedCameraController


class ShutdownTests(unittest.TestCase):
    def controller(self):
        stopped = threading.Event()
        controller = object.__new__(PlannedCameraController)
        controller.policy_rate = 4
        controller.stop_reason = None
        controller.moveit = SimpleNamespace(
            execute=lambda _: stopped.wait(timeout=2),
            move_group=SimpleNamespace(stop=stopped.set))
        return controller, stopped

    @patch('active_grasp.planned_camera.rospy.is_shutdown', return_value=False)
    @patch('active_grasp.planned_camera.rospy.Rate', return_value=SimpleNamespace(sleep=lambda: None))
    def test_perception_exception_stops_worker(self, *_):
        controller, stopped = self.controller()
        def fail(_):
            raise RuntimeError('simulated missing camera transform')
        controller.observe = fail
        with self.assertRaisesRegex(RuntimeError,'missing camera transform'):
            controller.execute_observation_path(None)
        self.assertTrue(stopped.is_set())

    @patch('active_grasp.planned_camera.rospy.is_shutdown', return_value=False)
    @patch('active_grasp.planned_camera.rospy.Rate', return_value=SimpleNamespace(sleep=lambda: None))
    def test_stable_grasp_cancels_remaining_path(self, *_):
        controller, stopped = self.controller()
        def stable(_):
            controller.stop_reason = 'quality_history_stable'
        controller.observe = stable
        result = controller.execute_observation_path(None)
        self.assertTrue(result['cancelled_for_stop'])
        self.assertTrue(stopped.is_set())


if __name__ == '__main__':
    unittest.main()
