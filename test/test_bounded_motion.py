import unittest
from types import SimpleNamespace
from unittest.mock import Mock,patch
import numpy as np
from active_grasp.trajectory_feedback import install_endpoint_feedback
from active_grasp.action_feasibility import plane_penetrations,ActionFeasibility
from active_grasp.author_execution import accept_measured_endpoint
from robot_helpers.spatial import Transform


class BoundedMotionTests(unittest.TestCase):
    def test_hand_blockage_is_limited_to_pregrasp_not_intended_approach_contact(self):
        model=ActionFeasibility.__new__(ActionFeasibility)
        trajectory=SimpleNamespace(joint_trajectory=SimpleNamespace(points=[
            SimpleNamespace(positions=np.zeros(7))]))
        with patch.object(model,'state_components',return_value=(0,97,{})):
            approach=model.evaluate(np.empty((0,3)),dict(approach=trajectory),{})
            pre=model.evaluate(np.empty((0,3)),dict(pre=trajectory),{})
        self.assertFalse(approach['pregrasp_hand_blocked'])
        self.assertTrue(pre['pregrasp_hand_blocked'])
        self.assertEqual(pre['pregrasp_deep_hand_points'],97)

    def controller(self,q,dq=None):
        class Adapter:
            def action_goal_cb(self):
                self.duration=.1;self.dt=.04;self.elapsed_time=0.
                self.m=lambda t:np.ones(7)*t
            def update(self):
                self.legacy_called=True
        install_endpoint_feedback(Adapter)
        c=Adapter();c.arm=Mock();c.arm.get_state.return_value=(np.array(q),np.zeros(7) if dq is None else dq)
        c.action_server=Mock();c.action_server.is_active.return_value=True
        c.action_server.is_preempt_requested.return_value=False
        with patch('rospy.get_param',return_value=True):c.action_goal_cb()
        return c

    def test_non_integral_duration_sends_exact_endpoint_and_waits_for_measurement(self):
        c=self.controller(np.ones(7)*.08)
        with patch('active_grasp.trajectory_feedback.time.monotonic',return_value=1.):
            for _ in range(3):c.update()
            np.testing.assert_allclose(c.arm.set_desired_joint_positions.call_args.args[0],.1)
            c.action_server.set_succeeded.assert_not_called()
            c.arm.get_state.return_value=(np.ones(7)*.1,np.zeros(7))
            c.update();c.update()
        c.action_server.set_succeeded.assert_called_once()

    def test_blocked_goal_has_bounded_wait_and_stops_pushing(self):
        c=self.controller(np.ones(7)*.08)
        with patch('active_grasp.trajectory_feedback.time.monotonic',side_effect=[1.,1.,1.4]),patch('rospy.logwarn'),patch('rospy.set_param'):
            for _ in range(4):c.update()
        c.action_server.set_aborted.assert_called_once()
        c.action_server.set_succeeded.assert_not_called()
        np.testing.assert_allclose(c.arm.set_desired_joint_positions.call_args.args[0],.08)

    def test_table_check_covers_arm_and_respects_known_footprint(self):
        prior=dict(height_m=.2,xy_min_m=[.2,-.3],xy_max_m=[.8,.3])
        names=['panda_link6','panda_hand','panda_link0']
        meshes=[np.array([[.5,0,.19],[.5,0,.22]]),np.array([[.5,0,.25]]),np.array([[0,0,.1]])]
        d=plane_penetrations(names,meshes,[np.eye(4)]*3,prior)
        self.assertAlmostEqual(d['panda_link6'],.01)
        self.assertEqual(d['panda_hand'],0)
        self.assertNotIn('panda_link0',d)

    def test_joint_abort_does_not_override_existing_cartesian_task_tolerance(self):
        c=SimpleNamespace(moveit=Mock(),executor_log={})
        status=dict(reason='joint_goal_tolerance',finished_epoch_s=12.,joint_error_rad=.0069)
        with patch('rospy.get_param',return_value=status),patch(
                'active_grasp.author_execution.from_pose_msg',return_value=Transform.t_[.0025,0,0]):
            self.assertTrue(accept_measured_endpoint(c,Transform.identity(),'approach',11.))
            self.assertFalse(accept_measured_endpoint(c,Transform.identity(),'approach',13.))
        with patch('rospy.get_param',return_value=status),patch(
                'active_grasp.author_execution.from_pose_msg',return_value=Transform.t_[.039,0,0]):
            self.assertFalse(accept_measured_endpoint(c,Transform.identity(),'approach',11.))


if __name__=='__main__':unittest.main()
