"""Bounded endpoint acknowledgement for the Bullet action adapter.

Only enabled for grasp execution; camera actions retain the existing adapter.
No motor forces, physics contacts or requested trajectory speeds are changed.
"""
import time
import numpy as np


def install_endpoint_feedback(cls):
    import rospy
    from control_msgs.msg import FollowJointTrajectoryResult
    original_goal, original_update = cls.action_goal_cb, cls.update

    def goal(self):
        original_goal(self)
        self.verify_endpoint = rospy.get_param('/bt_sim/verify_trajectory_goal', False)
        self.endpoint_started = None
        self.endpoint_samples = 0

    def update(self):
        if not getattr(self, 'verify_endpoint', False):
            return original_update(self)
        if not self.action_server.is_active():
            return
        if self.action_server.is_preempt_requested():
            q, _ = self.arm.get_state()
            self.arm.set_desired_joint_positions(q)
            self.action_server.set_preempted()
            return
        self.elapsed_time += self.dt
        self.arm.set_desired_joint_positions(self.m(min(self.elapsed_time, self.duration)))
        if self.elapsed_time < self.duration:
            return
        if self.endpoint_started is None:
            self.endpoint_started = time.monotonic()
        q, dq = self.arm.get_state()
        error = float(np.max(np.abs(q - self.m(self.duration))))
        settled = error <= .005 and float(np.max(np.abs(dq))) <= .03
        self.endpoint_samples = self.endpoint_samples + 1 if settled else 0
        if self.endpoint_samples >= 2:
            self.action_server.set_succeeded(FollowJointTrajectoryResult(error_code=0))
        elif time.monotonic() - self.endpoint_started >= .35:
            self.arm.set_desired_joint_positions(q)
            # Preserve a truthful joint-space action result. The task executor
            # may separately accept the measured Cartesian pose using its
            # existing tolerance and replan the following segment from reality.
            rospy.set_param('/bt_sim/last_endpoint_abort',dict(
                finished_epoch_s=time.time(),joint_error_rad=error,
                reason='joint_goal_tolerance'))
            result = FollowJointTrajectoryResult(
                error_code=FollowJointTrajectoryResult.GOAL_TOLERANCE_VIOLATED,
                error_string=f'Endpoint not settled in 0.35s; max joint error {error:.6f} rad')
            rospy.logwarn(result.error_string)
            self.action_server.set_aborted(result)

    cls.action_goal_cb, cls.update = goal, update
