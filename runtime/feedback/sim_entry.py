"""Shared simulator transport fix; author policy and physics are unchanged.

The author's trajectory mock ignores action cancellation. Stop the desired
joint command at the measured configuration and acknowledge PREEMPTED, so an
online observation stop cannot leave a camera trajectory running.
"""
from pathlib import Path
import runpy


def cancellable_update(original):
    def update(self):
        if self.action_server.is_active() and self.action_server.is_preempt_requested():
            q,_=self.arm.get_state()
            self.arm.set_desired_joint_positions(q)
            self.action_server.set_preempted()
            return
        return original(self)
    return update


if __name__=='__main__':
    root=Path(__file__).resolve().parents[2]
    author=runpy.run_path(str(root/'scripts/bt_sim_node.py'),run_name='author_sim')
    cls=author['JointTrajectoryControllerPlugin']
    cls.update=cancellable_update(cls.update)
    from active_grasp.trajectory_feedback import install_endpoint_feedback
    install_endpoint_feedback(cls)
    author['main']()
