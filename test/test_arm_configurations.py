import time
import unittest
from unittest.mock import Mock, patch
from types import SimpleNamespace
import numpy as np
from scipy.spatial.transform import Rotation
from robot_helpers.spatial import Transform
from active_grasp.arm_configurations import ArmConfigurations
from active_grasp.observed_motion_selection import ObservedMotionCost
from active_grasp.author_execution import _execute_complete_approach


class ArmConfigurationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model=ArmConfigurations(ObservedMotionCost().robot)

    def test_distinct_arm_solutions_preserve_the_hand_pose(self):
        q=np.array([.3,.3,-.2,-1.9,.2,2.1,.5])
        target=Transform.from_matrix(self.model.pose(q))
        samples=self.model.sample(target,q,time.monotonic()+.2)
        self.assertGreaterEqual(len(samples),1)
        self.assertLessEqual(len(samples),2)
        for item in samples:
            actual=self.model.pose(item['q'])
            self.assertGreater(np.linalg.norm(item['q']-q),.12)
            self.assertLess(np.linalg.norm(actual[:3,3]-target.translation),.0002)
            self.assertLess(Rotation.from_matrix(actual[:3,:3]@target.rotation.as_matrix().T).magnitude(),.002)

    def test_exhausted_budget_does_not_call_ik(self):
        with patch.object(self.model.solver,'get_ik') as solve:
            self.assertEqual(self.model.sample(Transform.identity(),np.zeros(7),time.monotonic()-1),[])
            solve.assert_not_called()

    def test_selected_joint_branch_is_planned_without_changing_grasp_goal(self):
        author=SimpleNamespace(create_collision_scene=Mock(),postprocess=lambda p:p,
            T_grasp_ee=Transform.identity(),gripper=Mock(),moveit=Mock())
        preq=np.array([.3,.3,-.2,-1.9,.2,2.1,.5])
        trajectory=SimpleNamespace(joint_trajectory=SimpleNamespace(
            joint_names=[str(i) for i in range(7)],points=[SimpleNamespace(positions=preq)]))
        author.moveit.plan.return_value=(True,trajectory)
        author.moveit.scene.get_known_object_names.return_value=[]
        author.moveit.robot.get_current_state.return_value=SimpleNamespace(
            joint_state=SimpleNamespace(name=[str(i) for i in range(7)],position=np.zeros(7),
                                        header=SimpleNamespace(stamp=None)))
        author.moveit.move_group.compute_cartesian_path.return_value=(trajectory,.75)
        controller=SimpleNamespace(executor_log={},_apply=Mock())
        goal=Transform.t_[.5,.1,.3]
        result=_execute_complete_approach(author,controller,SimpleNamespace(pose=goal),True,preq)
        self.assertEqual(result,'approach_plan_incomplete')
        np.testing.assert_allclose(author.moveit.plan.call_args.args[0],preq)
        waypoint=author.moveit.move_group.compute_cartesian_path.call_args.args[0][0]
        np.testing.assert_allclose([waypoint.position.x,waypoint.position.y,waypoint.position.z],goal.translation)
        author.moveit.execute.assert_not_called()


if __name__=='__main__':unittest.main()
