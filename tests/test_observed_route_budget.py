"""A failed route repair must neither exceed its budget nor leave a stale map."""
import time
import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock
from moveit_msgs.msg import CollisionObject
from robot_helpers.spatial import Transform
from active_grasp.author_execution import _execute_complete_approach


class ObservedRouteBudgetTests(unittest.TestCase):
    def setup_controller(self):
        moveit=Mock();moveit.scene.get_known_object_names.return_value=['measured_surface']
        moveit.plan.return_value=(False,None)
        author=NS(moveit=moveit,T_grasp_ee=Transform.identity(),postprocess=lambda p:p,gripper=Mock())
        author.gripper.read.return_value=.08
        controller=NS(executor_log={},bounded_execution=True,grasp_planning_time_s=.5,
                      camera_safety=Mock(),_apply=Mock())
        controller.camera_safety.return_value.world_objects.return_value=([],dict(points=10))
        return author,controller,NS(pose=Transform.t_[.4,0,.3])

    def assert_map_removed(self,controller):
        objects=controller._apply.call_args.args[0].world.collision_objects
        self.assertEqual([(o.id,o.operation) for o in objects],[('measured_surface',CollisionObject.REMOVE)])

    def test_map_time_is_charged_before_starting_repair_plan(self):
        author,c,g=self.setup_controller()
        result=_execute_complete_approach(author,c,g,True,observed_pregrasp_route=True,
                                          planning_deadline=time.monotonic()-.1)
        self.assertEqual(result,'pregrasp_repair_budget_exhausted')
        author.moveit.plan.assert_not_called();self.assert_map_removed(c)

    def test_failed_repair_cleans_measured_map(self):
        author,c,g=self.setup_controller()
        result=_execute_complete_approach(author,c,g,True,observed_pregrasp_route=True,
                                          planning_deadline=time.monotonic()+.4)
        self.assertEqual(result,'no_motion_plan_found');self.assert_map_removed(c)
        allowed=author.moveit.move_group.set_planning_time.call_args.args[0]
        self.assertGreater(allowed,.15);self.assertLessEqual(allowed,.4)


if __name__=='__main__':unittest.main()
