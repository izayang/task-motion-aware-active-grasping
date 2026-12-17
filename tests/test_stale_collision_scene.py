"""Regression: a re-clustered target must not leave its old hull as an obstacle."""
from pathlib import Path
from types import SimpleNamespace
import unittest

import active_grasp
active_grasp.__path__.append(str(Path(__file__).resolve().parents[1]/'src/active_grasp'))
from active_grasp.checked_executor import CheckedGraspController
from moveit_msgs.msg import CollisionObject


class StaleSceneTest(unittest.TestCase):
    def test_replaces_world_when_clusters_disappear_or_change_ids(self):
        controller=object.__new__(CheckedGraspController)
        world={name:'old' for name in ['support','object_1','object_15']}
        controller.policy=SimpleNamespace(tsdf=SimpleNamespace(voxel_size=.0075))
        controller.moveit=SimpleNamespace(scene=SimpleNamespace(get_known_object_names=lambda:list(world)))
        controller.get_scene=lambda _:SimpleNamespace(scene=SimpleNamespace(allowed_collision_matrix=object()))
        controller._cleanup=lambda _:None
        def reconstruct():
            controller.observed_objects=[CollisionObject(id=name,operation=CollisionObject.ADD)
                                         for name in ['support','object_1','object_2']]
        def apply(scene):
            for obj in scene.world.collision_objects:
                if obj.operation==CollisionObject.REMOVE:
                    world.pop(obj.id,None)
                else:
                    world[obj.id]='new'
        controller.create_collision_scene=reconstruct
        controller._apply=apply
        # End after scene application, before any robot action; exercise the
        # real executor's update, including its target-unresolved exit path.
        self.assertEqual(controller.execute_checked_grasp(None),'target_geometry_unresolved')
        self.assertEqual(world,{'support':'new','object_1':'new','object_2':'new'})
        self.assertEqual(controller.executor_log['removed_stale_world_ids'],['object_15'])


if __name__=='__main__':
    unittest.main()
