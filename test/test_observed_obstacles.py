import unittest
from types import SimpleNamespace

import numpy as np

from active_grasp.observed_obstacles import ObservedObstacles
from active_grasp.camera_safety import CameraSafety


class ObservedObstacleTests(unittest.TestCase):
    def policy(self):
        return SimpleNamespace(
            depth_frames=[np.array([[.4, .4, .2, .4, np.nan]])],
            part_frames=[np.array([[0, 1, 0, 0, 0]])],
            camera_frames=[np.eye(4)], joint_frames=[np.zeros(7)],
            rays=np.array([[[0., 0., 1.], [.1, 0., 1.], [.2, 0., 1.],
                            [.3, 0., 1.], [.4, 0., 1.]]]),
            support_height=.2,
            self_mask=SimpleNamespace(mask=lambda pts, q:pts[:, 0]>.1))

    def test_visible_obstacles_only_and_no_hidden_target_geometry(self):
        model=ObservedObstacles();p=self.policy()
        np.testing.assert_allclose(model.surfaces(p),[[0.,0.,.4]])

    def test_accumulates_past_obstacles_and_resets_between_scenes(self):
        model=ObservedObstacles();p=self.policy()
        model.surfaces(p)
        p.depth_frames.append(np.full((1,5),.5))
        p.part_frames.append(np.array([[0,1,1,1,1]]))
        p.camera_frames.append(np.eye(4));p.joint_frames.append(np.zeros(7))
        self.assertEqual(len(model.surfaces(p)),2)
        p.depth_frames=[np.full((1,5),.6)];p.part_frames=[np.array([[0,1,1,1,1]])]
        np.testing.assert_allclose(model.surfaces(p),[[0.,0.,.6]])

    def test_missing_labels_cannot_silently_remove_obstacles(self):
        p=self.policy();p.part_frames=[]
        with self.assertRaises(ValueError):ObservedObstacles().surfaces(p)


class TransitContactPolicyTests(unittest.TestCase):
    def guard(self):
        equations=np.array([[1,0,0,-.05],[-1,0,0,-.05],[0,1,0,-.05],
                            [0,-1,0,-.05],[0,0,1,-.05],[0,0,-1,-.05]],float)
        def transforms(q):
            arm=np.eye(4);arm[0,3]=q[0]
            return {'panda_hand':np.eye(4),'panda_link6':arm}
        model=SimpleNamespace(names=['panda_hand','panda_link6'],
            equations=np.r_[equations,equations],offsets=np.array([0,6,12]),
            bounds=np.array([[[-.05]*3,[.05]*3]]*2),
            robot=SimpleNamespace(transforms=transforms,
                hulls=[('panda_hand',np.eye(4)),('panda_link6',np.eye(4))]))
        return CameraSafety(model)

    def test_camera_still_rejects_hand_contact(self):
        check=self.guard().check(np.zeros((1,3)),[[.2]*7])
        self.assertTrue(check['blocked'])
        self.assertIn('panda_hand',check['link_points'])

    def test_transit_retains_and_scores_hand_overlap(self):
        check=self.guard().check(np.zeros((1,3)),[[.2]*7],
            soft_contact_links=('panda_hand',))
        self.assertFalse(check['blocked'])
        self.assertGreater(check['soft_contact_cost'],0.)
        self.assertEqual(check['soft_contact_points'],{'panda_hand':1})

    def test_early_soft_hand_contact_does_not_hide_later_arm_collision(self):
        check=self.guard().check(np.zeros((1,3)),[[.2]*7,[0.]*7],
            soft_contact_links=('panda_hand',))
        self.assertTrue(check['blocked'])
        self.assertGreater(check['checked_states'],1)
        self.assertIn('panda_link6',check['link_points'])

class LiftSceneTests(unittest.TestCase):
    def scenario(self, blocked):
        from unittest.mock import Mock,patch
        from moveit_msgs.msg import CollisionObject,AllowedCollisionMatrix
        from robot_helpers.spatial import Transform
        from active_grasp.observed_obstacles import plan_observed_lift
        old=CollisionObject(id='old_world');obstacle=CollisionObject(id='transit_obstacle')
        world={old.id:old};saved=AllowedCollisionMatrix();acms=[]
        def apply(scene):
            acms.append(scene.allowed_collision_matrix)
            for obj in scene.world.collision_objects:
                if obj.operation==CollisionObject.REMOVE:world.pop(obj.id,None)
                else:world[obj.id]=obj
        moveit=Mock();moveit.scene.get_objects.side_effect=lambda:dict(world)
        moveit.scene.get_known_object_names.side_effect=lambda:list(world)
        motion=SimpleNamespace(joint_trajectory=SimpleNamespace(points=[SimpleNamespace(positions=[0.]*7)]))
        worlds=[]
        def cartesian(*args,**kwargs):
            worlds.append(list(world));self.assertTrue(kwargs['avoid_collisions'])
            return motion,0. if len(worlds)==1 else 1.
        moveit.move_group.compute_cartesian_path.side_effect=cartesian
        moveit.move_group.retime_trajectory.return_value=motion
        c=SimpleNamespace(moveit=moveit,_apply=apply,get_scene=lambda _:SimpleNamespace(
            scene=SimpleNamespace(allowed_collision_matrix=saved)))
        with patch('active_grasp.observed_obstacles.obstacle_map',return_value=SimpleNamespace(
                    world_objects=lambda c:([obstacle],{}))),patch(
                    'active_grasp.observed_obstacles.check_lift',return_value={'blocked':blocked}) as check:
            result,log=plan_observed_lift(c,Transform.identity(),object())
        self.assertEqual(worlds,[['transit_obstacle'],[]])
        self.assertEqual(list(world),['old_world']);self.assertIs(acms[-1],saved)
        check.assert_called_once();moveit.execute.assert_not_called()
        return result,log

    def test_fallback_requires_observed_arm_check_and_restores_world(self):
        result,log=self.scenario(False)
        self.assertIsNotNone(result);self.assertEqual(log['result'],'ready')

    def test_fallback_cannot_bypass_arm_obstruction(self):
        result,log=self.scenario(True)
        self.assertIsNone(result)


class LiftEscapeTests(unittest.TestCase):
    def check(self,positions):
        from unittest.mock import patch
        from active_grasp.observed_obstacles import check_lift
        guard=TransitContactPolicyTests().guard()
        points=np.zeros((1,3));obstacles=SimpleNamespace(contact_tolerance=.005,surfaces=lambda p:points)
        c=SimpleNamespace(policy=object(),camera_safety=lambda:guard)
        joints=[[x]*7 for x in positions]
        with patch('active_grasp.observed_obstacles.obstacle_map',return_value=obstacles):
            return check_lift(c,joints)

    def test_existing_contact_can_exit_to_clear_arm_state(self):
        result=self.check([.02,.12])
        self.assertFalse(result['blocked']);self.assertTrue(result['contact_escape']['accepted'])

    def test_deepening_or_remaining_in_contact_is_not_escape(self):
        self.assertTrue(self.check([.02,0.,.12])['blocked'])
        self.assertTrue(self.check([.02,.03])['blocked'])

    def test_new_contact_is_not_an_escape(self):
        self.assertTrue(self.check([.12,0.,.12])['blocked'])
