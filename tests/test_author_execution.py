"""Regression checks for the execution-only relaxation and map isolation."""
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
from robot_helpers.spatial import Transform
from active_grasp.controller import GraspController
from active_grasp.author_execution import execute_author_grasp,execute_author_candidates,_execute_complete_approach
from active_grasp.feedback_controller import FeedbackGraspController


class AuthorExecutionTests(unittest.TestCase):
    def test_stable_selection_needs_no_target_hull_or_full_action_check(self):
        c=object.__new__(FeedbackGraspController)
        c.configure_grasp_execution('activegrasp')
        grasp=SimpleNamespace(pose=Transform.identity())
        candidate=dict(grasp=grasp,quality=.98,voxel_index=(1,2,3))
        c.policy=SimpleNamespace(views=[None]*12,best_grasp=None)
        c.eligible_candidates=lambda:[candidate]
        c.target_names=[];c.validation_trace=[]
        c.refresh_observed_scene=Mock(side_effect=AssertionError('extra map gate'))
        c.prepare_candidate=Mock(side_effect=AssertionError('extra action gate'))
        prepared=c.validate_candidates()
        self.assertIs(prepared['grasp'],grasp)
        self.assertIs(c.policy.best_grasp,grasp)
        self.assertFalse(c.validation_trace[-1]['full_action_preflight'])
        self.assertEqual(c.validation_trace[-1]['candidates'][0]['voxel'],[1,2,3])
        c.refresh_observed_scene.assert_not_called();c.prepare_candidate.assert_not_called()

    def test_author_dispatch_cannot_use_development_map_overrides(self):
        c=SimpleNamespace(policy=object(),base_frame='world',T_grasp_ee=Transform.identity(),
            gripper=Mock(),moveit=Mock(),_apply=Mock())
        c.moveit.scene.get_known_object_names.return_value=['expanded_0','support']
        c.moveit.move_group.get_planner_id.return_value='RRTConnect'
        c.gripper.read.return_value=.04
        grasp=SimpleNamespace(pose=Transform.identity())
        def author_execute(author,selected):
            self.assertIs(type(author),GraspController)
            self.assertIs(author.create_collision_scene.__func__,GraspController.create_collision_scene)
            self.assertIs(author.moveit,c.moveit)
            selected.pose.translation[0]=123.
            return 'succeeded'
        with patch.object(GraspController,'execute_grasp',author_execute):
            self.assertEqual(execute_author_grasp(c,grasp),'succeeded')
        np.testing.assert_equal(grasp.pose.translation,[0,0,0])
        removed=c._apply.call_args[0][0].world.collision_objects
        self.assertEqual([o.id for o in removed],['expanded_0','support'])
        self.assertTrue(all(o.operation==o.REMOVE for o in removed))
        c.moveit.move_group.set_start_state_to_current_state.assert_called_once()
        c.moveit.move_group.set_planning_time.assert_called_once_with(3.)
        c.moveit.move_group.set_planner_id.assert_not_called()
        self.assertTrue(c.executor_log['physical_contacts'])

    def test_invalid_profile_rejected(self):
        c=object.__new__(FeedbackGraspController)
        with self.assertRaises(ValueError):c.configure_grasp_execution('disable_physics')

    def test_retry_only_planning_failure_and_record_executed_candidate(self):
        candidates=[dict(grasp=SimpleNamespace(pose=Transform.identity()),quality=.9) for _ in range(3)]
        c=SimpleNamespace(policy=SimpleNamespace(best_grasp=None),executor_log={})
        prepared=dict(grasp=candidates[0]['grasp'],fallback_candidates=candidates)
        with patch('active_grasp.author_execution.execute_author_grasp',
                   side_effect=['no_motion_plan_found','succeeded']) as execute:
            self.assertEqual(execute_author_candidates(c,prepared),'succeeded')
            self.assertEqual(execute.call_count,2)
            self.assertIs(c.policy.best_grasp,candidates[1]['grasp'])
            self.assertEqual(c.executor_log['selected_rank'],1)
        with patch('active_grasp.author_execution.execute_author_grasp',return_value='failed') as execute:
            self.assertEqual(execute_author_candidates(c,prepared),'failed')
            self.assertEqual(execute.call_count,1)

    def test_partial_approach_never_moves_or_closes(self):
        author=SimpleNamespace(create_collision_scene=Mock(),postprocess=lambda p:p,
            T_grasp_ee=Transform.identity(),gripper=Mock(),moveit=Mock())
        trajectory=SimpleNamespace(joint_trajectory=SimpleNamespace(joint_names=['joint'],
            points=[SimpleNamespace(positions=[.1])]))
        author.moveit.plan.return_value=(True,trajectory)
        author.moveit.scene.get_known_object_names.return_value=['support']
        author.moveit.robot.get_current_state.return_value=SimpleNamespace(
            joint_state=SimpleNamespace(name=['joint'],position=[0.],header=SimpleNamespace(stamp=None)))
        author.moveit.move_group.compute_cartesian_path.return_value=(trajectory,.75)
        controller=SimpleNamespace(executor_log={},_apply=Mock())
        result=_execute_complete_approach(author,controller,SimpleNamespace(pose=Transform.identity()))
        self.assertEqual(result,'approach_plan_incomplete')
        author.moveit.execute.assert_not_called();author.gripper.grasp.assert_not_called()
        author.moveit.move_group.set_start_state_to_current_state.assert_called_once()

    def test_obstacles_present_during_transit_but_cleared_for_contact_approach(self):
        from moveit_msgs.msg import CollisionObject,AllowedCollisionMatrix
        world={};cartesian_worlds=[]
        author=SimpleNamespace(postprocess=lambda p:p,T_grasp_ee=Transform.identity(),
            gripper=Mock(),moveit=Mock())
        trajectory=SimpleNamespace(joint_trajectory=SimpleNamespace(joint_names=['joint'],
            points=[SimpleNamespace(positions=[.1])]))
        obj=CollisionObject(id='transit_obstacle_0',operation=CollisionObject.ADD)
        def apply(scene):
            for o in scene.world.collision_objects:
                if o.operation==CollisionObject.ADD:world[o.id]=o
                else:world.pop(o.id,None)
        planned_worlds=[]
        def plan(*args):
            planned_worlds.append(list(world))
            return True,trajectory
        def cartesian(*args,**kwargs):
            cartesian_worlds.append(list(world))
            self.assertEqual(bool(world),len(cartesian_worlds)%2==0)
            self.assertTrue(kwargs['avoid_collisions'])  # Self-collision remains checked.
            return trajectory,1.
        author.moveit.plan.side_effect=plan
        author.moveit.scene.get_known_object_names.side_effect=lambda:list(world)
        author.moveit.scene.get_objects.side_effect=lambda:dict(world)
        author.moveit.robot.get_current_state.return_value=SimpleNamespace(
            joint_state=SimpleNamespace(name=['joint'],position=[0.],header=SimpleNamespace(stamp=None)))
        author.moveit.move_group.compute_cartesian_path.side_effect=cartesian
        author.moveit.move_group.retime_trajectory.return_value=trajectory
        guard=Mock();guard.check.return_value={'blocked':False}
        controller=SimpleNamespace(executor_log={},_apply=apply,author_grasp_map='observed_obstacles',
                                   policy=SimpleNamespace(solve_ee_ik=lambda q,t:None),
                                   moveit=author.moveit,camera_safety=lambda:guard,
                                   get_scene=lambda _:SimpleNamespace(scene=SimpleNamespace(allowed_collision_matrix=AllowedCollisionMatrix())))
        obstacles=SimpleNamespace(world_objects=lambda c:([obj],{}),contact_tolerance=.005,
                                  surfaces=lambda p:np.array([[1.,2.,3.]]))
        with patch('active_grasp.observed_obstacles.obstacle_map',return_value=obstacles):
            result=_execute_complete_approach(author,controller,SimpleNamespace(pose=Transform.identity()),True)
            self.assertIsInstance(result,dict)
            self.assertFalse(world)
            self.assertEqual(planned_worlds,[['transit_obstacle_0']])
            self.assertEqual(cartesian_worlds,[[],['transit_obstacle_0']])
            self.assertIn('retreat_obstacle_planning',controller.executor_log)
            guard.check.return_value={'blocked':True}
            self.assertEqual(_execute_complete_approach(author,controller,
                SimpleNamespace(pose=Transform.identity()),True),'pregrasp_obstacle_path_blocked')
            self.assertFalse(world)
            self.assertEqual(planned_worlds[-2:],[['transit_obstacle_0'],[]])
        author.moveit.execute.assert_not_called();author.gripper.grasp.assert_not_called()


if __name__=='__main__':unittest.main()
