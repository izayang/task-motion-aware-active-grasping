"""Regression checks for the execution-only relaxation and map isolation."""
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
from geometry_msgs.msg import Point
from moveit_msgs.msg import AllowedCollisionMatrix, CollisionObject
from shape_msgs.msg import Mesh
from robot_helpers.spatial import Transform
from robot_helpers.ros.conversions import to_mesh_msg
from trimesh.creation import box
from active_grasp.controller import GraspController
from active_grasp.author_execution import execute_author_grasp,execute_author_candidates,_execute_complete_approach
from active_grasp.feedback_controller import FeedbackGraspController
from active_grasp.observed_execution import (ObservedExecutionScene,prepare_observed_action,
    inflate_non_target_obstacles, mesh_vertices, use_measured_support,use_visible_target_surface)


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

    def test_observed_approach_rejection_restores_scene_before_trying_backup(self):
        moveit=Mock()
        trajectory=SimpleNamespace(joint_trajectory=SimpleNamespace(points=[SimpleNamespace(positions=[.1])]))
        moveit.plan.return_value=(True,trajectory)
        controller=SimpleNamespace(moveit=moveit,gripper=Mock(),bounded_execution=True,
            grasp_planning_time_s=.5,postprocess=lambda pose:pose,T_grasp_ee=Transform.identity(),
            _state_after=Mock(),_validity=Mock(return_value=(True,[])),
            cartesian_plan=Mock(return_value=None))
        controller.gripper.read.return_value=.08
        scene=Mock(target_ids=['target'])
        result=prepare_observed_action(controller,SimpleNamespace(pose=Transform.identity()),scene)
        self.assertEqual(result,'strict_approach_plan_incomplete')
        scene.allow_target_fingers.assert_not_called()
        scene.restore.assert_called_once()
        moveit.execute.assert_not_called()

    def test_only_terminal_approach_has_target_finger_permission(self):
        moveit=Mock()
        trajectory=SimpleNamespace(joint_trajectory=SimpleNamespace(points=[SimpleNamespace(positions=[.1])]))
        moveit.plan.return_value=(True,trajectory)
        controller=SimpleNamespace(moveit=moveit,gripper=Mock(),bounded_execution=True,
            grasp_planning_time_s=.5,postprocess=lambda pose:pose,T_grasp_ee=Transform.identity(),
            _state_after=Mock(),_joint_state=Mock(),_validity=Mock(return_value=(True,[])),
            cartesian_plan=Mock(return_value=trajectory))
        controller.gripper.read.return_value=.08
        scene=Mock(target_ids=['target'])
        prepared=prepare_observed_action(controller,SimpleNamespace(pose=Transform.identity(),width=.04),scene)
        self.assertIs(prepared['observed_scene'],scene)
        self.assertEqual([entry[0] for entry in scene.mock_calls],
                         ['stage_log','stage_log','allow_target_fingers','stage_log','begin_retreat',
                          'stage_log','restore'])
        call_args=[entry.args for entry in scene.stage_log.call_args_list]
        self.assertEqual(call_args,[('pregrasp',),('approach',False),('approach_terminal',True),('retreat',False)])
        moveit.execute.assert_not_called()

    def test_target_surface_replaces_only_hulls_supported_by_visible_target_points(self):
        target=CollisionObject(id='target_hull',meshes=[Mesh(vertices=[Point(x=.1,y=.2,z=.3)])])
        mixed=CollisionObject(id='ambiguous',meshes=[Mesh(vertices=[Point(x=.2,y=.3,z=.4)])])
        support=CollisionObject(id='support')
        points=np.array([[.1,.2,.3],[.1,.2,.31]])
        part_map=SimpleNamespace(points=points,nearest=lambda vertices:(
            np.linalg.norm(vertices-points[0],axis=1),[1]))
        controller=SimpleNamespace(policy=SimpleNamespace(part_map=part_map,tsdf=SimpleNamespace(voxel_size=.0075)),
            target_names=['target_hull','ambiguous'],observed_objects=[target,mixed,support],
            base_frame='panda_link0',_apply=Mock())
        log={}
        use_visible_target_surface(controller,log)
        self.assertEqual(controller.target_names,['target_visible_surface'])
        self.assertEqual([o.id for o in controller.observed_objects],
                         ['ambiguous','support','target_visible_surface'])
        updates=controller._apply.call_args.args[0].world.collision_objects
        self.assertEqual([(obj.id,obj.operation) for obj in updates],
                         [('target_hull',CollisionObject.REMOVE),('target_visible_surface',CollisionObject.ADD)])
        self.assertEqual(log['target_surface']['replaced_hull_ids'],['target_hull'])

    def test_retreat_removes_only_the_target_proxy_and_restores_it(self):
        scene=object.__new__(ObservedExecutionScene)
        controller=SimpleNamespace(moveit=Mock(),_apply=Mock(),_set_acm=Mock())
        scene.controller=controller
        scene.target_ids=['target']
        scene.objects=[CollisionObject(id='target',operation=CollisionObject.ADD)]
        scene.acm=AllowedCollisionMatrix(entry_names=['panda_hand'])
        scene.begin_retreat()
        scene.restore()
        removed,added=[call.args[0].world.collision_objects for call in controller._apply.call_args_list]
        self.assertEqual([(o.id,o.operation) for o in removed],[('target',CollisionObject.REMOVE)])
        self.assertEqual(added,scene.objects)
        controller._set_acm.assert_called_once_with(scene.acm)

    def test_measured_table_patch_replaces_only_covered_coarse_support(self):
        x,y=np.meshgrid(np.linspace(.25,.65,16),np.linspace(-.2,.2,16))
        cloud=np.c_[x.ravel(),y.ravel(),np.full(x.size,.2)]
        support=CollisionObject(id='support',meshes=[Mesh(vertices=[
            Point(x=.4,y=0,z=.212),Point(x=.5,y=.05,z=.207)])])
        obstacle=CollisionObject(id='object_0')
        controller=SimpleNamespace(policy=SimpleNamespace(known_table_prior={'height_m':.2},
            tsdf=SimpleNamespace(voxel_size=.0075)),base_frame='panda_link0',
            observed_objects=[support,obstacle],_apply=Mock())
        log={'expanded_map':{'support_patch':{'available':False}}}
        use_measured_support(controller,log,cloud)
        self.assertTrue(log['execution_support']['replaced_local_hull'])
        self.assertEqual([o.id for o in controller.observed_objects],['object_0','support_observed_fit'])
        self.assertAlmostEqual(max(v.z for v in controller.observed_objects[-1].meshes[0].vertices),.203)

    def test_median_support_rule_tolerates_high_vertices_but_requires_coverage(self):
        x,y=np.meshgrid(np.linspace(.25,.65,16),np.linspace(-.2,.2,16))
        cloud=np.c_[x.ravel(),y.ravel(),np.full(x.size,.2)]
        for rule, edge, expected in (
            ('legacy_p95', .45, False),
            ('covered_median', .45, True),
            ('covered_median', .85, False),
        ):
            with self.subTest(rule=rule, edge=edge):
                support=CollisionObject(id='support',meshes=[Mesh(vertices=[
                    Point(x=.4,y=-.05,z=.2),Point(x=.5,y=0,z=.2),
                    Point(x=.5,y=.05,z=.201),Point(x=edge,y=0,z=.220)])])
                controller=SimpleNamespace(policy=SimpleNamespace(known_table_prior={'height_m':.2},
                    tsdf=SimpleNamespace(voxel_size=.0075)),base_frame='panda_link0',
                    observed_objects=[support],_apply=Mock(),
                    execution_support_replacement=rule,execution_support_top_padding_m=.001)
                log={'expanded_map':{'support_patch':{'available':False}}}
                use_measured_support(controller,log,cloud)
                self.assertEqual(log['execution_support']['replaced_local_hull'],expected)
                self.assertAlmostEqual(mesh_vertices(controller.observed_objects[-1])[:,2].max(),.201)

    def test_obstacle_offset_changes_only_non_target_and_non_support_objects(self):
        original=to_mesh_msg(box(extents=(.04,.06,.08)))
        objects=[CollisionObject(id=name,meshes=[original])
                 for name in ('object_1','target_visible_surface','support_extended')]
        controller=SimpleNamespace(observed_objects=objects.copy(),_apply=Mock())
        log={}
        inflate_non_target_obstacles(controller,log,{'target_visible_surface'},.001)
        padded=controller._apply.call_args.args[0].world.collision_objects
        self.assertEqual([o.id for o in padded],['object_1'])
        np.testing.assert_allclose(np.ptp(mesh_vertices(padded[0]),axis=0),(.042,.062,.082))
        self.assertEqual(controller.observed_objects[1:],objects[1:])
        self.assertEqual(log['execution_obstacle_margin']['object_ids'],['object_1'])


if __name__=='__main__':unittest.main()
