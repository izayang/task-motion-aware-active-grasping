"""Regress known candidate loss/index errors and feedback execution gates."""
import sys,unittest
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import active_grasp
active_grasp.__path__.append(str(Path(__file__).resolve().parents[1]/'src/active_grasp'))
from active_grasp.feedback_policy import FeedbackTaskPolicy
from active_grasp.feedback_controller import FeedbackGraspController
from active_grasp.corridor_observation import seen_free
from robot_helpers.spatial import Transform,Rotation
from vgn.detection import Output
from unittest.mock import patch
from active_grasp.planned_camera import PlannedCameraController
from robot_helpers.ros.conversions import to_pose_msg,from_pose_msg
from moveit_msgs.msg import CollisionObject,RobotState


class FeedbackTests(unittest.TestCase):
    def test_recovery_motion_ignores_stale_quality_but_respects_cap(self):
        c,_=self.make_controller(True)
        c.await_recovery_arrival=True;c.validation_after=0;c.policy.max_views=80
        c.observation_trace=[]
        def observe(controller,phase):
            controller.policy.views.append(None)
            controller.stop_reason='quality_history_stable'
            controller.observation_trace.append({})
        c.policy.stable_candidates=lambda:[1]
        with patch.object(PlannedCameraController,'observe',observe):
            c.observe('camera_motion');self.assertIsNone(c.stop_reason)
            c.policy.views=[None]*79
            c.observe('camera_motion');self.assertEqual(c.stop_reason,'maximum_observations')

    def test_hypothetical_attachment_uses_planned_hand_frame(self):
        c=object.__new__(FeedbackGraspController);c.base_frame='world';c.target_names=['target']
        obj=CollisionObject(id='target');obj.header.frame_id='world'
        obj.mesh_poses=[to_pose_msg(Transform.from_translation([3,0,0]))]
        c.observed_objects=[obj];applied=[];c._apply=applied.append
        c.forward_kinematics=lambda header,links,state:SimpleNamespace(error_code=SimpleNamespace(val=1),
            pose_stamped=[SimpleNamespace(pose=to_pose_msg(Transform.from_translation([1,0,0])))])
        result=c._attach_hypothetical(RobotState())
        attached=result.attached_collision_objects[0]
        np.testing.assert_allclose(from_pose_msg(attached.object.mesh_poses[0]).translation,[2,0,0])
        self.assertEqual(attached.object.header.frame_id,'panda_hand')
        self.assertEqual(obj.header.frame_id,'world')

    def test_simulator_cancellation_holds_state_and_acknowledges(self):
        import runpy
        adapter=runpy.run_path(str(Path(__file__).resolve().parents[2]/'runtime/feedback/sim_entry.py'))
        calls=[]
        server=SimpleNamespace(is_active=lambda:True,is_preempt_requested=lambda:True,
            set_preempted=lambda:calls.append('preempted'))
        arm=SimpleNamespace(get_state=lambda:([1]*7,None),
            set_desired_joint_positions=lambda q:calls.append(q))
        adapter['cancellable_update'](lambda self:calls.append('original'))(SimpleNamespace(action_server=server,arm=arm))
        self.assertEqual(calls,[[1]*7,'preempted'])

    def test_stronger_top_neighbor_cannot_suppress_side(self):
        p=object.__new__(FeedbackTaskPolicy);p.task='side';p.qual_thresh=.9
        p.tsdf=SimpleNamespace(voxel_size=.0075);p.T_base_task=Transform.from_translation([.37,.013,.18])
        p.T_grasp_ee=Transform.identity();p.bbox=SimpleNamespace(is_inside=lambda point:True)
        p.solve_ee_ik=lambda q,pose:np.zeros(7);p.views=[None];p.pool_trace=[]
        qual=np.zeros((40,40,40));rot=np.zeros((4,40,40,40));rot[3]=1
        qual[10,10,10]=.97;qual[10,10,11]=.99
        rot[:,10,10,10]=Rotation.from_euler('x',90,degrees=True).as_quat()
        rot[:,10,10,11]=Rotation.from_euler('x',180,degrees=True).as_quat()
        grasps,_=p.filter_grasps(Output(qual,rot,np.ones_like(qual)*6),np.zeros(7))
        self.assertEqual(len(grasps),1);self.assertEqual(grasps[0].voxel_index,(10,10,10))
        p.T=12;p.qual_hist=np.zeros((12,40,40,40));p.qual_hist[:,10,10,10]=.97
        self.assertTrue(p.best_grasp_prediction_is_stable())
        # Neighbor history is zero. Source voxel is retained despite transforms.
        self.assertEqual(p.stable_candidates()[0]['voxel_index'],(10,10,10))
        __import__('json').dumps(p.pool_trace)

    def test_occluded_or_far_clip_points_are_not_known_free(self):
        intr=dict(fx=10,fy=10,cx=5,cy=5,width=10,height=10)
        points=np.array([[0,0,.5],[0,0,.9],[0,0,.798]])
        np.testing.assert_equal(seen_free(points,[np.eye(4)],[np.full((10,10),.8)],intr),[True,False,False])
        self.assertFalse(seen_free(points,[np.eye(4)],[np.ones((10,10))],intr).any())

    def test_explicit_simulated_no_hit_only_frees_points_before_far_clip(self):
        intr=dict(fx=10,fy=10,cx=5,cy=5,width=10,height=10)
        points=np.array([[0,0,.5],[0,0,.995],[0,0,1.1]])
        np.testing.assert_equal(seen_free(points,[np.eye(4)],[np.ones((10,10))],intr,far_clip=1.),[True,False,False])
        self.assertFalse(seen_free(points,[np.eye(4)],[np.zeros((10,10))],intr,far_clip=1.).any())

    def make_controller(self,recovery):
        c=object.__new__(FeedbackGraspController);c.recovery=recovery
        c.policy=SimpleNamespace(views=[None]*12,tsdf=SimpleNamespace(voxel_size=.0075),best_grasp=None)
        c.phase_callback=lambda phase:None;c.executor_log={};c.target_names=['target']
        c.refresh_observed_scene=lambda:{};c.validation_trace=[];c.blocked_until={}
        c.unknown_points=np.empty((0,3))
        c.search_start=__import__('time').monotonic();c.search_wall_limit=180
        candidates=[dict(grasp=SimpleNamespace(pose=Transform.identity()),quality=.99-i*.01,voxel_index=(i,1,1)) for i in range(2)]
        c.eligible_candidates=lambda:candidates
        return c,candidates

    def test_known_collision_falls_back_without_execution(self):
        c,candidates=self.make_controller(True);called=[]
        ready=dict(evidence=dict(free_fraction=.96),unknown=np.empty((0,3)))
        def prepare(candidate):
            called.append(candidate)
            return (None,[dict(reason='known_collision')]) if len(called)==1 else (ready,[dict(reason='ready')])
        c.prepare_candidate=prepare
        self.assertIs(c.validate_candidates(),ready)
        self.assertEqual(len(called),2);self.assertIs(c.policy.best_grasp,candidates[1]['grasp'])

    def test_unknown_corridor_is_returned_to_sensing_not_execution(self):
        c,_=self.make_controller(True)
        c.prepare_candidate=lambda candidate:(dict(evidence=dict(free_fraction=.6),unknown=np.array([[.4,0,.3]])),[dict(reason='unknown_corridor')])
        self.assertIsNone(c.validate_candidates())
        self.assertEqual(c.validation_trace[-1]['result'],'observe_unknown_corridor')
        self.assertEqual(len(c.unknown_points),1)

    def test_one_shot_control_has_same_gate_but_no_candidate_retry(self):
        c,_=self.make_controller(False);called=[]
        def prepare(candidate):called.append(candidate);return None,[dict(reason='known_collision')]
        c.prepare_candidate=prepare
        self.assertIsNone(c.validate_candidates());self.assertEqual(len(called),1)


if __name__=='__main__':unittest.main()
