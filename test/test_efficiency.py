"""Regression checks for selection equivalence and safe interruption gates."""
import itertools,sys,unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
import active_grasp
active_grasp.__path__.append(str(Path(__file__).resolve().parents[1]/'src/active_grasp'))
from active_grasp.efficient_feedback import EfficientFeedbackController,gain_order,materially_new_pose
from active_grasp.view_objective import rank_views


class EfficiencyTests(unittest.TestCase):
    def test_lazy_selection_matches_exhaustive_including_ties_and_no_path(self):
        for gains in ([0,0,0,0],[2,5,5,1],[8,1,3,4]):
            for mask in itertools.product([False,True],repeat=4):
                _,expected=rank_views(gains,[1]*4,mask,0.)
                got=next((i for i in gain_order(gains) if mask[i]),None)
                self.assertEqual(got,expected)

    def test_lazy_planner_never_executes_an_unchecked_path(self):
        c=object.__new__(EfficientFeedbackController);c.lazy_views=True;c.motion_weight=0.
        c.view_planning_time=.2;c.efficiency_events=[];calls=[]
        group=SimpleNamespace(set_start_state=lambda s:None,set_planning_time=lambda t:None,
            set_start_state_to_current_state=lambda:None)
        point=SimpleNamespace(positions=[0]*7,time_from_start=SimpleNamespace(to_sec=lambda:1.))
        trajectory=SimpleNamespace(joint_trajectory=SimpleNamespace(points=[point]))
        def plan(q,*args):
            calls.append(q[0]);return (q[0]!=1,trajectory)
        c.moveit=SimpleNamespace(move_group=group,robot=SimpleNamespace(get_current_state=lambda:None),plan=plan)
        c.policy=SimpleNamespace(solve_cam_ik=lambda q,v:[v]*7,views=[1])
        paths,logs=c.plan_ranked_views([0,1,2,3],None,[.1,.9,.8,.2])
        self.assertEqual(calls,[1,2])
        self.assertEqual([i for i,p in enumerate(paths) if p is not None],[2])
        self.assertFalse(logs[0]['checked']);self.assertEqual(logs[0]['status'],'not_queried')

    def controller(self):
        c=object.__new__(EfficientFeedbackController);c.event_recovery=True;c.validation_after=20
        c.policy=SimpleNamespace(views=[None]*20,camera_frames=[],depth_frames=[],
            intrinsic=SimpleNamespace(fx=1,fy=1,cx=0,cy=0,width=2,height=2))
        c.efficiency_events=[];c.tested_candidate_keys={'old'};c.candidate_key=lambda x:x
        c.tested_candidate_poses=[]
        c.eligible_candidates=lambda:['old'];c.unknown_points=np.empty((0,3));c.recovery_reference=None
        return c

    def test_same_rejected_grasp_alone_does_not_interrupt(self):
        self.assertFalse(self.controller().recovery_evidence_event())

    def test_novel_grasp_interrupts_but_respects_cooldown(self):
        c=self.controller();c.candidate_key=lambda x:'new'
        c.eligible_candidates=lambda:[dict(grasp=SimpleNamespace(pose=SimpleNamespace(as_matrix=lambda:np.eye(4))))]
        self.assertTrue(c.recovery_evidence_event());c.validation_after=21
        self.assertFalse(c.recovery_evidence_event())

    def test_old_corridor_requires_sufficient_observed_evidence(self):
        c=self.controller();c.unknown_points=np.zeros((10,3));c.recovery_free_mask=np.zeros(10,bool)
        c.recovery_reference=.8
        with patch('active_grasp.efficient_feedback.seen_free',return_value=np.array([True]*4+[False]*6)):
            self.assertFalse(c.recovery_evidence_event())
        with patch('active_grasp.efficient_feedback.seen_free',return_value=np.array([True]*6+[False]*4)):
            self.assertTrue(c.recovery_evidence_event())

    def test_voxel_jitter_or_equivalent_jaw_roll_is_not_new_action(self):
        old=np.eye(4);jitter=old.copy();jitter[0,3]=.0075
        self.assertFalse(materially_new_pose(jitter,[old]))
        jaw=old.copy();jaw[0,0]=jaw[1,1]=-1
        self.assertFalse(materially_new_pose(jaw,[old]))
        moved=old.copy();moved[0,3]=.03
        self.assertTrue(materially_new_pose(moved,[old]))

if __name__=='__main__':unittest.main()
