"""Action/view contracts: evidence ownership, unknowns and endpoint dependence."""
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
import active_grasp
active_grasp.__path__.append(str(Path(__file__).resolve().parents[1]/'src/active_grasp'))
from active_grasp.action_view import sensing_tracks,remember_action_feedback,continuation_seconds,rank_with_continuations


class ActionViewTests(unittest.TestCase):
    def test_continuation_depends_on_arrival_configuration(self):
        qpre=np.ones(7);qgoal=qpre+.1;vel=np.ones(7)*2
        near=continuation_seconds(qpre,qpre,qgoal,vel)
        far=continuation_seconds(np.zeros(7),qpre,qgoal,vel)
        self.assertAlmostEqual(near,.5);self.assertAlmostEqual(far,3.)

    def test_sensing_filter_does_not_mutate_execution_memory(self):
        tracks=[dict(id=i,pose=np.eye(4)*(i+1)) for i in range(3)]
        p=SimpleNamespace(view_rejected_tracks={1},view_terminal_cache={},support_model=None,known_table_prior=None)
        with patch('active_grasp.action_view.nominal_table_conflict',side_effect=[False,False,True]):
            retained,log=sensing_tracks(p,tracks)
        self.assertEqual([r['id'] for r in retained],[0]);self.assertEqual(len(tracks),3)
        self.assertEqual(set(log['excluded']),{1,2})

    def test_path_failure_is_not_cached_as_fixed_pose_impossibility(self):
        p=SimpleNamespace(view_rejected_tracks=set(),memory=SimpleNamespace(records=[dict(id=1,pose=np.eye(4))]),support_model=None,known_table_prior=None)
        for reason in ['no_motion_plan_found','approach_plan_incomplete','known_geometry_blocked']:
            event=dict(candidates=[dict(track_id=1,result=reason)])
            with patch('active_grasp.action_view.nominal_table_conflict',return_value=False):remember_action_feedback(p,event)
            self.assertEqual(p.view_rejected_tracks,set())
        with patch('active_grasp.action_view.nominal_table_conflict',return_value=True):remember_action_feedback(p,event)
        self.assertEqual(p.view_rejected_tracks,{1})

    def paths(self,costs):
        ps=[dict(duration_s=5.) for _ in costs]
        ps[0]['action_preview']=dict(views=[dict(view=i,best_cost_s=c) for i,c in enumerate(costs)])
        return ps

    def test_better_observation_can_lose_if_following_grasp_is_much_harder(self):
        scores,chosen,log=rank_with_continuations([.10,.099],self.paths([8.,1.]))
        self.assertEqual(chosen,1);self.assertTrue(log['changed'])

    def test_failed_camera_path_cannot_win_with_cheap_grasp(self):
        _,chosen,_=rank_with_continuations([.10,-np.inf,.099],self.paths([8.,0.,1.]))
        self.assertEqual(chosen,2)

    def test_unresolved_best_preserves_original_choice(self):
        original=np.array([.1,.099]);scores,chosen,log=rank_with_continuations(original,self.paths([None,1.]))
        self.assertEqual(chosen,0);np.testing.assert_array_equal(scores,original);self.assertFalse(log['applied'])

    def test_camera_rejection_promotes_fallback_without_reusing_invalid_preview(self):
        scores,chosen,_=rank_with_continuations([-np.inf,.09,.08],self.paths([.1,None,None]))
        self.assertEqual(chosen,1)

    def test_no_new_flags_keeps_ranking_unchanged(self):
        scores,chosen,log=rank_with_continuations([.1,.2],[dict(duration_s=1),dict(duration_s=2)])
        self.assertEqual(chosen,1);np.testing.assert_array_equal(scores,[.1,.2]);self.assertFalse(log['applied'])

if __name__=='__main__':unittest.main()
