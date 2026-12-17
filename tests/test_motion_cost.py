"""Behavioral contracts: hard feasibility, baseline identity and live hook use."""
import itertools, json, unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
import active_grasp
active_grasp.__path__.append(str(Path(__file__).resolve().parents[1]/'src/active_grasp'))
from active_grasp.motion_cost import MotionCostConfig, rank_motion_views
from active_grasp.motion_feedback import MotionCostFeedbackController
from active_grasp.feedback_controller import FeedbackGraspController
from active_grasp.view_objective import rank_views
from robot_helpers.spatial import Transform


def path(length=1., duration=1., feasible=True, checked=True):
    return dict(feasible=feasible,checked=checked,joint_path_rad=length,duration_s=duration,
                points=[dict(t=0.,q=[0.]*7),dict(t=duration,q=[length]+[0.]*6)] if feasible else [])


class MotionCostTests(unittest.TestCase):
    def test_zero_weight_matches_legacy_with_ties_and_infeasible_paths(self):
        for gains in ([0,0,0],[10,9,1],[2,2,1]):
            for feasible in itertools.product([False,True],repeat=3):
                paths=[path(i+1,4-i,ok) for i,ok in enumerate(feasible)]
                expected,idx=rank_views(gains,[1,2,3],feasible,0.)
                for rule in ['normalized_difference','discounted_gain']:
                    scores,chosen,_=rank_motion_views(gains,paths,MotionCostConfig(rule=rule))
                    np.testing.assert_array_equal(scores,expected);self.assertEqual(chosen,idx)

    def test_time_cost_can_change_choice_without_changing_information(self):
        paths=[path(2,10),path(1,1)]
        self.assertEqual(rank_motion_views([10,9],paths)[1],0)
        self.assertEqual(rank_motion_views([10,9],paths,MotionCostConfig(weight=.25))[1],1)

    def test_duration_and_joint_length_are_separate_costs(self):
        paths=[path(10,1),path(1,10)]
        self.assertEqual(rank_motion_views([1,1],paths,MotionCostConfig(weight=.5))[1],0)
        self.assertEqual(rank_motion_views([1,1],paths,MotionCostConfig(weight=.5,metric='joint_path_length'))[1],1)

    def test_infeasible_and_unqueried_paths_never_win(self):
        paths=[path(.001,.001,False),path(.001,.001,True,False),path(100,100)]
        for rule in ['normalized_difference','discounted_gain']:
            scores,chosen,log=rank_motion_views([1e6,1e6,1],paths,MotionCostConfig(weight=1e6,rule=rule))
            self.assertEqual(chosen,2);self.assertTrue(np.isneginf(scores[:2]).all())
            json.dumps(log,allow_nan=False)

    def test_missing_duration_does_not_change_zero_but_excludes_active_cost(self):
        paths=[path(duration=None),path(duration=2)]
        self.assertEqual(rank_motion_views([10,1],paths)[1],0)
        self.assertEqual(rank_motion_views([10,1],paths,MotionCostConfig(weight=.1))[1],1)

    def test_empty_or_all_invalid_returns_no_path(self):
        for paths,gains in [([],[]),([path(feasible=False)],[1])]:
            _,choice,log=rank_motion_views(gains,paths,MotionCostConfig(weight=.1))
            self.assertIsNone(choice);json.dumps(log,allow_nan=False)

    def test_bad_configuration_and_nonfinite_information_are_rejected(self):
        for kwargs in [dict(weight=-1),dict(weight=float('nan')),dict(metric='endpoint_distance'),
                       dict(rule='unknown'),dict(reference_cost=0),dict(exponent=-1)]:
            with self.assertRaises(ValueError):MotionCostConfig(**kwargs)
        with self.assertRaises(ValueError):rank_motion_views([np.nan],[path()])

    def test_custom_cost_cannot_override_feasibility(self):
        paths=[path(feasible=False),path(duration=4),path(duration=1)];seen=[]
        def provider(p):seen.append(p);return p['duration_s']
        _,chosen,log=rank_motion_views([100,2,2],paths,MotionCostConfig(weight=.25),provider)
        self.assertEqual(chosen,2);self.assertEqual(len(seen),2)
        self.assertEqual(log['cost_source'],'custom_provider')

    def test_information_floor_avoids_cheap_but_uninformative_shortcut(self):
        paths=[path(duration=10),path(duration=4),path(duration=.01)]
        config=MotionCostConfig(weight=.25,rule='discounted_gain',exponent=1,
                                minimum_gain_fraction=.8)
        _,chosen,log=rank_motion_views([1.,.85,.5],paths,config)
        self.assertEqual(chosen,1)
        self.assertEqual(log['exclusion_reasons'][2],'below_information_floor')
        # An infeasible excellent view must not set an unreachable floor.
        paths.append(path(feasible=False))
        self.assertEqual(rank_motion_views([1.,.85,.5,100.],paths,config)[1],1)

    def test_discounted_order_does_not_depend_on_irrelevant_alternatives(self):
        config=MotionCostConfig(weight=.25,rule='discounted_gain',exponent=1,
                                minimum_gain_fraction=.8)
        paths=[path(duration=10),path(duration=4)]
        self.assertEqual(rank_motion_views([1.,.85],paths,config)[1],1)
        paths.append(path(duration=1000))
        self.assertEqual(rank_motion_views([1.,.85,.81],paths,config)[1],1)
        # All-zero evidence must not cause division by zero or select a failed path.
        _,chosen,log=rank_motion_views([0.,0.,0.],paths,config)
        self.assertIsNotNone(chosen)
        json.dumps(log,allow_nan=False)

    def test_new_controller_rejects_mixing_efficiency_ablations(self):
        c=object.__new__(MotionCostFeedbackController)
        for lazy,event in [(True,False),(False,True)]:
            c.lazy_views=lazy;c.event_recovery=event
            with self.assertRaises(ValueError):c.plan_ranked_views([],[],[])

    def test_search_loop_uses_objective_hook_and_executes_selected_checked_path(self):
        for weight,expected in [(0.,0),(.25,1)]:
            c=object.__new__(MotionCostFeedbackController)
            c.configure_motion_objective(MotionCostConfig(weight=weight))
            c.min_z_dist=.2;c.max_decisions=1;c.search_wall_limit=180;c.recovery=True
            c.stop_reason=None;c.path_decisions=[];c.validation_trace=[];c.feedback_trace=[]
            c.unknown_points=np.empty((0,3));c.phase_callback=lambda phase:None
            views=[Transform.from_translation([1,0,0]),Transform.from_translation([0,1,0])]
            c.policy=SimpleNamespace(activate=lambda *x:None,deactivate=lambda:None,views=[None],
                generate_views=lambda q:views,weighted=True,
                gains=lambda v:(np.array([10.,9.]),np.array([10.,9.]),{}))
            c.observe=lambda phase:None;c.get_state=lambda:(None,Transform.identity(),np.zeros(7))
            c.refresh_observed_scene=lambda:{}
            paths=[path(2,10),path(1,1)];c.plan_ranked_views=lambda *x:([0,1],paths)
            executed=[]
            def execute(index):
                executed.append(index);c.stop_reason='test_complete';return dict(success=True)
            c.execute_observation_path=execute
            with patch('active_grasp.feedback_controller.ViewHalfSphere'),patch('rospy.is_shutdown',return_value=False):
                self.assertIsNone(c.search_prepared_grasp(None))
            self.assertEqual(executed,[expected]);self.assertEqual(c.path_decisions[0]['chosen'],expected)
            self.assertEqual(c.path_decisions[0]['view_objective']['config']['weight'],weight)


if __name__=='__main__':unittest.main()
