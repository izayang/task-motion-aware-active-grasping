import time
import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock,patch
import numpy as np
from robot_helpers.spatial import Transform
from active_grasp.candidate_screening import stable_memory_candidates,screen_candidates
from active_grasp.observed_motion_selection import select_feasible_candidate


def candidate(i,quality=.95):
    return dict(track_id=i,quality=quality,priority=quality,history_stable=True,
                voxel_index=(i,0,0),grasp=NS(pose=Transform.t_[.4+i*.001,0,.3]))


class ScreeningTests(unittest.TestCase):
    def test_stable_lower_quality_grasp_survives_upstream_shortlist(self):
        rows=[dict(id=i,score=.99-i*.002,priority=.99-i*.002,
                   pose=Transform.t_[.4+i*.001,0,.3].as_matrix(),
                   evidence=dict(compatible=True,width=.03)) for i in range(20)]
        p=NS(memory=NS(records=rows,stable=lambda r:r['id']!=18),
             bbox=NS(is_inside=lambda p:True),compatible=lambda a:True,
             T_task_base=Transform.identity(),tsdf=NS(voxel_size=.0075),views=[1]*12)
        c=NS(policy=p,blocked_until={},candidate_key=lambda c:c['track_id'])
        pool=stable_memory_candidates(c,[candidate(0)])
        self.assertIn(15,[x['track_id'] for x in pool])
        self.assertNotIn(18,[x['track_id'] for x in pool])

    def test_same_state_screen_can_promote_lower_quality_without_hard_veto(self):
        pool=[candidate(0,.99),candidate(1,.95)]
        p=NS(T_grasp_ee=Transform.identity(),known_table_prior={},
             solve_ee_ik=lambda q,pose:np.array([round((pose.translation[0]-.4)*1000)]*7))
        c=NS(policy=p,moveit=Mock(),action_feasibility_model=Mock())
        c.moveit.move_group.get_current_joint_values.return_value=np.zeros(7)
        c.action_feasibility_model.state.side_effect=lambda cloud,q,prior:(20 if q[0]==0 else 0,{})
        with patch('active_grasp.candidate_screening.stable_memory_candidates',return_value=pool):
            ordered,event=screen_candidates(c,[pool[0]],np.empty((0,3)),time.monotonic()+1.)
        self.assertEqual([x['track_id'] for x in ordered],[1,0])
        self.assertFalse(event['hard_geometry_rejection'])
        self.assertEqual(len(event['probes']),2)

    def test_expired_screen_budget_retains_original_candidates_without_ik(self):
        original=[candidate(0)];p=NS(solve_ee_ik=Mock())
        c=NS(policy=p,moveit=Mock())
        with patch('active_grasp.candidate_screening.stable_memory_candidates',return_value=original):
            result,event=screen_candidates(c,original,np.empty((0,3)),time.monotonic()-1.)
        self.assertEqual(result,original);p.solve_ee_ik.assert_not_called()

    def test_three_different_grasps_precede_one_redundant_configuration(self):
        candidates=[candidate(i) for i in range(5)]
        policy=NS(candidates=candidates,views=[1]*12,world_origin=np.zeros(3),support_height=.2,
            world_tsdf=NS(get_scene_cloud=lambda:NS(points=np.empty((0,3)))),known_table_prior={})
        c=NS(policy=policy,motion_check_budget_s=1.5,eligible_candidates=lambda:candidates,
            blocked_until={},candidate_key=lambda c:c['track_id'],validation_trace=[],
            phase_callback=Mock(),arm_configurations=True,balanced_search=True,
            author_candidate_limit=4,executor_log={},action_feasibility_model=Mock(),
            arm_configuration_model=Mock())
        c.action_feasibility_model.state.return_value=(4,{})
        c.action_feasibility_model.evaluate.return_value=dict(gross_table_blocked=False,
            table_severity=0.,deep_arm_points=10)
        c.arm_configuration_model.sample.return_value=[dict(q=np.ones(7)),dict(q=-np.ones(7))]
        trajectory=NS(joint_trajectory=NS(points=[NS(positions=np.zeros(7),time_from_start=NS(to_sec=lambda:1.))]))
        prepared=dict(target=Transform.t_[.4,0,.3],pre=trajectory,approach=trajectory,retreat=trajectory)
        with patch('active_grasp.observed_motion_selection.execute_author_grasp',return_value=prepared) as plan:
            result=select_feasible_candidate(c)
        self.assertIsNotNone(result);self.assertEqual(plan.call_count,4)
        event=c.validation_trace[-1]
        self.assertEqual([a['grasp_rank'] for a in event['candidates']],[0,1,2,0])
        self.assertNotIn('pregrasp_joints',plan.call_args_list[2].kwargs)
        self.assertIn('pregrasp_joints',plan.call_args_list[3].kwargs)

    def conditional_controller(self):
        cs=[candidate(0)]
        policy=NS(candidates=cs,views=[1]*12,world_origin=np.zeros(3),support_height=.2,
            world_tsdf=NS(get_scene_cloud=lambda:NS(points=np.empty((0,3)))),known_table_prior={})
        c=NS(policy=policy,motion_check_budget_s=1.5,eligible_candidates=lambda:cs,
            blocked_until={},candidate_key=lambda c:c['track_id'],validation_trace=[],
            phase_callback=Mock(),arm_configurations=False,candidate_screening=True,
            author_candidate_limit=4,executor_log={},action_feasibility_model=Mock())
        tr=NS(joint_trajectory=NS(points=[NS(positions=np.zeros(7),time_from_start=NS(to_sec=lambda:1.))]))
        prepared=dict(target=Transform.t_[.4,0,.3],pre=tr,approach=tr,retreat=tr)
        return c,prepared

    def test_clear_original_does_not_trigger_rescreening(self):
        c,prepared=self.conditional_controller()
        c.action_feasibility_model.evaluate.return_value=dict(gross_table_blocked=False,
            table_severity=0.,deep_arm_points=0)
        with patch('active_grasp.observed_motion_selection.execute_author_grasp',return_value=prepared) as plan,patch(
            'active_grasp.candidate_screening.screen_candidates') as screen:
            result=select_feasible_candidate(c)
        screen.assert_not_called();self.assertEqual(plan.call_count,1)
        self.assertIs(result['grasp'],c.policy.candidates[0]['grasp'])

    def test_rescue_runs_only_after_original_full_check(self):
        c,prepared=self.conditional_controller();rescue=candidate(9,.90)
        c.action_feasibility_model.evaluate.side_effect=[
            dict(gross_table_blocked=False,table_severity=0.,deep_arm_points=20),
            dict(gross_table_blocked=False,table_severity=0.,deep_arm_points=0)]
        with patch('active_grasp.observed_motion_selection.execute_author_grasp',return_value=prepared) as plan:
            def screen(*args):
                self.assertEqual(plan.call_count,1)
                return [rescue,c.policy.candidates[0]],{}
            with patch('active_grasp.candidate_screening.screen_candidates',side_effect=screen):
                result=select_feasible_candidate(c)
        self.assertEqual(plan.call_count,2);self.assertIs(result['grasp'],rescue['grasp'])

    def test_failed_rescue_does_not_discard_original_prepared_action(self):
        c,prepared=self.conditional_controller();original=c.policy.candidates[0]
        c.action_feasibility_model.evaluate.side_effect=[
            dict(gross_table_blocked=False,table_severity=0.,deep_arm_points=10),
            dict(gross_table_blocked=True,table_severity=2.,deep_arm_points=0)]
        with patch('active_grasp.observed_motion_selection.execute_author_grasp',return_value=prepared),patch(
            'active_grasp.candidate_screening.screen_candidates',return_value=([candidate(9),original],{})):
            result=select_feasible_candidate(c)
        self.assertIs(result['grasp'],original['grasp'])

    def test_observed_hand_blockage_tries_backup_within_existing_plan_limit(self):
        c,prepared=self.conditional_controller();c.pregrasp_hand_check=True
        rescue=candidate(9,.90)
        c.action_feasibility_model.evaluate.side_effect=[
            dict(gross_table_blocked=False,table_severity=0.,deep_arm_points=0,
                 pregrasp_deep_hand_points=97),
            dict(gross_table_blocked=False,table_severity=0.,deep_arm_points=0,
                 pregrasp_deep_hand_points=0)]
        with patch('active_grasp.observed_motion_selection.execute_author_grasp',return_value=prepared) as plan,patch(
            'active_grasp.candidate_screening.screen_candidates',return_value=([rescue],{})):
            result=select_feasible_candidate(c)
        self.assertEqual(plan.call_count,2);self.assertIs(result['grasp'],rescue['grasp'])
        first=c.validation_trace[-1]['candidates'][0]
        self.assertEqual(first['result'],'known_geometry_blocked')
        self.assertEqual(first['blocked_component'],'pregrasp_hand_path')

    def test_disabled_hand_check_preserves_frozen_action_selection(self):
        c,prepared=self.conditional_controller();c.pregrasp_hand_check=False
        c.action_feasibility_model.evaluate.return_value=dict(gross_table_blocked=False,
            table_severity=0.,deep_arm_points=0,pregrasp_deep_hand_points=97)
        with patch('active_grasp.observed_motion_selection.execute_author_grasp',return_value=prepared),patch(
            'active_grasp.candidate_screening.screen_candidates') as screen:
            result=select_feasible_candidate(c)
        screen.assert_not_called();self.assertIsNotNone(result)

    def test_soft_hand_cost_compares_backup_without_rejecting_primary(self):
        c,prepared=self.conditional_controller();c.continuation_hand_cost=True
        backup=candidate(9,.90)
        c.action_feasibility_model.evaluate.side_effect=[
            dict(gross_table_blocked=False,table_severity=0.,deep_arm_points=0,pregrasp_deep_hand_points=30),
            dict(gross_table_blocked=False,table_severity=0.,deep_arm_points=0,pregrasp_deep_hand_points=0)]
        with patch('active_grasp.observed_motion_selection.execute_author_grasp',return_value=prepared) as plan,patch(
            'active_grasp.candidate_screening.screen_candidates',return_value=([backup],{})):
            result=select_feasible_candidate(c)
        self.assertIs(result['grasp'],backup['grasp']);self.assertEqual(plan.call_count,2)
        self.assertEqual(c.validation_trace[-1]['candidates'][0]['result'],'ready')

    def test_soft_hand_cost_retains_risky_primary_when_backup_plan_fails(self):
        c,prepared=self.conditional_controller();c.continuation_hand_cost=True
        original=c.policy.candidates[0]
        c.action_feasibility_model.evaluate.return_value=dict(gross_table_blocked=False,
            table_severity=0.,deep_arm_points=0,pregrasp_deep_hand_points=150)
        with patch('active_grasp.observed_motion_selection.execute_author_grasp',side_effect=[prepared,'no_motion_plan_found']),patch(
            'active_grasp.candidate_screening.screen_candidates',return_value=([candidate(9)],{})):
            result=select_feasible_candidate(c)
        self.assertIs(result['grasp'],original['grasp'])
        self.assertEqual(c.validation_trace[-1]['result'],'ready')

    def test_soft_hand_cost_still_stops_after_clear_first_action(self):
        c,prepared=self.conditional_controller();c.continuation_hand_cost=True
        c.action_feasibility_model.evaluate.return_value=dict(gross_table_blocked=False,
            table_severity=0.,deep_arm_points=0,pregrasp_deep_hand_points=0)
        with patch('active_grasp.observed_motion_selection.execute_author_grasp',return_value=prepared) as plan,patch(
            'active_grasp.candidate_screening.screen_candidates') as screen:
            result=select_feasible_candidate(c)
        self.assertIsNotNone(result);screen.assert_not_called();self.assertEqual(plan.call_count,1)

    def test_observed_route_repair_precedes_discarding_clear_goal(self):
        c,prepared=self.conditional_controller();c.pregrasp_hand_check=True;c.pregrasp_route_repair=True
        c.action_feasibility_model.evaluate.side_effect=[
            dict(gross_table_blocked=False,table_severity=0.,deep_arm_points=0,
                 pregrasp_deep_hand_points=97,pregrasp_endpoint_hand_points=0),
            dict(gross_table_blocked=False,table_severity=0.,deep_arm_points=0,
                 pregrasp_deep_hand_points=0,pregrasp_endpoint_hand_points=0)]
        with patch('active_grasp.observed_motion_selection.execute_author_grasp',return_value=prepared) as plan,patch(
            'active_grasp.candidate_screening.screen_candidates') as screen:
            result=select_feasible_candidate(c)
        self.assertIsNotNone(result);screen.assert_not_called();self.assertEqual(plan.call_count,2)
        self.assertTrue(plan.call_args_list[1].kwargs['observed_pregrasp_route'])
        self.assertIn('planning_deadline',plan.call_args_list[1].kwargs)
        self.assertTrue(c.validation_trace[-1]['candidates'][1]['observed_route_repair'])

    def test_route_repair_does_not_retry_blocked_endpoint(self):
        c,prepared=self.conditional_controller();c.pregrasp_hand_check=True;c.pregrasp_route_repair=True
        c.action_feasibility_model.evaluate.return_value=dict(gross_table_blocked=False,
            table_severity=0.,deep_arm_points=0,pregrasp_deep_hand_points=97,pregrasp_endpoint_hand_points=20)
        with patch('active_grasp.observed_motion_selection.execute_author_grasp',return_value=prepared) as plan,patch(
            'active_grasp.candidate_screening.screen_candidates',return_value=([],{})):
            result=select_feasible_candidate(c)
        self.assertIsNone(result);self.assertEqual(plan.call_count,1)

    def test_failed_route_repair_keeps_backup_and_one_shared_plan_limit(self):
        c,prepared=self.conditional_controller();c.pregrasp_hand_check=True;c.pregrasp_route_repair=True
        c.author_candidate_limit=3;backup=candidate(9)
        c.action_feasibility_model.evaluate.side_effect=[
            dict(gross_table_blocked=False,table_severity=0.,deep_arm_points=0,
                 pregrasp_deep_hand_points=97,pregrasp_endpoint_hand_points=0),
            dict(gross_table_blocked=False,table_severity=0.,deep_arm_points=0,
                 pregrasp_deep_hand_points=0,pregrasp_endpoint_hand_points=0)]
        with patch('active_grasp.observed_motion_selection.execute_author_grasp',side_effect=[prepared,'no_motion_plan_found',prepared]) as plan,patch(
            'active_grasp.candidate_screening.screen_candidates',return_value=([backup],{})):
            result=select_feasible_candidate(c)
        self.assertIs(result['grasp'],backup['grasp']);self.assertEqual(plan.call_count,3)
        self.assertEqual(sum(bool(call.kwargs.get('observed_pregrasp_route')) for call in plan.call_args_list),1)


if __name__=='__main__':unittest.main()
