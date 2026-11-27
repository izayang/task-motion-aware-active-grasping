"""Rejected actions do not terminate the episode or erase diverse backups."""
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
from active_grasp.feedback_controller import FeedbackGraspController
from active_grasp.candidate_screening import screen_candidates
from active_grasp.graspgen_geometry import CandidateMemory


def controller_stub():
    c=object.__new__(FeedbackGraspController)
    c.policy=SimpleNamespace(views=list(range(12)),max_views=80)
    c.search_start=100.;c.search_wall_limit=180.
    c.validation_terminal_reason='known_geometry_blocked'
    c.validation_trace=[dict(candidates=[dict(result='known_geometry_blocked',
        pose=np.eye(4).tolist(),voxel=[1,2,3])])]
    c.blocked_until={};c.feedback_trace=[]
    c.candidate_recovery_deadline=None;c.stop_reason='quality_history_stable'
    c.recovery=True
    return c


def test_candidate_failure_gets_one_six_second_window_within_search_budget():
    c=controller_stub()
    with patch('active_grasp.feedback_controller.time.monotonic',return_value=120.):
        assert c.begin_candidate_recovery('quality_history_stable')
        assert c.candidate_recovery_deadline==126.
        assert list(c.blocked_until.values())==[81]
        assert c.stop_reason is None and c.validation_terminal_reason is None
        c.validation_terminal_reason='known_geometry_blocked'
        assert not c.begin_candidate_recovery('quality_history_stable')
        assert c.candidate_recovery_deadline==126.
    c=controller_stub()
    with patch('active_grasp.feedback_controller.time.monotonic',return_value=277.):
        assert c.begin_candidate_recovery('quality_history_stable')
        assert c.candidate_recovery_deadline==280.
    c=controller_stub()
    with patch('active_grasp.feedback_controller.time.monotonic',return_value=279.):
        assert not c.begin_candidate_recovery('quality_history_stable')
    c=controller_stub();c.bounded_candidate_recovery_enabled=False
    assert not c.begin_candidate_recovery('quality_history_stable')


def test_new_stable_candidate_interrupts_motion_but_insufficient_history_does_not():
    c=controller_stub();c.validation_after=13;c.candidate_recovery_deadline=126.
    memory=CandidateMemory()
    row=dict(history=[.9]*4,evidence=dict(compatible=True))
    c.eligible_candidates=lambda:[row] if memory.stable(row) else []
    c.policy.views.append(13)
    assert c.candidate_recovery_stop(122.) is None
    assert c.candidate_recovery_stop(126.)=='candidate_recovery_time_limit'
    row['history']=[.9]*12
    assert c.candidate_recovery_stop(123.)=='quality_history_stable'
    row['evidence']['compatible']=False
    assert c.candidate_recovery_stop(123.) is None


def test_transit_failure_reenters_active_observation_without_global_route_blacklist():
    c=controller_stub();c.validation_terminal_reason='observed_transit_unresolved'
    items=c.validation_trace[-1]['candidates']
    items[0]['result']='no_motion_plan_found'
    items.append(dict(result='pregrasp_endpoint_obstacle_blocked',pose=np.eye(4).tolist(),voxel=[4,5,6]))
    with patch('active_grasp.feedback_controller.time.monotonic',return_value=120.):
        assert c.begin_candidate_recovery('quality_history_stable')
    assert sorted(c.blocked_until.values())==[16,81]
    assert c.stop_reason is None and c.validation_terminal_reason is None
    assert c.candidate_recovery_deadline==126.


def test_screening_timeout_retains_unscreened_diverse_backups():
    first=dict(track_id=1);backup=dict(track_id=2)
    c=SimpleNamespace(policy=SimpleNamespace(),moveit=SimpleNamespace(
        move_group=SimpleNamespace(get_current_joint_values=lambda:[0.]*7)))
    with patch('active_grasp.candidate_screening.stable_memory_candidates',return_value=[first,backup]), \
         patch('active_grasp.candidate_screening.time.monotonic',side_effect=[100.,100.3,100.3]):
        ordered,event=screen_candidates(c,[first],np.empty((0,3)),102.)
    assert [c['track_id'] for c in ordered]==[1,2]
    assert event['probes']==[]
