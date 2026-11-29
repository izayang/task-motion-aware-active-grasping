"""Offline v3 policy, controller, and latency checks. No ROS node is started."""
import time
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

import numpy as np
import pytest
from scipy.spatial import cKDTree
from robot_helpers.spatial import Transform

from active_grasp.bbox import AABBox
from active_grasp.controller import ViewHalfSphere
from active_grasp.fast_raycast import rear_gains, warmup_fast_raycast
from active_grasp.focused_contact import observed_part_scale
from active_grasp.graspgen_policy import GraspGenPartPolicy
from active_grasp.part_task import ObservedPartMap, PartTask
from active_grasp.planned_camera import PlannedCameraController, joint_motion_time_proxy
from active_grasp.task_contact_score import combine_information
from active_grasp.task_motion_score import visible_rear_indices


def scene(seed=81, dtype=np.float32):
    rng = np.random.default_rng(seed)
    p = object.__new__(GraspGenPartPolicy)
    p.task, p.backend, p.information_mode = 'unconstrained', 'part_obb', 'focused'
    p.region_task = PartTask('handle', (1,))
    p.T_base_task = Transform.t_[.34, -.15, .18]
    p.T_task_base = p.T_base_task.inv()
    p.bbox = AABBox([.4225,-.0675,.225], [.565,.075,.345])
    p.view_sphere = ViewHalfSphere(p.bbox, .3)
    p.view_library = 'wide'
    p.intrinsic = NS(fx=230.498, fy=230.498, cx=160., cy=120., width=320, height=240)
    p.downsample = 10
    grid = np.zeros((40,40,40), dtype=dtype)
    grid[13:27,14:25,12:19] = rng.choice([0.,.15,.38,.5,.72,1.], size=(14,11,7))
    p.tsdf = NS(get_grid=Mock(side_effect=grid.copy), voxel_size=.0075)
    p.part_map = ObservedPartMap()
    p.part_map.points = rng.normal(p.bbox.center, [.015,.025,.009], (300,3))
    p.part_map.labels = np.ones(300, dtype=int)
    p.world_origin = np.zeros(3)
    cloud = NS(points=rng.normal(p.bbox.center,.05,(600,3)))
    cloud.voxel_down_sample = lambda _:cloud
    p.world_tsdf = NS(get_scene_cloud=lambda:cloud)
    p.memory = NS(records=[dict(id=i, pose=np.eye(4), priority=.90-.01*i,
        evidence=dict(compatible=True, points=p.part_map.points[i:i+2])) for i in range(12)])
    p.solve_cam_ik = Mock(return_value=np.zeros(7))
    views = p.generate_views(np.zeros(7))
    p.camera_frames = [views[0].as_matrix()]
    p.depth_frames = [np.full((240,320), .35)]
    p.views = views[:1]
    p.candidates = []
    return p, views


def legacy_gains(p, views, focused):
    ids = [visible_rear_indices(p, v, p.downsample) for v in views]
    geometry = np.array([len(idx) for idx in ids], dtype=float)
    allowed = p.part_map.allowed_points(p.region_task)
    sigma = observed_part_scale(allowed, p.tsdf.voxel_size)
    tree = cKDTree(allowed)
    regional = np.array([np.exp(-.5*(tree.query(p.T_base_task.apply(idx*p.tsdf.voxel_size))[0]/sigma)**2).sum()
                         for idx in ids])
    if focused:
        combined = combine_information(geometry, regional)
        from active_grasp.task_contact_score import predicted_visibility
        with patch('active_grasp.focused_contact.visible_segments', predicted_visibility):
            return p.focused_gains(views, geometry, combined, dict(region_gains=regional.tolist()))
    return geometry, regional


@pytest.mark.parametrize('seed,dtype', [(81,np.float32),(9,np.float64)])
def test_exact_raycast(seed, dtype):
    p, views = scene(seed, dtype)
    expected = legacy_gains(p, views, False)
    p.tsdf.get_grid.reset_mock()
    actual = rear_gains(p, views, p.part_map.points, observed_part_scale(p.part_map.points))
    p.tsdf.get_grid.assert_called_once()
    assert expected[0].min() > 0
    np.testing.assert_allclose(actual[:2], expected, atol=1e-10, rtol=0)
    np.testing.assert_array_equal(actual[0], actual[2])


def test_raycast_benchmark():
    p, views = scene()
    warmup_fast_raycast()
    legacy = lambda: legacy_gains(p, views, True)
    fast = lambda: p.gains(views)
    expected, actual = legacy(), fast()
    np.testing.assert_allclose(expected[:2], actual[:2], atol=1e-10, rtol=0)
    def median_ms(fn, n):
        times = []
        for _ in range(n):
            start = time.perf_counter()
            fn()
            times.append((time.perf_counter()-start)*1000)
        return float(np.median(times))
    old_ms, fast_ms = median_ms(legacy, 3), median_ms(fast, 9)
    print(f'32 views, 12 tracks, warm median: legacy {old_ms:.2f} ms, '
          f'v3 {fast_ms:.2f} ms, {old_ms/fast_ms:.1f}x (includes focused_utilities)')
    sigma = observed_part_scale(p.part_map.points)
    old_ray = median_ms(lambda:legacy_gains(p, views, False), 3)
    fast_ray = median_ms(lambda:rear_gains(p, views, p.part_map.points, sigma), 9)
    print(f'Raycast and regional weights alone: legacy {old_ray:.2f} ms, '
          f'v3 {fast_ray:.2f} ms, {old_ray/fast_ray:.1f}x')
    assert old_ray > 10 * fast_ray
    assert old_ms > 10 * fast_ms
    assert fast_ms < 25


@pytest.mark.parametrize('library,count', [('wide',32), ('original',16)])
def test_plan_reuses_ik_only_for_matching_pose_and_seed(library, count):
    p, views = scene()
    p.view_library = library
    q = np.arange(7, dtype=float)
    target = q + .12
    p.solve_cam_ik = Mock(return_value=target)
    views = p.generate_views(q)
    assert p.solve_cam_ik.call_count == len(views) == count
    controller = object.__new__(PlannedCameraController)
    controller.policy, controller.moveit = p, Mock()
    controller.view_planning_time = .2
    controller.moveit.plan.return_value = (False, None)
    controller.plan_candidates(views[:2], q + .00001)
    assert p.solve_cam_ik.call_count == count
    controller.moveit.plan.assert_called_with(list(target), .15, .15)
    controller.plan_candidates(views[:1], q + .001)
    controller.plan_candidates([Transform.identity()], q)
    assert p.solve_cam_ik.call_count == count + 2
    assert joint_motion_time_proxy(q, q) == 0.
    assert joint_motion_time_proxy(q, target) == pytest.approx(.12 / (.15*2.175))


def selector_scene():
    p, views = scene()
    c = NS(policy=p, path_decisions=[], voi_blocked_tracks=set(), voi_blocked_approaches=[],
           blocked_until={}, voi_recovery_cycles=0, eligible_candidates=lambda:[],
           unknown_points=np.empty((0,3)), _transit_obstacles=NS(surfaces=lambda _:np.empty((0,3))))
    return c, p, views


def test_blind_shadow_and_azimuth():
    from active_grasp.voi_view_selector import shadow_weights, voi_view_order
    c, p, views = selector_scene()
    camera = views[0].translation
    obs = (camera + p.bbox.center)[None] / 2
    c._transit_obstacles.surfaces = lambda _:obs
    p.part_map.labels[:] = 0
    np.testing.assert_equal(shadow_weights(camera, np.array([p.bbox.center, camera+.1]), obs), [3.,1.])
    _, objective = voi_view_order(c, views, np.zeros(7))
    assert objective['regime'] == 'A'
    assert objective['azimuth_novelty'][0] == pytest.approx(0)
    assert max(objective['azimuth_novelty']) == pytest.approx(1.)
    assert np.any(objective['shadow_gain'] > p.gains(views)[0])


def test_blocked_pose_keys_tracks_and_opposite_approaches():
    from active_grasp.voi_view_selector import voi_view_order
    from active_grasp.graspgen_geometry import pose_key, to_vgn_pose
    c, p, views = selector_scene()
    rows = p.memory.records
    rows[1]['pose'] = Transform.t_[.08,.01,.2].as_matrix()
    raw = to_vgn_pose(rows[1]['pose'])
    voxel = np.rint(p.T_task_base.apply(raw[:3,3]) / p.tsdf.voxel_size).astype(int)
    c.blocked_until[pose_key(voxel,raw[:3,:3])] = 10
    c.voi_blocked_tracks.add(0)
    c.voi_recovery_cycles = 1
    c.voi_blocked_approaches.append(np.array([1.,0.,0.]))
    _, objective = voi_view_order(c, views, np.zeros(7))
    assert objective['regime'] == 'B'
    assert objective['unblocked_tracks'] == list(range(2,12))
    assert len(p.focused_context['weights']) == 10
    best = views[np.argmax(objective['escape_gain'])]
    assert best.translation[0] > p.bbox.center[0]
    c.voi_blocked_tracks.update(range(12))
    assert voi_view_order(c, views, np.zeros(7))[1]['regime'] == 'B'


def test_verification_prefers_nearby_clear_view():
    from active_grasp.voi_view_selector import voi_view_order
    c, p, views = selector_scene()
    # Two nearly identical optical poses but different reachable arm branches.
    v0 = views[0]
    v1 = Transform(v0.rotation, v0.translation+[0,.001,0])
    p.last_view_iks[v0.as_matrix().tobytes()] = np.ones(7)
    p.last_view_iks[v1.as_matrix().tobytes()] = np.full(7,.01)
    p.candidates = [dict(track_id=2, priority=.81, grasp=NS(pose=Transform.from_translation(p.bbox.center)))]
    order, objective = voi_view_order(c, [v0,v1], np.zeros(7))
    assert objective['regime'] == 'C1' and order == [1,0]
    assert min(objective['verify_gain']) > 0


def test_midpoint_union_changes_ranking_without_adding_contacts_twice(monkeypatch):
    from active_grasp import voi_view_selector as selector
    c, p, views = selector_scene()
    q = np.zeros(7)
    for i, v in enumerate(views):
        p.last_view_iks[v.as_matrix().tobytes()] = np.full(7,i+.1)
    p.camera_frames = []
    p.self_mask = Mock()
    p.base_frame, p.cam_frame = 'base','cam'
    p.self_mask.transforms.side_effect = lambda qm:{'base':np.eye(4),'cam':Transform.t_[qm[0],0,0].as_matrix()}
    points = np.ones((2,3))
    def gains(views, **kwargs):
        gains = np.full(len(views),.1)
        qualities = np.repeat(gains[:,None], 2, axis=1)
        p.focused_context = dict(prior=np.zeros(2), weights=[1.], qualities=qualities,
                                 points=points, normals=points, scene=points, target=points, intrinsic={})
        return np.ones(len(views)), gains, dict(region_gains=gains.tolist(),contact_gains=gains.tolist())
    p.gains = gains
    # The third midpoint reveals both contacts. Other midpoints duplicate the endpoint.
    monkeypatch.setattr(selector, 'contact_quality', lambda pose,*_:np.full(2, 1. if abs(pose[0,3]-1.05)<1e-8 else .1))
    order, objective = selector.voi_view_order(c, views, q)
    assert objective['regime'] == 'C2' and objective['midpoint_views'] == list(range(6))
    assert p.self_mask.transforms.call_count == 6
    assert order[0] == 2
    gains = objective['trajectory_gain']
    assert gains[0] == pytest.approx(gains[-1]) and gains[2] > gains[0]


def test_rejections_filter_obstacles_and_free_rays_and_limit_recovery(monkeypatch):
    from active_grasp import feedback_controller as feedback, voi_recovery
    c = object.__new__(feedback.FeedbackGraspController)
    p, _ = scene()
    c.policy, c.observation_protocol, c.grasp_execution_profile = p, 'voi_g4', 'activegrasp'
    p.views, p.max_views, p.support_height, p.last_allowed_count = [None]*12, 80, .2, 10
    c.path_decisions, c.max_decisions = [], 8
    c.voi_recovery_cycles, c.voi_blocked_tracks, c.voi_blocked_approaches = 0, set(), []
    c.search_start, c.search_wall_limit, c.blocked_until, c.feedback_trace = 100., 180., {}, []
    fail = lambda n,reason:dict(track_id=n, pose=Transform.t_[0,0,.4].as_matrix(), voxel=[n,0,0],result=reason)
    c.validation_trace = [dict(candidates=[fail(2,'known_geometry_blocked'),fail(3,'no_motion_plan_found')])]
    c.select_author_candidate = lambda:None
    obs = np.array([[0.,.035,.345]])
    c._transit_obstacles = NS(surfaces=lambda _:obs)
    monkeypatch.setattr(voi_recovery, 'free_samples', lambda policy,points:points[:,1]<0.)
    assert c.validate_candidates() is None
    assert c.voi_blocked_tracks == {2,3} and len(c.voi_blocked_approaches) == 2
    assert sorted(c.blocked_until.values()) == [18,81]
    assert len(c.unknown_points) and np.all(c.unknown_points[:,1] > 0)
    assert np.linalg.norm(c.unknown_points-obs[0], axis=1).min() > .0075
    monkeypatch.setattr(feedback.time, 'monotonic', lambda:260.)
    for cycle in range(1,4):
        if cycle == 2:
            monkeypatch.setattr(feedback.time, 'monotonic', lambda:276.)
        c.validation_terminal_reason = 'observed_transit_unresolved'
        assert c.begin_candidate_recovery('quality_history_stable')
        assert not c.voi_moved_since_rejection
        assert c.voi_recovery_cycles == cycle and c.candidate_recovery_deadline == (270 if cycle == 1 else 280)
        assert c.validation_after == 14 and p.force_generate_next
    assert not c.begin_candidate_recovery('quality_history_stable')
    p.recovery_arrival = False
    assert p.should_generate(2,10) and p.force_generate_next
    assert p.should_generate(3,11) and not p.force_generate_next
    assert not p.should_generate(4,11)
    p.force_generate_next = p.recovery_arrival = True
    assert p.should_generate(4,10) and not p.force_generate_next
    c.voi_recovery_cycles = 1
    c.validation_trace[-1]['candidates'] = [fail(4, 'known_geometry_blocked')]
    assert not c.begin_candidate_recovery('quality_history_stable')
    c.validation_trace[-1]['candidates'] = []
    c.path_decisions = [None]*8
    assert not c.begin_candidate_recovery('quality_history_stable')
    c.path_decisions = []
    monkeypatch.setattr(feedback.time, 'monotonic', lambda:278.)
    assert not c.begin_candidate_recovery('quality_history_stable')


def test_early_stop_five_gates_and_stable_candidate():
    from active_grasp.fast_contact import fast_contact_evidence
    from active_grasp.graspgen_geometry import author_postprocessed_pose, to_vgn_pose
    from active_grasp.voi_recovery import voi_readiness, lane_points
    p, _ = scene()
    pose = Transform.t_[0,0,.4].as_matrix()
    points = np.array([[x,y,z+.4] for x in (-.02,.02) for y in (-.004,0.,.004)
                       for z in (.092,.096,.100)])
    p.part_map.points = points
    p.part_map.labels = np.ones(len(points),int)
    evidence = fast_contact_evidence(points,p.part_map.labels,pose[None],[1])[0]
    row = dict(history=[.90]*8, score=.90, pose=pose, evidence=evidence)
    p.support_height, p.finger_geometry = .2, None
    p.camera_frames = [np.eye(4), np.eye(4)]
    p.depth_frames = [np.full((240,320),.6)] * 2
    p.voi_obstacles = NS(surfaces=lambda _:np.empty((0,3)))
    ready = lambda: voi_readiness(p, row, False)['ready']
    p.views = [None]*8
    assert not ready()
    p.views.append(None)
    p.camera_frames[1][0,3] = .0599
    assert voi_readiness(p, row, False)['reason'] == 'insufficient_stereo_baseline'
    from scipy.spatial.transform import Rotation
    p.camera_frames[1][:3,:3] = Rotation.from_euler('z', 15, degrees=True).as_matrix()
    assert ready()
    p.camera_frames[1] = Transform.t_[.06,0,0].as_matrix()
    assert ready()
    assert not voi_readiness(p, row, True)['ready']
    for h in ([.9]*7, [.77]+[.9]*7, [.80]*8):
        row['history'] = h
        assert not ready()
    row['history'] = [.1]+[.9]*8
    with patch('active_grasp.voi_recovery.free_samples', return_value=np.arange(100)<71):
        assert not ready()
    with patch('active_grasp.voi_recovery.free_samples', return_value=np.arange(100)<72):
        assert ready()
    p.depth_frames[0][:] = .2
    assert not ready()
    p.depth_frames[0][:] = .6
    probes = lane_points(author_postprocessed_pose(to_vgn_pose(pose)), .012,.036,np.linspace(-.075,-.020,5),.205)
    p.voi_obstacles.surfaces = lambda _:probes[:1]
    assert not ready()
    p.voi_obstacles.surfaces = lambda _:np.empty((0,3))
    p.part_map.points = evidence['points']
    p.part_map.labels = np.ones(2,int)
    assert not ready()
    p.voi_early_stop = p.support_best_stable = True
    p.candidates = [dict(priority=.99,track_id=0,history_stable=False),
                    dict(priority=.9,track_id=1,history_stable=False,voi_ready=True,evidence_ready=True)]
    assert p.stable_candidates() == []
    p.candidates[1]['priority'] = .98
    assert [c['track_id'] for c in p.stable_candidates()] == [1]
    p.voi_mode = True
    p.candidates = [dict(priority=.9, history_stable=True, known_endpoint_blocked=True)]
    p.views = [None]*21
    assert p.stable_candidates() == []
    p.views.append(None)
    assert p.stable_candidates() == p.candidates


@pytest.mark.parametrize('counts,expected,calls', [([(4,0)],0,1), ([(0,0),(0,0)],0,1), ([(1,0),(0,0)],1,2), ([(0,1),(0,0)],1,2), ([(15,15)],0,1)])
def test_occluder_ranking_preserves_fallback_and_clear_fast_path(monkeypatch, counts, expected, calls):
    from active_grasp import observed_motion_selection as motion
    p = NS(support_height=.2, world_origin=np.zeros(3), known_table_prior={}, views=[None]*12)
    p.world_tsdf = NS(get_scene_cloud=lambda:NS(points=np.empty((0,3))))
    candidates = [dict(track_id=i, quality=.9, priority=.9-.01*i, voxel_index=[i,0,0],
                       grasp=NS(pose=Transform.t_[i*.03,0,.4])) for i in range(len(counts))]
    c = NS(policy=p, eligible_candidates=lambda:candidates, validation_trace=[],motion_check_budget_s=1.5,
           author_candidate_limit=4,phase_callback=lambda _:None,executor_log={},approach_occluder_soft_rank=True)
    p.voi_mode = True
    p.candidates = [dict(track_id=12, history_stable=True, known_endpoint_blocked=True),
                    dict(track_id=13, history_stable=True), dict(track_id=14, history_stable=True)]
    c.voi_blocked_tracks, c.blocked_until = {13}, {14: 13}
    c.candidate_key = lambda candidate: candidate['track_id']
    c._transit_obstacles = NS(surfaces=lambda _:np.ones((10,3)))
    c.action_feasibility_model = NS(evaluate=lambda *_:dict(gross_table_blocked=False,deep_arm_points=0,table_severity=0.))
    c.observed_motion_model = NS(names=['panda_link1','panda_hand','panda_leftfinger','panda_rightfinger'],
        state_counts=lambda cloud,q,padding:np.array([0,0,counts[int(q[0])][int(q[1])],0]))
    def prepare(controller, grasp, **kwargs):
        index = next(i for i,candidate in enumerate(candidates) if candidate['grasp'] is grasp)
        pt = NS(positions=np.full(7,index),time_from_start=NS(to_sec=lambda:.2))
        traj = NS(joint_trajectory=NS(points=[pt]))
        pt.positions[1] = 0
        app = NS(positions=pt.positions.copy(), time_from_start=pt.time_from_start)
        app.positions[1] = 1
        return dict(pre=traj, approach=NS(joint_trajectory=NS(points=[app])), retreat=traj)
    planner = Mock(side_effect=prepare)
    monkeypatch.setattr(motion, 'execute_author_grasp', planner)
    assert motion.select_feasible_candidate(c)['grasp'] is candidates[expected]['grasp']
    event = c.validation_trace[0]
    assert event['stable_backup_count'] == 0
    assert planner.call_count == calls and event['ready_comparisons'] == calls
    assert [(x['pregrasp_occluder_points'], x['approach_occluder_points'])
            for x in event['candidates']] == counts[:calls]
    pre, approach = counts[0]
    assert event['candidates'][0]['retreat_occluder_points'] == pre
    assert event['candidates'][0]['selection_score'] == pytest.approx(
        .9-.03*min(2*pre+approach, 25)+(.06 if pre == approach == 0 else 0.))


@pytest.mark.parametrize('blocked,chosen,attempts', [(False,4,5), (True,None,8)])
def test_v3_planner_caps_feasible_safety_checks(blocked, chosen, attempts):
    from active_grasp.random_nbv import plan_random_view
    p, views = scene()
    safety = NS(surfaces=lambda _:[], check=Mock(return_value=dict(blocked=blocked)))
    c = NS(policy=p,path_decisions=[],phase_callback=lambda _:None,refresh_observed_scene=lambda:{},
           camera_safety=lambda:safety,search_start=time.monotonic(),search_wall_limit=180.)
    c.plan_candidates = Mock(side_effect=[([None], [dict(feasible=i>=4, points=[])]) for i in range(8)])
    _, log = plan_random_view(c, views, np.zeros(7), list(range(32)), dict(method='voi_g4'))
    assert log['chosen'] == chosen and c.plan_candidates.call_count == attempts
    assert safety.check.call_count == attempts - 4


def test_stay_confirmation_and_recovery_arrival(monkeypatch):
    from active_grasp import voi_recovery as recovery
    c, p, _ = selector_scene()
    p.support_height, p.finger_geometry = .2, None
    row = dict(id=1, pose=Transform.t_[0,0,.4].as_matrix(), history=[.82])
    p.memory.records = [row]
    candidate = dict(track_id=1, quality=.84, priority=.80)
    p.candidates = [candidate]
    c.candidate_key = lambda _: 'pose'
    c.voi_stay_frames = 0
    check = Mock(return_value=dict(ready=True))
    monkeypatch.setattr(recovery, 'observed_readiness', check)
    monkeypatch.setattr(recovery, 'free_samples', lambda _,pts:np.arange(len(pts)) < 18)
    stay = lambda: recovery.should_stay_and_confirm(c)
    c.path_decisions = []
    assert not stay()
    c.path_decisions.append(dict(chosen=0))
    assert len(recovery.approach_probes(p, row)) == 30 and stay()
    p.joint_frames, p.T_grasp_ee = [np.zeros(7)], Transform.identity()
    p.solve_ee_ik = lambda seed,pose:seed+1
    c._transit_obstacles.surfaces = lambda _:np.array([[1.,1.,1.]])
    for obstructed_state in (1, 2):
        c.observed_motion_model = NS(state_counts=lambda _,q,padding=0.:np.array([int(q[0]==obstructed_state),0]))
        assert not stay()
    c.observed_motion_model.state_counts = lambda _,q,padding=0.:np.zeros(2)
    assert stay()
    c.feedback_trace, c.validation_after = [dict(action='voi_early_defer_to_full_window')], len(p.views) + 1
    assert not stay()
    c.feedback_trace = []
    for field in ('quality', 'priority'):
        candidate[field] -= .001
        assert not stay()
        candidate[field] += .001
    row['history'] = [.81]
    assert not stay()
    row['history'] = [.82]
    check.return_value = dict(ready=False)
    assert not stay()
    check.return_value = dict(ready=True)
    monkeypatch.setattr(recovery, 'free_samples', lambda _,pts:np.arange(len(pts)) < 17)
    assert not stay()
    c.voi_recovery_cycles = 1
    candidate.update(quality=.82, priority=.60)
    row['history'] = [.80]
    c.voi_moved_since_rejection = False
    assert not stay()
    c.voi_moved_since_rejection = True
    assert stay()
    c.voi_blocked_tracks.add(1)
    assert not stay()
    c.voi_blocked_tracks.clear()
    c.blocked_until['pose'] = len(p.views)+1
    assert not stay()
    c.blocked_until['pose'] = len(p.views)
    candidate['known_endpoint_blocked'] = True
    assert not stay()
    candidate['known_endpoint_blocked'] = False
    c._transit_obstacles.surfaces = lambda _:recovery.approach_probes(p,row)[:1]
    assert not stay()
    c._transit_obstacles.surfaces = lambda _:np.empty((0,3))
    c.voi_stay_frames = 8
    assert not stay()
    c.voi_stay_frames = 7
    assert stay()
    p.support_height = None
    assert not stay()


def test_voi_ready_candidates_stop_recovery():
    from active_grasp.feedback_controller import FeedbackGraspController
    c = object.__new__(FeedbackGraspController)
    p, _ = scene()
    c.policy, c.observation_protocol = p, 'voi_g4'
    c.candidate_recovery_deadline, c.validation_after = 10., len(p.views)
    c.candidate_key = lambda candidate: candidate['track_id']
    c.blocked_until, c.voi_blocked_tracks = {2:2}, {1}
    p.memory.records = []
    p.voi_early_stop = True
    p.candidates = [dict(track_id=i, quality=.88, priority=.89, grasp=NS(pose=Transform.identity()),
                         voi_ready=i!=3, known_endpoint_blocked=i==4) for i in range(5)]
    assert c.eligible_candidates() == p.candidates[:1]
    assert c.candidate_recovery_stop(1.) == 'quality_history_stable'
    p.voi_early_stop = False
    assert c.eligible_candidates() == [] and c.candidate_recovery_stop(1.) is None


def test_escape_gain_accounts_for_partial_gripper_scale_occlusion():
    from active_grasp.voi_view_selector import escape_gain
    positions = np.array([[0.,0.,0.]])
    probes = np.array([[1.,0.,0.], [1.,.2,0.]])
    # 18 mm misses a narrow optical ray but intrudes on the 22 mm gripper clearance.
    obstacles = np.array([[.5,0.,.018]])
    score = escape_gain(positions, probes.mean(axis=0), [], obstacles, probes)
    assert score == pytest.approx([.3 + .7 * .5])


def test_filter_grasps_uses_ik_and_caps_expensive_readiness_checks(monkeypatch):
    from active_grasp import voi_recovery
    from active_grasp.graspgen_geometry import CandidateMemory
    p, _ = scene()
    p.support_model, p.known_table_prior, p.finger_geometry = None, None, None
    p.part_map.points = np.empty((0,3))
    p.part_map.labels = np.empty(0,int)
    p.backend_trace, p.pool_trace, p.semantic_trace = [], [], [{}]
    p.support_info, p.support_cost_cache, p.observed_sweep_cache = None, {}, {}
    p.T_grasp_ee = Transform.identity()
    p.voi_early_stop = True
    p.support_best_stable = True
    p.memory = CandidateMemory()
    for i in range(6):
        m = Transform.from_translation(p.bbox.center+[.003*i,0.,-.105]).as_matrix()
        score = .95 - i*.01
        p.memory.records.append(dict(id=i,pose=m,score=score,priority=score,history=[score]*5,
            evidence=dict(compatible=True,width=.035,labels=[1,1])))
    # The strongest pose is unreachable and cannot consume a robustness check.
    p.solve_ee_ik = lambda q,pose:None if pose.translation[0] == p.bbox.center[0] else q
    checked = Mock(return_value=dict(ready=True,reason='verified_approach'))
    monkeypatch.setattr(voi_recovery, 'voi_readiness', checked)
    p.filter_grasps(NS(qual=np.ones((40,40,40))),np.zeros(7))
    assert [args.args[1]['id'] for args in checked.call_args_list] == [1,2,3]
    assert set(p.evidence_ready_ids) == {1,2,3}
    assert [c['track_id'] for c in p.stable_candidates()] == [1,2,3]
    p.voi_early_stop = False
    row = p.memory.records[0]
    p.memory.records = [dict(row, id=i, priority=.99-i*.001) for i in range(30)]
    for p.voi_mode, considered, retained in ((False,16,8), (True,24,12)):
        p.solve_ee_ik = lambda q,pose:None
        p.filter_grasps(NS(qual=np.ones((40,40,40))),np.zeros(7))
        assert p.backend_trace[-1]['ik_considered'] == considered and not p.candidates
        p.solve_ee_ik = lambda q,pose:q
        p.filter_grasps(NS(qual=np.ones((40,40,40))),np.zeros(7))
        assert len(p.candidates) == retained


def test_view_only_filters_table_conflicts_without_shortening_history(monkeypatch):
    from active_grasp import candidate_readiness
    from active_grasp.feedback_controller import FeedbackGraspController
    from active_grasp.graspgen_geometry import CandidateMemory

    p, _ = scene()
    p.voi_mode = p.support_best_stable = True
    p.support_model, p.known_table_prior, p.finger_geometry = None, None, None
    p.part_map.points, p.part_map.labels = np.empty((0, 3)), np.empty(0, int)
    p.backend_trace, p.pool_trace, p.semantic_trace = [], [], [{}]
    p.support_info, p.support_cost_cache, p.observed_sweep_cache = None, {}, {}
    p.T_grasp_ee = Transform.identity()
    p.solve_ee_ik = lambda q, pose: q
    p.memory = CandidateMemory()
    for i, (score, frames) in enumerate([(.99, 12), (.90, 12), (.91, 11), (.89, 12), (.88, 12)]):
        pose = Transform.from_translation(p.bbox.center + [.003*i, 0., -.105]).as_matrix()
        p.memory.records.append(dict(id=i, pose=pose, score=score, priority=score, history=[score]*frames,
                                     evidence=dict(compatible=True, width=.035, labels=[1, 1])))
    monkeypatch.setattr(candidate_readiness, 'nominal_table_conflict',
                        lambda pose, model, prior: pose is p.memory.records[0]['pose'])
    monkeypatch.setattr(candidate_readiness, 'observed_readiness', Mock(side_effect=AssertionError))
    p.filter_grasps(NS(qual=np.ones((40, 40, 40))), np.zeros(7))
    assert [c['track_id'] for c in p.candidates if c['known_endpoint_blocked']] == [0]
    assert not p.evidence_ready_ids
    assert [c['track_id'] for c in p.stable_candidates()] == [1, 3]

    c = object.__new__(FeedbackGraspController)
    c.policy, c.observation_protocol = p, 'voi_g4'
    c.candidate_recovery_deadline = time.monotonic() + 10
    c.candidate_key = lambda candidate: candidate['track_id']
    c.blocked_until, c.voi_blocked_tracks = {4: len(p.views) + 1}, {3}
    assert [candidate['track_id'] for candidate in c.eligible_candidates()] == [1]


def test_finite_ray_tubes_match_focused_visibility_oracle():
    from active_grasp.focused_contact import visible_segments
    from active_grasp.task_contact_score import predicted_visibility
    rng = np.random.default_rng(111)
    camera = np.array([.5,.1,.35])
    targets = camera + rng.normal(0,.05,(70,3))
    scene_cloud = np.vstack([camera + rng.normal(0,.06,(150,3)),targets])
    for radius,margin in ((.01,.02),(.003,.004)):
        for cloud in (scene_cloud, np.empty((0,3))):
            np.testing.assert_array_equal(visible_segments(camera,targets,cloud,radius,margin),
                                          predicted_visibility(camera,targets,cloud,radius,margin))


def test_soft_ranking_checks_mid_approach_and_prioritizes_distinct_backup():
    from active_grasp.observed_motion_selection import approach_occluder_points, distinct_backup
    q = np.arange(7,dtype=float)
    trajectory = NS(joint_trajectory=NS(points=[NS(positions=q),NS(positions=q+1)]))
    model = NS(names=['panda_hand','panda_rightfinger','panda_link4'],
               state_counts=Mock(side_effect=lambda _,q:np.array([2,3,100]) if .2<q[0]<.8 else np.zeros(3)))
    assert approach_occluder_points(model,np.ones((10,3)),trajectory) == 5
    assert model.state_counts.call_count == 8
    assert approach_occluder_points(model,np.empty((0,3)),trajectory) == 0
    def candidate(x):
        return dict(grasp=NS(pose=Transform.t_[x,0,.4]))
    assert not distinct_backup(candidate(0),candidate(.005))
    assert distinct_backup(candidate(0),candidate(.016))


@pytest.mark.parametrize('mode,arm', [('paired_view','voi_g4'),('paired_full','voi_g4_full')])
def test_paired_generator_preserves_layout_seed_and_backend(tmp_path,monkeypatch,mode,arm):
    import json
    from pathlib import Path
    import yaml
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]/'benchmarks/occlusion'))
    from voi_v3_pilot import paired_fixture
    stage = tmp_path/'to_002'
    stage.mkdir()
    rows = []
    for i in (1,2):
        config = f'case_{i}.yaml'
        (stage/config).write_text(yaml.safe_dump(dict(objects=[dict(object_id='/old/assets/025_mug',xyz=[i,0,0])])))
        rows.append(dict(ablation_arm='lazy_g4', case_id=i, backend_seed=9+i, backend='part_obb',
                         scene_id=f'case_{i}',config=config,target_index=0,object_id='025_mug'))
    (stage/'experiment_plan.json').write_text(json.dumps(dict(trials=rows,seed=9,reference_algorithm_commit='base')))
    result = paired_fixture(tmp_path,mode,2)
    a,b,c,d = result['trials']
    assert [r['ablation_arm'] for r in (a,b,c,d)] == [arm,'random_nbv','random_nbv',arm]
    for lhs,rhs in [(a,b),(d,c)]:
        assert lhs['observation_protocol'] == 'voi_g4'
        for key in ('case_id','backend_seed','backend','config','scene_id'):
            assert lhs[key] == rhs[key]
        assert lhs['voi_early_stop'] == lhs['approach_occluder_soft_rank'] == (mode=='paired_full')
        assert not rhs['voi_early_stop'] and not rhs['approach_occluder_soft_rank']


def test_visited_view_penalty_uses_command_and_frame_with_rotation():
    from scipy.spatial.transform import Rotation
    from active_grasp.voi_view_selector import visited_view_penalty, voi_view_order
    c, p, views = selector_scene()
    def view(x, degrees):
        return Transform(Rotation.from_euler('z', degrees, degrees=True), [x, 0, 0])
    c.path_decisions = [dict(chosen=None), dict(chosen=0, poses=[view(0, 0).as_matrix()])]
    p.camera_frames = [view(.2, 0).as_matrix()]
    probes = [view(.074, 21), view(.074, 23), view(.244, 14), view(.244, 16), view(.25, 0)]
    np.testing.assert_equal(visited_view_penalty(c, probes), [2., 0., .6, 0., 0.])
    c.path_decisions = [dict(chosen=i, poses=[v.as_matrix() for v in views]) for i in range(len(views))]
    p.part_map.labels[:] = 0
    objective = voi_view_order(c, views, np.zeros(7))[1]
    np.testing.assert_allclose(objective['visited_penalty'], 1.2)


@pytest.fixture
def multi400(monkeypatch):
    from pathlib import Path
    root = Path(__file__).resolve().parents[1]
    monkeypatch.syspath_prepend(str(root/'benchmarks/occlusion'))
    monkeypatch.syspath_prepend(str(root/'tools/reporting'))
    import register_voi_multi400 as reg
    return reg


def test_multi400_registration(multi400):
    reg = multi400
    suite = reg.read(reg.HERE/'multi400.json')
    preset = reg.read(reg.ROOT/'cfg/contact_regions/approach_repair.json')['runtime_overrides']
    stages, families = reg.schedule(suite, preset)
    assert [len(s) for s in stages.values()] == [4,96]+[100]*7
    assert list(stages) == [f'to_{n:03d}' for n in reg.ENDS]
    assert len({r['case_id'] for r in suite['trials']}) == 400
    assert sum(c[reg.VOI] for c in families.values()) == sum(c[reg.RANDOM] for c in families.values()) == 200
    assert sorted(c[reg.VOI] for c in families.values()) == [35,37,38,44,46]
    offset = 0
    for stage in stages.values():
        for i, r in enumerate(stage):
            pair = 1 + offset + i//2
            original = suite['trials'][pair-1]
            voi = (pair+i) % 2 == 1
            assert r['ablation_arm'] == (reg.VOI if voi else reg.RANDOM)
            assert r['observation_protocol'] == ('voi_g4' if voi else 'random_nbv')
            assert r['voi_early_stop'] == r['approach_occluder_soft_rank'] == voi
            assert not r['approach_backup'] and not r['check_final_approach']
            assert r['pair_number'] == pair and r['global_trial'] == i+1
            assert r['run_seed'] == r['backend_seed'] == original['backend_seed']
            assert r['cohort'] == 'multi400' and r['strict_audit']
            assert all(r[k] == v for k,v in preset.items())
            assert all(r[k] == v for k,v in original.items()
                       if k not in preset and k not in ('global_trial','ablation_arm'))
        offset += len(stage)//2


def test_multi400_report_matches_published_results_and_partial_cases(multi400):
    import report_voi_multi400 as report
    reg = multi400
    ref = reg.read(reg.REFERENCE)
    expected = reg.read(reg.REFERENCE.with_name('summary.json'))
    # Reverse the anchor order to catch accidental positional joins.
    anchor = [{k:r[k] for k in ('case_id',*report.GROUPS)} for r in reversed(ref['focused'])]
    arms = {reg.VOI:anchor}
    report.match_history(arms,ref)
    for method in report.HISTORY:
        rows = arms[method]
        assert [r['case_id'] for r in rows] == [r['case_id'] for r in anchor]
        s, old = report.pickup_stats(rows), expected[method]
        assert s['pickups'] == old['pickups'] and s['n'] == 400
        for k, original in [('mean_s','successful_time_s'),('observation_m','successful_observation_m'),
                            ('total_joint_rad','successful_total_joint_rad')]:
            assert s[k] == pytest.approx(old[original]['mean'])
        assert s['median_s'] == pytest.approx(old['successful_time_s']['median'])
        assert s['p90_s'] == pytest.approx(old['successful_time_s']['p90'])
        assert s['wilson95'] == pytest.approx(old['success_wilson95'], abs=1e-5)
    a,b = [dict(case_id=1,physical=1,task_s=2.),dict(case_id=2,physical=0,task_s=90.)], [
        dict(case_id=1,physical=1,task_s=4.),dict(case_id=2,physical=1,task_s=3.)]
    joint = report.joint_times(a,b,'physical',271202,40000)
    assert joint['n'] == 1 and joint['difference']['ci95'] == [-2.,-2.]
    assert joint['difference']['wins'] == 1
    delta = report.comparison(a,b,['physical'],271202,40000)['physical']
    assert (delta['wins'],delta['losses'],delta['ties']) == (0,1,1)
    assert delta['delta'] == -.5 and delta['ci95'] == [-1.,0.]
    for row in a:
        row['physical'] = 0
        row.update(entered=True,observation_m=.2,total_joint_rad=.4)
    assert report.joint_times(a,b,'physical',271202,40000)['difference'] is None
    stats = report.pickup_stats(a)
    assert stats['post_entry_loss'] == 2 and stats['mean_s'] is None


@pytest.mark.parametrize('paired', [True, False])
def test_multi400_interrupted_checkpoint_resumes_once(multi400, tmp_path, monkeypatch, paired):
    import run_voi_multi400 as runner
    reg = multi400
    monkeypatch.setattr(runner,'RAW',tmp_path)
    base = tmp_path/'to_002'
    base.mkdir()
    rows = [dict(global_trial=i+1, pair_number=i//2+1, scene_id=f's{i//2}', config=str(base/f's{i//2}.yaml'))
            for i in range(4)]
    reg.save(base/'experiment_plan.json',dict(trials=rows))
    reg.save(base/'protocol.json',{})
    stage = dict(name=base.name, n=4, plan_sha256=reg.sha(base/'experiment_plan.json'),
                 protocol_sha256=reg.sha(base/'protocol.json'))
    launches = []
    def launch(run, lock):
        launches.append(run.name)
        count = 3 if run == base else len(reg.read(run/'experiment_plan.json')['trials'])
        reg.save(run/'trial_records.json',[{}]*count)
        reg.save(run/'state_recordings.json',[dict(trial=i) for i in range(count)])
        return int(run == base)
    def suffix(parent, pending, run):
        assert parent == base and pending == rows[(2 if paired else 3):]
        run.mkdir()
        reg.save(run/'experiment_plan.json',dict(trials=[dict(r,global_trial=i,config=str(run/'s1.yaml'))
                                                         for i,r in enumerate(pending,1)]))
        reg.save(run/'protocol.json',{})
    def audit(run, partial):
        assert partial == (run == base)
        kept = runner.available_trials(run)
        if paired:
            kept = kept//2*2
        reg.save(run/('prefix_audit.json' if partial else 'strict_results.json'),dict(rows=[{}]*kept))
        return [{}]*kept
    monkeypatch.setattr(runner,'launch',launch)
    monkeypatch.setattr(runner,'verified_pair_rows',audit)
    monkeypatch.setattr(runner,'create_suffix',suffix)
    kwargs = {} if paired else dict(out=tmp_path, auditor=audit)
    runner.run_stage(stage,None,**kwargs)
    runner.run_stage(stage,None,**kwargs)
    checkpoint = reg.read(base/'checkpoint.json')
    assert checkpoint['kept'] == 4 and [p['n'] for p in checkpoint['parts']] == ([2,2] if paired else [3,1])
    assert launches == ['to_002','to_002_resume1']


def validation_scene(monkeypatch, size=1, frames=12):
    """Prepared actions encode the grasp/branch in joint 0 and stage in joint 1."""
    from active_grasp import observed_motion_selection as motion
    candidates = [dict(track_id=i, quality=.9, priority=.9-.01*i, voxel_index=(i,0,0),
                       grasp=NS(pose=Transform.t_[.4+.03*i,0,.4])) for i in range(size)]
    p = NS(T=12, views=[None]*frames, voi_early_stop=True, candidates=candidates,
           support_height=.2, known_table_prior={}, world_origin=np.zeros(3), T_grasp_ee=Transform.identity(),
           world_tsdf=NS(get_scene_cloud=lambda:NS(points=np.empty((0,3)))))
    c = NS(policy=p, eligible_candidates=lambda:candidates, validation_trace=[], executor_log={},
           motion_check_budget_s=1.5, author_candidate_limit=4, phase_callback=lambda _: None,
           approach_occluder_soft_rank=True, arm_configurations=True, balanced_search=True,
           author_grasp_map='observed_obstacles', arm_configuration_model=Mock(), moveit=Mock(),
           action_feasibility_model=Mock(), _transit_obstacles=NS(surfaces=lambda _:np.ones((1,3))),
           observed_motion_model=NS(names=['panda_link5','panda_hand'], state_counts=Mock(return_value=[0,0])))
    c.action_feasibility_model.evaluate.return_value = dict(gross_table_blocked=False, table_severity=0.,
                                                            deep_arm_points=0, pregrasp_deep_hand_points=0)
    c.action_feasibility_model.state.return_value = (0, {})
    p.solve_ee_ik = lambda seed, target: np.asarray(seed) + [0,1,0,0,0,0,0]

    def prepare(controller, grasp, **kwargs):
        branch = next(i for i, item in enumerate(candidates) if item['grasp'] is grasp)
        if 'pregrasp_joints' in kwargs:
            branch = kwargs['pregrasp_joints'][0]
        result = dict(target=grasp.pose)
        for i, stage in enumerate(('pre','approach','retreat')):
            pt = NS(positions=np.array([branch,i,0,0,0,0,0]), time_from_start=NS(to_sec=lambda:.2))
            result[stage] = NS(joint_trajectory=NS(points=[pt]))
        return result

    planner = Mock(side_effect=prepare)
    monkeypatch.setattr(motion, 'execute_author_grasp', planner)
    return c, planner


@pytest.mark.parametrize('risk', ['deep_arm', 'pre_hand', 'table', 'transit', 'arm_obstacle', 'retreat_hand', 'no_plan'])
def test_early_nonclear_defers_without_rejection_or_repair(monkeypatch, risk):
    from active_grasp.feedback_controller import FeedbackGraspController
    from active_grasp.observed_motion_selection import select_feasible_candidate
    c, planner = validation_scene(monkeypatch, frames=11)
    geometry = c.action_feasibility_model.evaluate.return_value
    if risk == 'deep_arm':
        geometry['deep_arm_points'] = 1
    elif risk == 'pre_hand':
        geometry['pregrasp_deep_hand_points'] = 1
    elif risk == 'table':
        geometry['table_severity'] = .15001
    elif risk == 'transit':
        c.executor_log['observed_transit_planning'] = dict(soft_contact_cost=.001)
    elif risk == 'arm_obstacle':
        c.observed_motion_model.state_counts.side_effect = lambda _, q, padding: [int(q[1]==1),0]
    elif risk == 'retreat_hand':
        c.observed_motion_model.state_counts.side_effect = lambda _, q, padding: [0,int(q[1]==2)]
    else:
        planner.side_effect = None
        planner.return_value = 'no_motion_plan_found'
    c.select_author_candidate = lambda: select_feasible_candidate(c)
    c.grasp_execution_profile, c.observation_protocol = 'activegrasp', 'voi_g4'
    c.feedback_trace, c.voi_recovery_cycles, c.blocked_until = [], 1, {}
    assert FeedbackGraspController.validate_candidates(c) is None
    event = c.validation_trace[-1]
    assert event['early_only_validation'] and event['result'] == c.validation_terminal_reason == 'early_stop_deferred_for_clearance'
    assert planner.call_count == 1
    c.arm_configuration_model.sample.assert_not_called()
    assert FeedbackGraspController.begin_candidate_recovery(c, 'quality_history_stable')
    assert c.voi_recovery_cycles == 1 and not c.blocked_until
    assert c.validation_terminal_reason is c.stop_reason is None
    assert c.validation_after == 13 and not hasattr(c, 'candidate_recovery_deadline')
    assert not hasattr(c.policy, 'force_generate_next')
    assert c.feedback_trace == [dict(action='voi_early_defer_to_full_window', frame=11, resume_at_frame=13)]


def test_early_validation_prefers_only_strict_primary(monkeypatch):
    from active_grasp.observed_motion_selection import select_feasible_candidate
    c, planner = validation_scene(monkeypatch, size=2, frames=9)
    c.policy.candidates[1]['priority'] = .5
    base = c.action_feasibility_model.evaluate.return_value
    c.action_feasibility_model.evaluate.side_effect = [dict(base, table_severity=.16), dict(base, table_severity=.15)]
    assert select_feasible_candidate(c)['grasp'] is c.policy.candidates[1]['grasp']
    assert planner.call_count == 2
    checks = c.validation_trace[-1]['candidates']
    assert [row['strictly_clear'] for row in checks] == [False, True]
    assert checks[0]['selection_score'] > checks[1]['selection_score']
    c.policy.candidates[0]['history_stable'] = True
    c.action_feasibility_model.evaluate.side_effect = [dict(base, table_severity=.16)]
    assert select_feasible_candidate(c)['grasp'] is c.policy.candidates[0]['grasp']
    assert not c.validation_trace[-1]['early_only_validation']


def test_hand_only_uses_all_four_slots_for_distinct_grasps(monkeypatch):
    from active_grasp.observed_motion_selection import select_feasible_candidate
    c, planner = validation_scene(monkeypatch, size=5)
    c.observed_motion_model.state_counts.side_effect = lambda _, q, padding: [0, int(q[0] < 3)]
    assert select_feasible_candidate(c)['grasp'] is c.policy.candidates[3]['grasp']
    assert planner.call_count == 4
    assert [r['track_id'] for r in c.validation_trace[-1]['candidates']] == [0,1,2,3]
    c.arm_configuration_model.sample.assert_not_called()


@pytest.mark.parametrize('failed_primary', [False, True])
def test_wide_repair_orders_branches_by_midpoint_and_goal(monkeypatch, failed_primary):
    from active_grasp.observed_motion_selection import select_feasible_candidate
    c, planner = validation_scene(monkeypatch)
    c.moveit.move_group.get_current_joint_values.return_value = np.zeros(7)
    c.arm_configuration_model.sample.return_value = [dict(q=np.array([i,0,0,0,0,0,0])) for i in (1,2,3,4)]
    solve = c.policy.solve_ee_ik
    c.policy.solve_ee_ik = lambda seed, target: None if seed[0] == 1 else solve(seed, target)
    c.observed_motion_model.state_counts.side_effect = lambda _,q,padding: [
        2 if q[0] == 0 else 10 if q[0] == 2 and q[1] == 1 else 0, 0]
    c.action_feasibility_model.state.side_effect = lambda _,q,prior: (int(q[0] == 3 and q[1] == .5), {})
    prepare = planner.side_effect
    if failed_primary:
        planner.side_effect = lambda *a, **kw: (prepare(*a, **kw) if 'pregrasp_joints' in kw else 'no_motion_plan_found')
    assert select_feasible_candidate(c) is not None
    assert c.arm_configuration_model.sample.call_args.kwargs == dict(wide=True)
    checks = c.validation_trace[-1]['candidates']
    assert [r['alternative_configuration']['q'][0] for r in checks[1:]] == [4, 3]
    assert checks[1]['selection_score'] == pytest.approx(.9+.06-.05)
    assert not checks[1]['strictly_clear']
    assert c.validation_trace[-1]['selected_rank'] == 1


def test_wide_ik_seeds_deduplicate_clip_and_stop_at_deadline():
    from active_grasp.arm_configurations import ArmConfigurations, NEUTRAL_Q
    model = object.__new__(ArmConfigurations)
    model.lower, model.upper = -np.ones(7)*1.6, np.ones(7)*1.6
    model.pose = lambda _:np.eye(4)
    model.solver = Mock()
    model.solver.get_ik.side_effect = lambda seed,*args: seed
    q = np.zeros(7)
    rows = model.sample(Transform.identity(), q, time.monotonic()+1, wide=True)
    assert len(rows) == model.solver.get_ik.call_count == 4
    np.testing.assert_allclose(rows[0]['q'], NEUTRAL_Q)
    np.testing.assert_allclose(rows[1]['q'], -rows[2]['q'])
    assert np.abs(rows[3]['q']).max() == pytest.approx(1.6-1e-4)
    model.solver.get_ik.reset_mock()
    model.solver.get_ik.side_effect = iter([q, np.ones(7), np.ones(7)+.01, None, -np.ones(7)])
    rows = model.sample(Transform.identity(), q, time.monotonic()+1, wide=True)
    assert len(rows) == 2
    assert model.solver.get_ik.call_args_list[-1].args[0] == pytest.approx(-np.clip(1.8*np.eye(7)[-1], -1.5999, 1.5999))
    model.solver.get_ik.reset_mock()
    assert not model.sample(Transform.identity(), q, time.monotonic()-1, wide=True)
    model.solver.get_ik.assert_not_called()


def test_dilated_hulls_count_arm_and_hand_without_mutating_robot_geometry():
    from active_grasp.observed_motion_selection import ObservedMotionCost, trajectory_occluder_counts
    model = object.__new__(ObservedMotionCost)
    model.names = ['panda_link6', 'panda_leftfinger']
    model.robot = NS(hulls=[(n,np.eye(4),None,None,None) for n in model.names],
                     transforms=lambda q:{model.names[0]:np.eye(4),model.names[1]:Transform.t_[1,0,0].as_matrix()})
    normals = np.vstack((np.eye(3), -np.eye(3)))
    model.equations = np.tile(np.c_[normals, np.full(6,-.01)], (2,1))
    model.bounds = np.tile(np.array([[-.01]*3,[.01]*3]), (2,1,1))
    model.offsets = np.array([0,6,12])
    obstacles = np.array([[x,0,0] for x in (.0119,.0121,1.009,1.0119,1.0121)])
    q = np.zeros(7)
    traj = NS(joint_trajectory=NS(points=[NS(positions=q)]))
    assert trajectory_occluder_counts(model,obstacles,traj) == (1,2)
    np.testing.assert_array_equal(model.state_counts(obstacles,q), [0,1])


@pytest.mark.parametrize('neutral_goal', [True, False])
def test_prescreen_costs_include_midpoint_and_neutral_goal(monkeypatch, neutral_goal):
    from active_grasp import candidate_screening as screening
    from active_grasp.arm_configurations import NEUTRAL_Q
    c, _ = validation_scene(monkeypatch, size=2)
    c.author_grasp_map = None
    p = c.policy
    p.solve_ee_ik = Mock(side_effect=[
        np.zeros(7), np.ones(7), np.full(7,2), np.full(7,3) if neutral_goal else None,
        np.full(7,4), np.full(7,5)])
    c.action_feasibility_model.state_components.side_effect = lambda _,q,prior: (3*int(q[0]==1),2*int(q[0]==0),{})
    c.observed_motion_model.state_counts.side_effect = lambda _,q,padding: [4*int(q[0]==.5),5*int(q[0]==1)]
    monkeypatch.setattr(screening,'stable_memory_candidates',lambda c,items:items)
    ordered, event = screening.screen_candidates(c,p.candidates,np.empty((0,3)),time.monotonic()+1)
    first = event['probes'][0]
    assert first['score'] == pytest.approx(.96 if neutral_goal else .9-.015*3-.035*3-.025*4-.03*5-.015*2)
    assert first['pregrasp_q'] == [2 if neutral_goal else 0]*7
    assert [x['track_id'] for x in ordered] == ([0,1] if neutral_goal else [1,0])
    np.testing.assert_array_equal(p.solve_ee_ik.call_args_list[2].args[0], NEUTRAL_Q)
    assert all(call.kwargs == dict(padding=.002) for call in c.observed_motion_model.state_counts.call_args_list)


@pytest.mark.parametrize('soft_hand', [False, True])
def test_full_action_score_matches_geometry_and_all_stages(monkeypatch, soft_hand):
    from active_grasp.observed_motion_selection import select_feasible_candidate
    c, _ = validation_scene(monkeypatch)
    c.arm_configurations, c.continuation_hand_cost = False, soft_hand
    c.action_feasibility_model.evaluate.return_value.update(
        deep_arm_points=9, pregrasp_deep_hand_points=3,
        samples=[dict(stage='pre',deep_arm_points=9),dict(stage='approach',deep_arm_points=4)])
    stage_counts = [(1,3), (5,2), (3,4)]
    c.observed_motion_model.state_counts.side_effect = lambda _,q,padding: stage_counts[int(q[1])]
    assert select_feasible_candidate(c) is not None
    check = c.validation_trace[-1]['candidates'][0]
    assert check['approach_deep_arm_points'] == 4 and check['arm_occluder_points'] == 5
    assert check['total_occluder_points'] == 9 and check['retreat_occluder_points'] == 4
    assert check['selection_score'] == pytest.approx(.9-.015*9-.015*3-.035*4-.025*5-.03*9)
    assert check['pregrasp_hand_soft_cost'] == pytest.approx(.015*3)


def test_disabled_flags_use_original_scoring_and_local_ik(monkeypatch):
    from active_grasp.observed_motion_selection import select_feasible_candidate
    c, _ = validation_scene(monkeypatch)
    c.approach_occluder_soft_rank = c.policy.voi_early_stop = c.policy.voi_mode = False
    c.action_feasibility_model.evaluate.return_value.update(deep_arm_points=4, pregrasp_deep_hand_points=3)
    c.arm_configuration_model.sample.return_value = []
    c._transit_obstacles.surfaces = Mock(side_effect=AssertionError)
    assert select_feasible_candidate(c) is not None
    event = c.validation_trace[-1]
    check = event['candidates'][0]
    assert check['selection_score'] == pytest.approx(.9-.015*4)
    assert 'strictly_clear' not in check and 'early_only_validation' not in event
    assert not c.arm_configuration_model.sample.call_args.kwargs
    c.observed_motion_model.state_counts.assert_not_called()


def test_v33_gate_and_stage_registration(multi400):
    import register_voi_v3_3_multi400 as reg
    suite = reg.read(reg.HERE/'multi400.json')
    preset = reg.read(reg.ROOT/'cfg/contact_regions/approach_repair.json')['runtime_overrides']
    stages = reg.schedule(suite, preset)
    assert list(stages) == [f'to_{n:03d}' for n in range(50,401,50)]
    gate = reg.schedule(suite, preset, gate=True)
    assert list(gate) == ['to_024']
    assert [r['case_id'] for r in gate['to_024']] == list(reg.GATE_IDS)
    old_stages, _ = multi400.schedule(suite, preset)
    frozen = {r['case_id']:r for rows in old_stages.values() for r in rows if r['ablation_arm'] == reg.VOI}
    assert [r['case_id'] for rows in stages.values() for r in rows] == list(frozen)
    for rows in [*stages.values(), gate['to_024']]:
        assert len(rows) in (24,50)
        for i, row in enumerate(rows, 1):
            assert row == dict(frozen[row['case_id']], global_trial=i)


@pytest.mark.parametrize('gate', [False, True])
def test_v33_report_joins_matched_cases(multi400, tmp_path, monkeypatch, gate):
    import report_voi_v3_3_multi400 as report
    ids = list(report.GATE_IDS) if gate else [10, 2, 399]
    def result(case_id, picked):
        return dict(case_id=case_id, physical=picked, clean_task_success=False, task_s=float(case_id))
    current = {(report.VOI,cid):result(cid,True) for cid in ids}
    previous = {(arm,cid):result(cid,arm == report.RANDOM) for cid in reversed(ids) for arm in (report.VOI,report.RANDOM)}
    monkeypatch.setattr(report, 'audited', lambda out,*_:current if out == tmp_path else previous)
    report.report(tmp_path, gate=gate, partial=not gate)
    output = (tmp_path/'report.md').read_text()
    assert f'| VOI-TAMP v3.3 | {len(ids)} | 0 |' in output
    if gate:
        assert all(f'| {cid} | 1 / 0 / {cid:.2f} | 0 / 0 / {cid:.2f} | 1 / 0 / {cid:.2f} |' in output for cid in ids)
    else:
        frozen = multi400.read(multi400.REFERENCE)
        for name in ('geometry','region','coupled','focused'):
            pickups = sum(r['physical_success'] for r in frozen[name] if r['case_id'] in ids)
            assert f'| {name} | {pickups} | — |' in output
