"""Observed approach-lane evidence shared by recovery and early readiness."""
from itertools import product

import numpy as np
from robot_helpers.spatial import Transform
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from .candidate_readiness import observed_readiness
from .corridor_observation import camera_intrinsics, seen_free
from .graspgen_geometry import author_postprocessed_pose, pose_key, to_vgn_pose
from .observed_obstacles import obstacle_map


REJECTIONS = {'known_geometry_blocked', 'pregrasp_endpoint_obstacle_blocked',
              'pregrasp_obstacle_path_blocked', 'retreat_obstacle_path_blocked',
              'no_motion_plan_found', 'approach_plan_incomplete', 'retreat_plan_incomplete',
              'pregrasp_repair_budget_exhausted'}


def lane_points(pose, x, y, z, floor):
    local = np.array(list(product((-x, 0., x), (-y, y), z)))
    points = local @ pose[:3,:3].T + pose[:3,3]
    return points[points[:,2] > floor]


def free_samples(p, points):
    return seen_free(points, p.camera_frames, p.depth_frames, camera_intrinsics(p),
                     far_clip=getattr(p, 'depth_far_clip_free', None))


def record_rejections(controller):
    p = controller.policy
    chunks = []
    for item in controller.validation_trace[-1]['candidates']:
        if item.get('result') not in REJECTIONS:
            continue
        raw = np.asarray(item['pose'])
        pose = author_postprocessed_pose(raw)
        if 'track_id' in item:
            controller.voi_blocked_tracks.add(item['track_id'])
        controller.voi_blocked_approaches.append(pose[:3,2].copy())
        key = pose_key(item['voxel'], raw[:3,:3])
        fixed = item['result'] == 'known_geometry_blocked'
        expiry = p.max_views + 1 if fixed else len(p.views) + 6
        controller.blocked_until[key] = max(expiry, controller.blocked_until.get(key, 0))
        if not fixed:
            chunks.append(lane_points(pose, .010, .035, np.linspace(-.085,-.025,7), p.support_height))
    unknown = np.empty((0,3))
    if chunks:
        points = np.unique(np.concatenate(chunks), axis=0)
        unknown = points[~free_samples(p, points)]
        obstacles = obstacle_map(controller).surfaces(p)
        if len(obstacles):
            unknown = unknown[cKDTree(obstacles).query(unknown)[0] > .0075]
    controller.unknown_points = unknown
    controller.validation_trace[-1]['unknown_points'] = unknown.tolist()


def unblocked_candidate(controller, candidate):
    return (candidate['track_id'] not in getattr(controller, 'voi_blocked_tracks', set())
            and not candidate.get('known_endpoint_blocked', False)
            and len(controller.policy.views) >= controller.blocked_until.get(
                controller.candidate_key(candidate), 0))


def approach_probes(policy, row):
    post = author_postprocessed_pose(to_vgn_pose(row['pose']))
    return lane_points(post, .012, .036, np.linspace(-.075, -.020, 5), policy.support_height + .005)


def should_stay_and_confirm(controller):
    p = controller.policy
    if not controller.path_decisions or not getattr(controller, 'voi_moved_since_rejection', True):
        return False
    trace = getattr(controller, 'feedback_trace', None)
    if (trace and trace[-1].get('action') == 'voi_early_defer_to_full_window'
            and len(p.views) < getattr(controller, 'validation_after', 0)):
        return False
    if controller.voi_stay_frames >= 8 or p.support_height is None:
        return False
    records = {row['id']: row for row in p.memory.records}
    tree = None
    for candidate in p.candidates:
        if not unblocked_candidate(controller, candidate):
            continue
        row = records[candidate['track_id']]
        if not row['history']:
            continue
        quality, latest = candidate['quality'], row['history'][-1]
        recovery = controller.voi_recovery_cycles > 0 and quality >= .82 and latest >= .80
        if not recovery:
            if quality < .84 or candidate['priority'] < .80 or latest < .82:
                continue
            check = observed_readiness(p.part_map.points, p.part_map.labels, row,
                                       p.region_task.allowed_parts, p.finger_geometry)
            if not check['ready']:
                continue
        probes = approach_probes(p, row)
        if not len(probes):
            continue
        if tree is None:
            tree = cKDTree(obstacle_map(controller).surfaces(p))
        if np.any(tree.query(probes)[0] <= .008):
            continue
        if not recovery:
            if free_samples(p, probes).mean() < .60:
                continue
            if hasattr(controller, 'observed_motion_model') and len(p.joint_frames):
                target = Transform.from_matrix(author_postprocessed_pose(to_vgn_pose(row['pose']))) * p.T_grasp_ee
                qpre = p.solve_ee_ik(p.joint_frames[-1], target * Transform.t_[0, 0, -.06])
                qgoal = None if qpre is None else p.solve_ee_ik(qpre, target)
                if qgoal is not None and len(tree.data) and any(
                        np.any(controller.observed_motion_model.state_counts(tree.data, q, padding=.002) > 0)
                        for q in (qpre, qgoal)):
                    continue
        return True
    return False


def voi_readiness(policy, row, table_blocked):
    history = row['history'][-8:]
    if len(policy.views) < 9 or len(history) < 8 or min(history) < .78 or np.mean(history) < .84:
        return dict(ready=False, reason='quality_history')
    if len(policy.views) < 12:
        frames = policy.camera_frames
        if not any(np.linalg.norm(f[:3, 3] - frames[0][:3, 3]) >= .06 or
                   Rotation.from_matrix(f[:3, :3] @ frames[0][:3, :3].T).magnitude() >= np.deg2rad(15)
                   for f in frames[1:]):
            return dict(ready=False, reason='insufficient_stereo_baseline')
    if table_blocked:
        return dict(ready=False, reason='known_hand_goal_below_table')
    if policy.support_height is None:
        return dict(ready=False, reason='missing_support_height')
    check = observed_readiness(policy.part_map.points, policy.part_map.labels, row,
                              policy.region_task.allowed_parts, policy.finger_geometry)
    if not check['ready'] or min(check['contact_patch_points']) < 4 or check['compatible_fraction'] < .83:
        return dict(check, ready=False, reason='insufficient_bilateral_support')
    probes = approach_probes(policy, row)
    free = float(free_samples(policy, probes).mean()) if len(probes) else 0.
    obstacles = policy.voi_obstacles.surfaces(policy)
    near = int(np.count_nonzero(cKDTree(obstacles).query(probes)[0] <= .008)) if len(obstacles) else 0
    ready = free >= .72 and near == 0
    return dict(check, ready=ready, free_fraction=free, occluder_intrusions=near,
                reason='verified_approach' if ready else 'unverified_approach')
