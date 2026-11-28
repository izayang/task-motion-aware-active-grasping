"""Observed approach-lane evidence shared by recovery and early readiness."""
from itertools import product

import numpy as np
from scipy.spatial import cKDTree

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


def voi_readiness(policy, row, table_blocked):
    history = row['history'][-5:]
    if len(history) < 5 or min(history) < .78 or np.mean(history) < .84:
        return dict(ready=False, reason='quality_history')
    if table_blocked:
        return dict(ready=False, reason='known_hand_goal_below_table')
    if policy.support_height is None:
        return dict(ready=False, reason='missing_support_height')
    check = observed_readiness(policy.part_map.points, policy.part_map.labels, row,
                              policy.region_task.allowed_parts, policy.finger_geometry)
    if not check['ready'] or min(check['contact_patch_points']) < 4 or check['compatible_fraction'] < .83:
        return dict(check, ready=False, reason='insufficient_bilateral_support')
    post = author_postprocessed_pose(to_vgn_pose(row['pose']))
    probes = lane_points(post, .012, .036, np.linspace(-.075,-.020,5), policy.support_height+.005)
    free = float(free_samples(policy, probes).mean()) if len(probes) else 0.
    obstacles = policy.voi_obstacles.surfaces(policy)
    near = int(np.count_nonzero(cKDTree(obstacles).query(probes)[0] <= .008)) if len(obstacles) else 0
    ready = free >= .65 and near == 0
    return dict(check, ready=ready, free_fraction=free, occluder_intrusions=near,
                reason='verified_approach' if ready else 'unverified_approach')
