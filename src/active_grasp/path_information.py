"""Small-sample path information for the existing continuously sensing loop.

Inspired by ActPerMoMa (ICRA 2024), not a reproduction of its mobile planner.
Only current TSDF, observed cloud/depth and task-compatible VGN hypotheses
are used. Visibility is a prediction, never permission to execute a grasp.
"""
import numpy as np

from .task_contact_score import alignment, predicted_visibility, project


def sample_path_points(path, count=3):
    """Select existing timed waypoints, not a Cartesian shortcut between views.

    Exclude the start, include the endpoint. Nearest actual waypoints approximate
    equal-time samples. No new states or trajectories are sent to execution.
    """
    if count < 1:
        raise ValueError('At least one sample required')
    if not path.get('checked', True) or not path['feasible'] or not path['points']:
        return []
    times = np.array([p['t'] for p in path['points']], float)
    if not np.isfinite(times).all() or np.any(np.diff(times) < 0) or times[-1] <= 0:
        raise ValueError('Expected finite monotonic positive trajectory timing')
    targets = np.linspace(0., times[-1], count+1)[1:]
    ids = np.unique([int(np.argmin(abs(times-t))) for t in targets] + [len(times)-1])
    return [path['points'][i] for i in ids if times[i] > 0]


def union_count(index_sets):
    nonempty = [np.asarray(x, dtype=int).reshape(-1, 3) for x in index_sets if len(x)]
    return len(np.unique(np.concatenate(nonempty), axis=0)) if nonempty else 0


def best_contact_gain(qualities, prior, weights):
    """A contact gets its best new viewing quality, not one credit per frame."""
    prior, weights = np.asarray(prior), np.asarray(weights)
    if not len(prior) or not len(qualities):
        return 0.
    best = np.max(np.asarray(qualities), axis=0)
    return float(weights @ np.maximum(best-prior, 0.))


def contact_quality(pose, points, normals, cloud, intrinsic):
    if not len(points):
        return np.empty(0)
    _, _, inside = project(points, pose, intrinsic)
    visible = inside & predicted_visibility(pose[:3, 3], points, cloud)
    return alignment(pose[:3, 3], points, normals) * visible


def corridor_visibility(pose, points, cloud, intrinsic):
    if not len(points):
        return np.empty(0, bool)
    _, _, inside = project(points, pose, intrinsic)
    return inside & predicted_visibility(pose[:3, 3], points, cloud,
                                         radius=.01, endpoint_margin=.006)


def bounded_rear_indices(policy, view, grid):
    """Original rear-surface proxy, with a bounded image frustum for transit.

    Unlike hemisphere endpoints, transit cameras may point away or have the
    target behind the image plane. Clip rays to the actual image; use all image
    pixels if the box straddles the near plane. No simulator visibility query.
    """
    from .nbv import raycast
    scale = policy.downsample
    intr = policy.intrinsic
    fx, fy, cx, cy = (getattr(intr, k)/scale for k in ('fx', 'fy', 'cx', 'cy'))
    corners = np.array([view.inv().apply(p) for p in policy.bbox.corners])
    width, height = int(np.ceil(intr.width/scale)), int(np.ceil(intr.height/scale))
    if corners[:, 2].max() <= .02:
        return np.empty((0, 3), int)
    if corners[:, 2].min() <= .02:
        u0, u1, v0, v1 = 0, width, 0, height
    else:
        uv = (corners[:, :2]/corners[:, 2, None]*[fx, fy]+[cx, cy]).round().astype(int)
        u0, v0 = np.maximum(uv.min(axis=0), [0, 0])
        u1, v1 = np.minimum(uv.max(axis=0), [width, height])
    if u0 >= u1 or v0 >= v1:
        return np.empty((0, 3), int)
    size = policy.tsdf.voxel_size
    pose = policy.T_task_base * view
    ids = raycast(size, grid, pose.rotation.as_matrix(), pose.translation,
                  fx, fy, cx, cy, u0, u1, v0, v1, 0.,
                  float(np.linalg.norm(corners, axis=1).max()), np.sqrt(3)*size)
    if not len(ids):
        return np.empty((0, 3), int)
    ids = np.unique(ids, axis=0)
    low = policy.T_task_base.apply(policy.bbox.min)/size
    high = policy.T_task_base.apply(policy.bbox.max)/size
    ids = ids[((ids > low) & (ids < high)).all(axis=1)]
    values = grid[tuple(ids.T)]
    return ids[(values > -1) & (values < 0)]
