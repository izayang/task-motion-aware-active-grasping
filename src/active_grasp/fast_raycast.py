"""Batched scoring with the same sample locations and surface crossings as NBV."""
from functools import lru_cache

import numpy as np
from numba import njit
from scipy.spatial import cKDTree


@njit(cache=True)
def score_views_rear_voxels(voxel_size, grid, rear_mask, region_weight_grid,
                            shadow_weight_grid, oris, poses, fx, fy, cx, cy,
                            u_mins, u_maxs, v_mins, v_maxs, t_maxs, t_step):
    stamps = np.zeros(grid.shape, np.int32)
    n = len(poses)
    geometry, regional, shadow = np.zeros(n), np.zeros(n), np.zeros(n)
    for a in range(n):
        rot, pos = oris[a], poses[a]
        for u in range(u_mins[a], u_maxs[a]):
            for v in range(v_mins[a], v_maxs[a]):
                # Keep the reference BLAS arithmetic even on voxel boundaries.
                direction = np.array([(u-cx)/fx, (v-cy)/fy, 1.0])
                direction = rot @ (direction / np.linalg.norm(direction))
                t, prev = 0., -1.
                while t < t_maxs[a]:
                    i = int((pos[0] + t * direction[0]) / voxel_size)
                    j = int((pos[1] + t * direction[1]) / voxel_size)
                    k = int((pos[2] + t * direction[2]) / voxel_size)
                    t += t_step
                    if not (0 <= i < grid.shape[0] and 0 <= j < grid.shape[1] and 0 <= k < grid.shape[2]):
                        continue
                    value = grid[i, j, k]
                    if value * prev < 0 and prev > -1:
                        break
                    prev = value
                    if rear_mask[i,j,k] and stamps[i,j,k] != a + 1:
                        stamps[i,j,k] = a + 1
                        geometry[a] += 1
                        regional[a] += region_weight_grid[i,j,k]
                        shadow[a] += shadow_weight_grid[i,j,k]
    return geometry, regional, shadow


@lru_cache(maxsize=1)
def warmup_fast_raycast():
    from .focused_contact import visible_segments
    points = np.zeros((1, 3))
    visible_segments(np.zeros(3), points, points, .01, .02)
    shape = (1, 1, 1)
    weights = np.ones(shape)
    bounds = np.zeros(1, dtype=np.int64)
    for dtype in (np.float32, np.float64):
        score_views_rear_voxels(1., np.zeros(shape, dtype), weights > 0, weights,
            weights, np.eye(3)[None], np.zeros((1,3)), 1., 1., 0., 0.,
            bounds, bounds, bounds, bounds, np.ones(1), 1.)


def rear_gains(policy, views, allowed, sigma, shadow_weights=None):
    grid = np.ascontiguousarray(-1. + 2. * policy.tsdf.get_grid())
    size = float(policy.tsdf.voxel_size)
    low = policy.T_task_base.apply(policy.bbox.min) / size
    high = policy.T_task_base.apply(policy.bbox.max) / size
    mask = (grid > -1.) & (grid < 0.)
    for axis, coords in enumerate(np.ogrid[tuple(slice(n) for n in grid.shape)]):
        mask &= (coords > low[axis]) & (coords < high[axis])
    ids = np.nonzero(mask)
    regional = np.zeros(grid.shape)
    shadow = np.ones(grid.shape)
    if len(ids[0]):
        centers = np.column_stack(ids) * size
        if len(allowed):
            distances = cKDTree(allowed).query(policy.T_base_task.apply(centers))[0]
            regional[ids] = np.exp(-.5 * (distances / sigma)**2)
        if shadow_weights is not None:
            shadow[ids] = shadow_weights(policy.T_base_task.apply(centers + .5 * size))

    fx, fy, cx, cy = (float(getattr(policy.intrinsic, k) / policy.downsample)
                      for k in ('fx', 'fy', 'cx', 'cy'))
    oris, poses, bounds, distances = [], [], [], []
    corners = np.asarray(policy.bbox.corners)
    for view in views:
        x, y, z = view.inv().apply(corners).T
        u = np.rint(fx*x/z + cx)
        v = np.rint(fy*y/z + cy)
        bounds.append((u.min(), u.max(), v.min(), v.max()))
        distances.append(z.max())
        task_view = policy.T_task_base * view
        oris.append(task_view.rotation.as_matrix())
        poses.append(task_view.translation)
    bounds = np.asarray(bounds, dtype=np.int64).reshape(-1,4).T.copy()
    return score_views_rear_voxels(size, grid, mask, regional, shadow,
        np.asarray(oris).reshape(-1,3,3), np.asarray(poses).reshape(-1,3),
        fx, fy, cx, cy, *bounds, np.asarray(distances), np.sqrt(3.) * size)
