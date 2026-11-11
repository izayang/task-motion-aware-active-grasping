"""Experimental task/distance scoring; the author baseline is kept separately.

This module is first evaluated in an offline candidate-level ablation. It does
not replace the robot controller or claim collision-free execution of a path.
"""
import numpy as np
from scipy.ndimage import gaussian_filter
from robot_helpers.spatial import Rotation
from .nbv import raycast


def direction_weights(prediction, voxel_size, bbox, task_to_base, task):
    """Emphasize neighborhoods of direction-compatible VGN hypotheses.

    This uses only the current VGN output and the supplied target bounding box.
    When no compatible hypothesis exceeds 0.2 quality, return uniform weights.
    The low seed threshold is not a grasp-execution acceptance threshold.
    """
    indices=np.indices(prediction.qual.shape).reshape(3,-1).T
    rotations=Rotation.from_quat(prediction.rot.reshape(4,-1).T)
    axes=task_to_base.rotation.apply(rotations.apply([0.,0.,1.]))
    centers=task_to_base.apply(indices*voxel_size)
    tips=centers+.05*axes
    inside=np.logical_and(tips>bbox.min,tips<bbox.max).all(axis=1)
    angles=np.rad2deg(np.arccos(np.clip(-axes[:,2],-1,1)))
    if task=='top': compatible=angles<=30
    elif task=='side': compatible=(angles>=60)&(angles<=120)
    else: raise ValueError(task)
    quality=prediction.qual.ravel()
    seeds=inside&compatible&(quality>.2)
    if not seeds.any():
        return np.ones_like(prediction.qual),dict(seed_count=0,fallback='uniform')
    field=gaussian_filter(np.where(seeds,quality,0).reshape(prediction.qual.shape),sigma=3)
    return 1+4*field/field.max(),dict(seed_count=int(seeds.sum()),fallback=None)


def visible_rear_indices(policy,view,downsample=10):
    grid=-1+2*policy.tsdf.get_grid()
    size=policy.tsdf.voxel_size
    fx,fy=policy.intrinsic.fx/downsample,policy.intrinsic.fy/downsample
    cx,cy=policy.intrinsic.cx/downsample,policy.intrinsic.cy/downsample
    corners=np.array([view.inv().apply(p) for p in policy.bbox.corners]).T
    u=(fx*corners[0]/corners[2]+cx).round().astype(int)
    v=(fy*corners[1]/corners[2]+cy).round().astype(int)
    task_view=policy.T_task_base*view
    ids=raycast(size,grid,task_view.rotation.as_matrix(),task_view.translation,fx,fy,cx,cy,
                u.min(),u.max(),v.min(),v.max(),0.,corners[2].max(),np.sqrt(3)*size)
    if len(ids)==0:return np.empty((0,3),dtype=int)
    ids=np.unique(ids,axis=0)
    low=policy.T_task_base.apply(policy.bbox.min)/size
    high=policy.T_task_base.apply(policy.bbox.max)/size
    ids=ids[np.logical_and(ids>low,ids<high).all(axis=1)]
    values=grid[tuple(ids.T)]
    return ids[(values>-1)&(values<0)]


def utility(gains,costs=None,motion_weight=1.):
    gains=np.asarray(gains,dtype=float)
    scores=gains/max(float(gains.sum()),1e-12)
    if costs is not None:
        costs=np.asarray(costs,dtype=float)
        scores-=motion_weight*costs/max(float(costs.sum()),1e-12)
    return scores
