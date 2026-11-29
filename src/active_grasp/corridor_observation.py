"""Depth-evidence proxy for a prospective arm corridor, never a safety oracle.

Only archived observations and known robot geometry are used. Full-arm mesh
collision checking is separate. Finite samples do not certify unseen volume.
"""
import itertools
import numpy as np
from .task_contact_score import project,predicted_visibility


def camera_intrinsics(policy):
    return {k:getattr(policy.intrinsic, k) for k in ('fx','fy','cx','cy','width','height')}


def seen_free(points,poses,depths,intrinsic,clearance=.006,far_clip=None):
    """No-hit rays are free only with an explicit known sensor contract.

    Default: invalid/saturated real sensor depths remain unknown. The current
    noiseless Bullet camera reports its 1m far clip for no intersection, which
    supplies free-ray evidence strictly BEFORE 1m, never beyond it. This does
    not add a fictitious surface at the clipping plane to either TSDF.
    """
    free=np.zeros(len(points),bool)
    for pose,depth in zip(poses,depths):
        uv,z,valid=project(points,np.asarray(pose),intrinsic)
        ids=np.flatnonzero(valid & ~free)
        xy=uv[ids].astype(int)
        measured=depth[xy[:,1],xy[:,0]]
        valid_range=measured<.99 if far_clip is None else measured<=far_clip+.001
        distance=measured if far_clip is None else np.minimum(measured,far_clip)
        good=np.isfinite(measured)&(measured>0)&valid_range&(z[ids]+clearance<distance)
        free[ids[good]]=True
    return free


def corridor_samples(policy,trajectories,max_states=18):
    """Distal-link center/box-corner samples near the manipulation workspace."""
    points=[]
    offsets=np.r_[np.zeros((1,3)),np.array(list(itertools.product([-1.,1.],repeat=3)))*.8]
    for trajectory in trajectories:
        states=trajectory.joint_trajectory.points
        for i in np.unique(np.linspace(0,len(states)-1,min(max_states,len(states))).astype(int)):
            transforms=policy.self_mask.transforms(states[i].positions)
            for link,origin,lo,hi,_ in policy.self_mask.hulls:
                if link not in ('panda_link5','panda_link6','panda_link7','panda_hand','panda_leftfinger','panda_rightfinger'):continue
                matrix=transforms[link]@origin
                local=(lo+hi)/2+offsets*(hi-lo)/2
                world=local@matrix[:3,:3].T+matrix[:3,3]
                # Intended target contact may be occupied. This exception is
                # limited to finger samples; palm/arm remain protected.
                if link in ('panda_leftfinger','panda_rightfinger'):
                    world=world[~((world>=policy.bbox.min-.005)&(world<=policy.bbox.max+.005)).all(axis=1)]
                points.extend(world)
    if not points:return np.empty((0,3))
    points=np.asarray(points)
    keep=(points>=policy.world_origin).all(axis=1)&(points<=policy.world_origin+.6).all(axis=1)
    keep &= points[:,2]>policy.bbox.min[2]+.01
    points=points[keep]
    _,ids=np.unique(np.rint(points/.01).astype(int),axis=0,return_index=True)
    return points[np.sort(ids)]


def corridor_evidence(policy,trajectories):
    points=corridor_samples(policy,trajectories)
    intr=camera_intrinsics(policy)
    far_clip=getattr(policy,'depth_far_clip_free',None)
    free=seen_free(points,policy.camera_frames,policy.depth_frames,intr,far_clip=far_clip)
    # Empty sampling is unresolved, not perfect coverage.
    ratio=float(free.mean()) if len(free) else 0.
    return points[~free],dict(samples=len(points),free_samples=int(free.sum()),free_fraction=ratio,
        criterion='past measured free ray extends at least 6mm beyond sample',
        known_simulated_no_hit_range_m=far_clip,
        scope='finite distal-link samples inside observed-map workspace; not a full-volume certificate')


def corridor_view_gains(policy,views,unknown):
    if not len(unknown):return np.zeros(len(views))
    # Bound diagnostic query cost with deterministic, uniformly spaced samples.
    points=np.asarray(unknown)[np.unique(np.linspace(0,len(unknown)-1,min(192,len(unknown))).astype(int))]
    intr=camera_intrinsics(policy)
    cloud=policy.world_tsdf.get_scene_cloud().voxel_down_sample(.015)
    cloud=np.asarray(cloud.points)+policy.world_origin
    gains=[]
    for view in views:
        _,_,visible=project(points,view.as_matrix(),intr)
        visible &= predicted_visibility(view.translation,points,cloud,radius=.01,endpoint_margin=.006)
        gains.append(float(visible.sum()))
    return np.asarray(gains)
