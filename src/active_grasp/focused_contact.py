"""Observed-part scale and candidate-specific missing-contact information.

All inputs are accumulated visible points, candidate contacts and past depth.
No unseen labels or simulator geometry. Viewing utility is a proxy, not entropy.
"""
import numpy as np
from numba import njit

from .task_contact_score import observed_quality, alignment, project


def observed_part_scale(points, voxel_size=.0075):
    """Use the robust middle PCA extent, bounded by map resolution and 25 mm.

    The long axis of a screwdriver must not spread its contact ROI over its
    entire length. Sparse first sightings retain a minimum usable map scale.
    """
    if len(points) < 6:
        return max(1.5 * voxel_size, .012)
    points = np.asarray(points, float)
    centered = points - points.mean(axis=0)
    _, axes = np.linalg.eigh(centered.T @ centered / len(points))
    projected = centered @ axes
    extents = np.quantile(projected, .9, axis=0) - np.quantile(projected, .1, axis=0)
    return float(np.clip(.5 * np.median(extents), 1.5 * voxel_size, .025))


def deficit_gain(quality, prior, grasp_weights):
    """Reward resolving the weaker finger, plus partial progress on either side.

    75% bilateral bottleneck improvement and 25% mean contact improvement.
    Complete past evidence produces zero gain; reobserving one strong side
    contributes less than resolving the weak side. Inputs pair two contacts.
    """
    prior = np.asarray(prior).reshape(-1, 2)
    after = np.maximum(prior, np.asarray(quality).reshape(-1, 2))
    progress = .75 * (after.min(axis=1) - prior.min(axis=1))
    progress += .25 * (after.mean(axis=1) - prior.mean(axis=1))
    return float(np.asarray(grasp_weights) @ progress)


@njit(cache=True)
def visible_segments(camera, points, cloud, radius, margin):
    """Same finite ray tubes as predicted_visibility, short-circuit at the first hit."""
    visible = np.ones(len(points), np.bool_)
    if not len(cloud):
        return visible
    for i in range(len(points)):
        ray = points[i] - camera
        length = np.linalg.norm(ray)
        if length < .02:
            visible[i] = False
            continue
        dx, dy, dz = ray / length
        for j in range(len(cloud)):
            x = cloud[j,0] - camera[0]
            y = cloud[j,1] - camera[1]
            z = cloud[j,2] - camera[2]
            along = x*dx + y*dy + z*dz
            if .02 < along < length-margin and x*x + y*y + z*z - along*along < radius*radius:
                visible[i] = False
                break
    return visible


def contact_quality(pose, points, normals, scene, target, intrinsic):
    camera = np.ascontiguousarray(pose[:3,3])
    inside = project(points, pose, intrinsic)[2]
    inside &= visible_segments(camera, points, scene, .01, .02)
    inside &= visible_segments(camera, points, target, .003, .004)
    return alignment(camera, points, normals) * inside


def observed_view_matches(views, camera_frames, translation_m=.005, angle_rad=np.deg2rad(1.)):
    """Match near-identical acquired camera poses in a static search scene.

    The raw old depth is already reprojected for today's contact hypotheses by
    observed_quality. Returning to the same measured pose must not regain
    fictitious contact utility merely because the coarse ray model disagrees
    with that depth. This is evidence reuse, not a camera reachability veto.
    """
    past=np.asarray(camera_frames)
    if not len(past):return [[] for _ in views]
    matches=[]
    for view in views:
        nearby=np.flatnonzero(np.linalg.norm(past[:,:3,3]-view[:3,3],axis=1)<=translation_m)
        if len(nearby):
            traces=np.einsum('nij,ij->n',past[nearby,:3,:3],view[:3,:3])
            nearby=nearby[np.arccos(np.clip((traces-1.)/2.,-1.,1.))<=angle_rad]
        matches.append(nearby.tolist())
    return matches


def focused_utilities(tracks, views, scene, target, camera_frames, depth_frames, intrinsic,
                      reuse_view_evidence=False):
    points = np.concatenate([r['evidence']['points'] for r in tracks])
    normals = np.concatenate([np.stack([-r['pose'][:3, 0], r['pose'][:3, 0]]) for r in tracks])
    weights = np.maximum([r['priority'] for r in tracks], 0.) ** 2
    weights = weights / max(weights.sum(), 1e-12)
    # Observed part cloud has 2 mm cells and the depth image is quantized to
    # 1 mm. This is online evidence resolution, independent of offline audit.
    prior = observed_quality(points, normals, camera_frames, depth_frames, intrinsic, tolerance=.004)
    qualities = np.array([contact_quality(v, points, normals, scene, target, intrinsic) for v in views])
    gains = np.array([deficit_gain(q, prior, weights) for q in qualities])
    raw_gains=gains.copy()
    matches=observed_view_matches(views,camera_frames) if reuse_view_evidence else [[] for _ in views]
    for i,seen in enumerate(matches):
        if seen:
            # All confirmed old-depth evidence is already included in prior,
            # including evidence for newly generated candidate contact points.
            # Preserve geometry/region scores and all execution checks.
            qualities[i]=np.minimum(qualities[i],prior)
            gains[i]=deficit_gain(qualities[i],prior,weights)
    meta = dict(track_ids=[r['id'] for r in tracks], points=points.tolist(), normals=normals.tolist(),
        grasp_weights=weights.tolist(), best_observed_quality=prior.tolist(),
        predicted_qualities=qualities.tolist(), contact_gains=gains.tolist(),
        depth_confirmation_tolerance_m=.004, weak_finger_weight=.75,
        fine_visibility_radius_m=.003, fine_visibility_endpoint_margin_m=.004)
    if reuse_view_evidence:
        meta['observed_view_reuse']=dict(raw_contact_gains=raw_gains.tolist(),
            matched_frames=[[j+1 for j in ids] for ids in matches],
            translation_m=.005,angle_deg=1.,static_search_scene_assumption=True,
            candidate_or_view_rejected=False)
    context = dict(points=points, normals=normals, weights=weights, prior=prior,
                   qualities=qualities, scene=scene, target=target, intrinsic=intrinsic)
    return gains, meta, context


def combine_focused(geometry, regional, contacts):
    from .task_contact_score import combine_information
    if np.sum(contacts) <= 1e-9:
        return combine_information(geometry, regional, .8)
    # Same 20/40/40 outer weights as baseline: only the information estimate changes.
    task = .5 * np.asarray(regional) / max(np.sum(regional), 1e-12)
    task += .5 * np.asarray(contacts) / np.sum(contacts)
    return combine_information(geometry, task, .8)
