"""Observed-part scale and candidate-specific missing-contact information.

All inputs are accumulated visible points, candidate contacts and past depth.
No unseen labels or simulator geometry. Viewing utility is a proxy, not entropy.
"""
import numpy as np
from .task_contact_score import observed_quality, alignment, project, predicted_visibility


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


def contact_quality(pose, points, normals, scene, target, intrinsic):
    _, _, inside = project(points, pose, intrinsic)
    # Coarse observed scene for distant occluders; fine observed target for
    # small parts. Neither query certifies unknown space as free.
    visible = inside & predicted_visibility(pose[:3, 3], points, scene)
    visible &= predicted_visibility(pose[:3, 3], points, target, radius=.003, endpoint_margin=.004)
    return alignment(pose[:3, 3], points, normals) * visible


def focused_utilities(tracks, views, scene, target, camera_frames, depth_frames, intrinsic):
    points = np.concatenate([r['evidence']['points'] for r in tracks])
    normals = np.concatenate([np.stack([-r['pose'][:3, 0], r['pose'][:3, 0]]) for r in tracks])
    weights = np.maximum([r['priority'] for r in tracks], 0.) ** 2
    weights = weights / max(weights.sum(), 1e-12)
    # Observed part cloud has 2 mm cells and the depth image is quantized to
    # 1 mm. This is online evidence resolution, independent of offline audit.
    prior = observed_quality(points, normals, camera_frames, depth_frames, intrinsic, tolerance=.004)
    qualities = np.array([contact_quality(v, points, normals, scene, target, intrinsic) for v in views])
    gains = np.array([deficit_gain(q, prior, weights) for q in qualities])
    meta = dict(track_ids=[r['id'] for r in tracks], points=points.tolist(), normals=normals.tolist(),
        grasp_weights=weights.tolist(), best_observed_quality=prior.tolist(),
        predicted_qualities=qualities.tolist(), contact_gains=gains.tolist(),
        depth_confirmation_tolerance_m=.004, weak_finger_weight=.75,
        fine_visibility_radius_m=.003, fine_visibility_endpoint_margin_m=.004)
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
