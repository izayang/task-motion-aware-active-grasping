"""Value-of-information ranking using measured depth, visible parts, and robot FK."""
import time

import numpy as np

from .corridor_observation import camera_intrinsics, corridor_view_gains
from .focused_contact import contact_quality, deficit_gain, combine_focused, visible_segments
from .graspgen_geometry import author_postprocessed_pose, pose_key, to_vgn_pose
from .observed_obstacles import obstacle_map
from .planned_camera import joint_motion_time_proxy
from .task_contact_score import predicted_visibility, project


def unblocked_tracks(controller):
    p = controller.policy
    tracks = []
    for row in p.memory.records:
        if not row['evidence']['compatible'] or row['id'] in controller.voi_blocked_tracks:
            continue
        if controller.blocked_until:
            raw = to_vgn_pose(row['pose'])
            voxel = np.rint(p.T_task_base.apply(raw[:3,3]) / p.tsdf.voxel_size).astype(int)
            if controller.blocked_until.get(pose_key(voxel, raw[:3,:3]), 0) > len(p.views):
                continue
        tracks.append(row)
    return tracks


def norm_max(values):
    values = np.asarray(values, dtype=float)
    return values / max(values.max(), 1e-12)


def shadow_weights(camera, centers, obstacles):
    weights = np.ones(len(centers))
    relative = obstacles - camera
    squared = np.sum(relative**2, axis=1)
    for i, ray in enumerate(centers - camera):
        length = np.linalg.norm(ray)
        if length == 0:
            continue
        along = relative @ (ray / length)
        if np.any((along >= 0) & (squared < length**2) & (squared - along**2 <= .025**2)):
            weights[i] = 3.
    return weights


def azimuth_novelty(positions, past, anchor):
    if not len(past):
        return np.ones(len(positions))
    def azimuth(x):
        delta = x - anchor
        return np.arctan2(delta[:,1], delta[:,0])
    differences = azimuth(positions)[:,None] - azimuth(np.asarray(past)[:,:3,3])
    return ((1. - np.cos(differences)) / 2.).min(axis=1)


def visited_view_penalty(controller, views):
    commanded = [d['poses'][d['chosen']] for d in controller.path_decisions
                 if d.get('chosen') is not None]
    matrices = np.asarray([view.as_matrix() for view in views])

    def matches(history, distance, degrees):
        if not len(history):
            return np.zeros(len(views), dtype=bool)
        past = np.asarray(history)
        offsets = matrices[:, None, :3, 3] - past[None, :, :3, 3]
        # Frobenius inner product equals trace(R_past.T @ R_view).
        trace = np.einsum('vij,hij->vh', matrices[:, :3, :3], past[:, :3, :3])
        angles = np.arccos(np.clip((trace - 1) / 2, -1, 1))
        return ((np.linalg.norm(offsets, axis=2) <= distance) &
                (angles <= np.deg2rad(degrees))).any(axis=1)

    return np.where(matches(commanded, .075, 22), 2.,
                    .6 * matches(controller.policy.camera_frames, .045, 15))


def escape_gain(positions, anchor, approaches, obstacles, target_probes):
    target_probes = np.ascontiguousarray(target_probes)
    obstacles = np.ascontiguousarray(obstacles)
    axes = np.asarray(approaches).reshape(-1,3)[:,:2]
    lengths = np.linalg.norm(axes, axis=1)
    axes = axes[lengths > 1e-8] / lengths[lengths > 1e-8, None]
    gains = []
    for pos in positions:
        look = (anchor - pos)[:2]
        look /= max(np.linalg.norm(look), 1e-8)
        angle = (1.-np.clip(axes @ look, -1., 1.)).min()/2 if len(axes) else 1.
        clear = float(visible_segments(np.ascontiguousarray(pos), target_probes, obstacles, .022, .015).mean())
        gains.append(angle * (.3 + .7 * clear))
    return gains


def verify_gain(views, raw_pose, contacts, obstacles, intr):
    pose = author_postprocessed_pose(raw_pose)
    axis = pose[:3,2]
    corridor = pose[:3,3] + np.linspace(-.03, -.07, 6)[:,None] * axis
    probes = np.vstack([contacts, corridor])
    gains = []
    for view in views:
        visible = project(probes, view.as_matrix(), intr)[2]
        visible &= predicted_visibility(view.translation, probes, obstacles, radius=.012)
        direction = pose[:3,3] - view.translation
        alignment = max(0., axis @ direction / max(np.linalg.norm(direction), 1e-9))
        gains.append((.5*visible[:2].mean()+.5*visible[2:].mean()) * (.5+.5*alignment))
    return gains


def trajectory_gain(p, q, targets, shortlist, geometry, field):
    context = p.focused_context
    contacts = np.array(field['contact_gains'])
    for i in shortlist:
        transforms = p.self_mask.transforms(.5 * (q + targets[i]))
        mid = np.linalg.solve(transforms[p.base_frame], transforms[p.cam_frame])
        quality = contact_quality(mid, context['points'], context['normals'], context['scene'],
                                  context['target'], context['intrinsic'])
        union = np.maximum(quality, context['qualities'][i])
        contacts[i] = deficit_gain(union, context['prior'], context['weights'])
    return combine_focused(geometry, field['region_gains'], contacts)


def voi_view_order(controller, views, q):
    start = time.perf_counter()
    p = controller.policy
    positions = np.array([v.translation for v in views])
    targets = np.array([p.last_view_iks[v.as_matrix().tobytes()] for v in views])
    times = np.array([joint_motion_time_proxy(q, target) for target in targets])
    motion = norm_max(times)
    allowed = p.part_map.allowed_points(p.region_task)
    tracks = unblocked_tracks(controller)
    obstacles = obstacle_map(controller).surfaces(p)
    recovering = controller.voi_recovery_cycles > 0 and not controller.eligible_candidates()
    # A failed grasp provides directional evidence even when it was the last track.
    discovery = not recovering and (len(allowed) < 12 or not tracks)
    shadow = None
    if discovery and len(obstacles) and len(p.camera_frames):
        shadow = lambda points: shadow_weights(p.camera_frames[0][:3,3], points, obstacles)
    geometry, task, field = p.gains(views, tracks=tracks, shadow_weights=shadow)
    details = dict(unblocked_tracks=[r['id'] for r in tracks], joint_time_s=times.tolist())
    penalty = visited_view_penalty(controller, views)
    if np.all(penalty >= 2.):
        penalty *= .6
    details['visited_penalty'] = penalty.tolist()
    if discovery:
        regime = 'A'
        novelty = azimuth_novelty(positions, p.camera_frames, p.bbox.center)
        weights = field.get('shadow_gains', geometry)
        scores = .80*norm_max(weights) + .20*norm_max(novelty) - .08*motion
        details.update(shadow_gain=list(weights), azimuth_novelty=novelty.tolist())
    elif recovering:
        regime = 'B'
        anchor = allowed.mean(axis=0) if len(allowed) >= 6 else p.bbox.center
        probes = allowed[::max(1, len(allowed)//16)][:16] if len(allowed) else p.bbox.center[None]
        escape = escape_gain(positions, anchor, controller.voi_blocked_approaches, obstacles, probes)
        corridor = corridor_view_gains(p, views, controller.unknown_points)
        scores = .40*norm_max(task) + .40*norm_max(escape) + .20*norm_max(corridor) - .12*motion
        details.update(escape_gain=escape, corridor_gain=corridor.tolist())
    else:
        records = {r['id']:r for r in tracks}
        best = max((c for c in p.candidates if c['track_id'] in records and c['priority'] >= .80
                    and not c.get('known_endpoint_blocked', False)),
                   key=lambda c:c['priority'], default=None)
        if best is not None:
            regime = 'C1'
            intr = camera_intrinsics(p)
            verify = verify_gain(views, best['grasp'].pose.as_matrix(),
                                 records[best['track_id']]['evidence']['points'], obstacles, intr)
            scores = .55*norm_max(verify) + .20*norm_max(task) - .55*motion
            details.update(track_id=best['track_id'], verify_gain=verify)
        else:
            regime = 'C2'
            novelty = azimuth_novelty(positions, p.camera_frames, p.bbox.center)
            stagnant = bool(controller.path_decisions) and not any(
                c['track_id'] in records for c in p.candidates)
            task_weight, novelty_weight, motion_weight = (.55, .45, .10) if stagnant else (.85, .15, .20)
            offset = novelty_weight * norm_max(novelty) - motion_weight * motion
            scores = task_weight * norm_max(task) + offset
            details.update(stagnant=stagnant, azimuth_novelty=novelty.tolist())
            if p.focused_context is not None:
                shortlist = np.argsort(-(scores - penalty), kind='stable')[:6]
                task = trajectory_gain(p, np.asarray(q), targets, shortlist, geometry, field)
                scores = task_weight * norm_max(task) + offset
                details.update(midpoint_views=shortlist.tolist(), trajectory_gain=task.tolist())
    scores -= penalty
    order = np.argsort(-scores, kind='stable').tolist()
    return order, dict(method='voi_g4', regime=regime, scores=scores.tolist(),
                       order_wall_s=time.perf_counter()-start, **details)
