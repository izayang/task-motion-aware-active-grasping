"""Recover a missed approach endpoint using observed bilateral contact evidence.

Only invoked after the original approach/endpoint check fails. The nominal
pose tolerance is unchanged. This module checks the *actual* hand placement,
using past visible labels and one current RGB-D exposure; no simulator geometry.
"""
import time

import numpy as np
from scipy.spatial.transform import Rotation

from .fast_contact import fast_contact_evidence, fast_finger_veto
from .part_task import ObservedPartMap


def hand_pose_from_endpoint(endpoint, grasp_to_ee):
    """Inverse of the GraspGen -> author postprocess -> link8 adapter.

    The postprocessed grasp is 65 mm forward of the hand, with closing-Y
    rather than GraspGen's closing-X. Finger-exchange symmetry is preserved.
    """
    post = np.asarray(endpoint) @ np.linalg.inv(grasp_to_ee)
    hand = post.copy()
    hand[:3, 3] -= .065 * post[:3, 2]
    hand[:3, :3] = post[:3, :3] @ Rotation.from_euler('z', 90, degrees=True).as_matrix()
    return hand


def retain_not_disproven(points, depth, camera_to_base, intrinsic, tolerance=.008):
    """Remove remembered surfaces contradicted by current visible free space.

    Surfaces behind an occluder or outside the image remain remembered.
    Missing/invalid depth is never treated as free space.
    """
    pose = np.asarray(camera_to_base)
    local = (points-pose[:3, 3]) @ pose[:3, :3]
    z = local[:, 2]
    valid = np.isfinite(local).all(axis=1) & (z > .02)
    ids = np.flatnonzero(valid)
    uv = np.rint(np.c_[local[ids, 0]/z[ids]*intrinsic.fx+intrinsic.cx,
                        local[ids, 1]/z[ids]*intrinsic.fy+intrinsic.cy]).astype(int)
    inside = (uv[:, 0] >= 0) & (uv[:, 0] < depth.shape[1]) & (uv[:, 1] >= 0) & (uv[:, 1] < depth.shape[0])
    ids, uv = ids[inside], uv[inside]
    measured = depth[uv[:, 1], uv[:, 0]]
    free = np.isfinite(measured) & (measured > .02) & (measured < .999) & (measured > z[ids]+tolerance)
    keep = np.ones(len(points), dtype=bool)
    keep[ids[free]] = False
    return keep


def capture_evidence(points, labels, hand, allowed, finger_geometry=None):
    """Use the same bilateral region rule as candidate selection."""
    evidence = fast_contact_evidence(points, labels, np.asarray(hand)[None], allowed)
    if finger_geometry is not None:
        fast_finger_veto(finger_geometry, points, labels, np.asarray(hand)[None], evidence, allowed)
    e = evidence[0]
    return dict(compatible=bool(e['compatible']), width_m=float(e['width']),
                labels=e['labels'], contacts=np.asarray(e['points']).tolist(),
                known_forbidden_first_contact=bool(e.get('finger_mesh_forbidden', False)))


def recover_contact_at_actual_pose(controller, target):
    """One bounded check, then let the existing gripper/lift execute normally.

    No extra view motion, network inference, hidden target pose, or physics
    contact query. Return the actual EE pose only when it remains task-compatible.
    """
    from robot_helpers.ros.conversions import from_pose_msg
    start = time.monotonic()
    event = dict(method='actual_pose_bilateral_contact', accepted=False,
                 source='observed_part_memory_and_current_rgbd', max_position_error_m=.03,
                 max_rotation_error_deg=15., extra_view_motions=0, network_calls=0)
    controller.executor_log.setdefault('contact_recovery', []).append(event)
    try:
        p = controller.policy
        if not hasattr(p, 'part_map') or not hasattr(controller, 'sensor_bundle'):
            event['reason'] = 'no_part_observation_interface'
            return None
        actual = from_pose_msg(controller.moveit.move_group.get_current_pose().pose)
        position = float(np.linalg.norm(actual.translation-target.translation))
        angle = float(np.rad2deg((actual.rotation*target.rotation.inv()).magnitude()))
        event.update(position_error_m=position, rotation_error_deg=angle,
                     actual_ee_pose=actual.as_matrix().tolist())
        if position > .03 or angle > 15.:
            event['reason'] = 'outside_local_capture_region'
            return None
        # Wait at most 150 ms for an exposure after the approach has stopped.
        stamp = controller.sensor_bundle[0].header.stamp if controller.sensor_bundle else None
        deadline = start+.15
        while stamp is not None and controller.sensor_bundle[0].header.stamp == stamp and time.monotonic() < deadline:
            time.sleep(.005)
        img, camera, _ = controller.get_state()
        fresh = ObservedPartMap()
        fresh.integrate(img, p.pending_labels.copy(), camera.as_matrix(), p.intrinsic)
        memory = p.part_map
        keep = retain_not_disproven(memory.points, img, camera.as_matrix(), p.intrinsic)
        points = np.r_[memory.points[keep], fresh.points]
        labels = np.r_[memory.labels[keep], fresh.labels]
        hand = hand_pose_from_endpoint(actual.as_matrix(), controller.T_grasp_ee.as_matrix())
        approach = float(np.rad2deg(np.arccos(np.clip(-hand[2, 2], -1., 1.))))
        evidence = capture_evidence(points, labels, hand, p.region_task.allowed_parts,
                                    getattr(p, 'finger_geometry', None))
        event.update(memory_points=len(memory.points), removed_free_space_points=int((~keep).sum()),
                     fresh_points=len(fresh.points), evidence=evidence, approach_deg=approach,
                     current_camera_pose=camera.as_matrix().tolist())
        if not p.compatible(approach) or not evidence['compatible']:
            event['reason'] = 'actual_pose_lacks_task_contact_evidence'
            return None
        event.update(accepted=True, reason='both_fingers_still_capture_allowed_region')
        return actual
    finally:
        event['wall_s'] = time.monotonic()-start
