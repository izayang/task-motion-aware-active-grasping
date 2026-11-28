"""Choose what to verify during the existing single retry after failed planning."""
from itertools import product

import numpy as np
from scipy.spatial import cKDTree

from .corridor_observation import seen_free
from .graspgen_geometry import author_postprocessed_pose
from .observed_obstacles import obstacle_map


def choose_recovery(controller):
    policy = controller.policy
    attempts = controller.validation_trace[-1]['candidates']
    log = controller.feedback_trace[-1]
    if not attempts:
        log['recovery_decision'] = 'no_attempt_evidence'
        return
    # A measured conflict belongs to the attempted configuration or route.
    # Check another already stable grasp first when that alternative exists.
    blocked = {'known_geometry_blocked', 'pregrasp_obstacle_path_blocked',
               'retreat_obstacle_path_blocked', 'approach_obstacle_path_blocked'}
    tried = {item['track_id'] for item in attempts}
    alternatives = [c for c in controller.eligible_candidates() if c['track_id'] not in tried]
    if all(item['result'] in blocked for item in attempts):
        if alternatives:
            controller.stop_reason = 'quality_history_stable'
            log['recovery_decision'] = 'validate_alternative_now'
        else:
            log['recovery_decision'] = 'seek_alternative_grasp'
        return

    # Sample the two finger approach lanes behind the selected contact frame.
    # Keep only points unsupported by free-ray or measured obstacle evidence.
    # They guide where to look, never veto a motion.
    item = next(item for item in attempts if item['result'] not in blocked)
    pose = author_postprocessed_pose(np.asarray(item['pose']))
    local = np.array(list(product((-.01, 0., .01), (-.035, .035),
                                  np.linspace(-.085, -.025, 7))))
    samples = local @ pose[:3, :3].T + pose[:3, 3]
    intr = {k: getattr(policy.intrinsic, k) for k in ('fx','fy','cx','cy','width','height')}
    free = seen_free(samples, policy.camera_frames, policy.depth_frames, intr,
                     far_clip=policy.depth_far_clip_free)
    obstacles = obstacle_map(controller).surfaces(policy)
    occupied = cKDTree(obstacles).query(samples)[0] <= .0075 if len(obstacles) else np.zeros(len(samples),bool)
    unknown = samples[~free & ~occupied & (samples[:, 2] > policy.support_height)]
    controller.unknown_points = unknown
    log.update(recovery_decision='observe_approach' if len(unknown) else 'seek_alternative_grasp',
               reference_track=item['track_id'], unknown_samples=len(unknown),
               free_samples=int(free.sum()), observed_obstacle_samples=int(occupied.sum()))
