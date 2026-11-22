"""One additional observed viewpoint after an unsuccessful full-action preflight."""
import time

import numpy as np

from .efficient_feedback import materially_new_pose
from .graspgen_geometry import to_vgn_pose

MIN_CAMERA_M = .08
MIN_VIEW_DEG = 15.


def view_separation(position, history, center):
    previous = np.asarray(history)
    vector = position - center
    rays = previous - center
    cosine = (rays @ vector) / np.maximum(np.linalg.norm(rays, axis=1) * np.linalg.norm(vector), 1e-12)
    angles = np.degrees(np.arccos(np.clip(cosine, -1., 1.)))
    distances = np.linalg.norm(previous - position, axis=1)
    return dict(nearest_camera_m=float(distances.min()), nearest_view_deg=float(angles.min()),
                from_start_m=float(distances[-1]), from_start_deg=float(angles[-1]),
                distinct=bool(distances.min() >= MIN_CAMERA_M and angles.min() >= MIN_VIEW_DEG))


def local_cells(points, pose):
    # The local volume covers the open hand and the 6 cm approach corridor.
    local = (points - pose[:3, 3]) @ pose[:3, :3]
    keep = np.all(np.abs(local[:, :2]) <= [.065, .115], axis=1) & (local[:, 2] >= -.16) & (local[:, 2] <= .06)
    return set(map(tuple, np.rint(points[keep] / .0075).astype(int)))


class ValidationRevisit:
    def __init__(self, controller):
        policy = controller.policy
        first = controller.validation_trace[-1]
        self.frame = len(policy.views)
        self.history = [v.translation.copy() for v in policy.views]
        self.next_id = policy.memory.next_id
        self.old_poses = [to_vgn_pose(r['pose']) for r in policy.memory.records]
        self.failed = []
        for c in first['candidates']:
            pose = np.array(c['pose'])
            self.failed.append((c['track_id'], pose, local_cells(controller.motion_check_cloud, pose)))
        self.log = dict(action='one_distinct_view', frame=self.frame, first_stop=first['stop_trigger'],
                        triggered_epoch_s=time.time(),
                        min_camera_m=MIN_CAMERA_M, min_view_deg=MIN_VIEW_DEG, first_new_track_id=self.next_id)
        controller.feedback_trace.append(self.log)

    def order(self, candidates, cloud):
        annotated = []
        for c in candidates:
            track = int(c['track_id'])
            pose = c['grasp'].pose.as_matrix()
            match = next((r for r in self.failed if r[0] == track), None)
            if match is None:
                match = next((r for r in self.failed if not materially_new_pose(pose,[r[1]])), None)
            new_id = track >= self.next_id
            info = dict(track_id=track, generated_after_view=new_id, prior_failed_track=None)
            if match is not None:
                previous, prior_pose, before = match
                after = local_cells(cloud, prior_pose)
                delta = len(before ^ after)
                fraction = delta / max(1,len(before | after))
                changed = delta >= 8 and fraction >= .10
                origin = 'prior_rejected' if track == previous else 'near_prior_rejected'
                info.update(prior_failed_track=previous, changed_cells=delta, changed_fraction=fraction,
                            local_surface_changed=changed)
                priority = 2 if changed else 3
            elif new_id and materially_new_pose(pose,self.old_poses):
                origin, priority = 'new_pose', 0
            else:
                origin, priority = ('new_track_near_prior_pose' if new_id else 'prior_untried'), 1
            info.update(origin=origin, dispatch_priority=priority, skipped=priority==3)
            annotated.append((priority,c,info))
        annotated.sort(key=lambda entry: entry[0])
        self.log['recheck_pool'] = [info for _,_,info in annotated]
        return [c for priority,c,_ in annotated if priority < 3]


def collect_endpoint_frames(controller, revisit):
    """Collect a fresh stability window at the reached endpoint under the original caps."""
    import rospy
    policy = controller.policy
    count = policy.memory.window
    start = len(policy.views)
    before_stamp = controller.last_depth_stamp
    anchor = policy.views[-1].translation.copy()
    started = time.monotonic()
    stamps, positions = [], []
    controller.phase_callback('observation')
    while len(stamps) < count and not rospy.is_shutdown():
        if len(policy.views) >= policy.max_views:
            controller.stop_reason = 'maximum_observations'
            break
        if time.monotonic()-controller.search_start >= controller.search_wall_limit:
            controller.stop_reason = 'search_wall_limit'
            break
        controller.stop_reason = None
        controller.observe('revisit_dwell')
        if len(policy.views) > start+len(stamps):
            stamps.append(controller.last_depth_stamp)
            positions.append(float(np.linalg.norm(policy.views[-1].translation-anchor)))
        else:
            time.sleep(.02)
        if controller.stop_reason in ('maximum_observations','search_wall_limit'):
            break
    revisit.log.update(endpoint_frames=len(stamps), endpoint_goal=count, endpoint_stamps_ns=stamps,
                       arrival_stamp_ns=before_stamp, endpoint_wall_s=time.monotonic()-started,
                       endpoint_max_drift_m=max(positions,default=0.))
    return len(stamps)==count and controller.stop_reason not in ('maximum_observations','search_wall_limit')
