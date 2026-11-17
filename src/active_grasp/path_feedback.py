"""Optional path-information extension; endpoint mode is the accepted baseline."""
import time
import numpy as np
from robot_helpers.spatial import Transform

from .motion_feedback import MotionCostFeedbackController
from .task_contact_score import combine_information
from .task_motion_score import visible_rear_indices
from .path_information import (sample_path_points, union_count, best_contact_gain,
                               contact_quality, corridor_visibility, bounded_rear_indices)


class PathInformationFeedbackController(MotionCostFeedbackController):
    information_mode = 'endpoint'
    path_samples = 3

    def information_for_paths(self, views, paths, gains, geometry, field):
        if self.information_mode == 'endpoint':
            return gains, dict(mode='endpoint', additional_scoring_s=0.)
        if self.information_mode != 'path':
            raise ValueError(self.information_mode)
        start = time.monotonic()
        p = self.policy
        intr = {k:getattr(p.intrinsic, k) for k in ('fx', 'fy', 'cx', 'cy', 'width', 'height')}
        cloud = np.asarray(p.world_tsdf.get_scene_cloud().voxel_down_sample(.01).points)+p.world_origin
        corridor_cloud = np.asarray(p.world_tsdf.get_scene_cloud().voxel_down_sample(.015).points)+p.world_origin
        unknown = self.unknown_points if self.recovery else np.empty((0, 3))
        if len(unknown) > 192:
            unknown = unknown[np.linspace(0, len(unknown)-1, 192).astype(int)]
        meta = field['task_fields'][p.task]
        points = np.asarray(meta.get('points', []), float).reshape(-1, 3)
        normals = np.asarray(meta.get('normals', []), float).reshape(-1, 3)
        prior = np.asarray(meta.get('best_observed_quality', []), float)
        weights = np.asarray(meta.get('weights', []), float)
        grid = -1+2*p.tsdf.get_grid()
        path_geometry = np.asarray(geometry, float).copy()
        contacts = np.asarray(field['contact_gains'][p.task], float).copy()
        corridors = np.zeros(len(views))
        endpoint_corridors = np.zeros(len(views))
        details = []
        for i, (view, path) in enumerate(zip(views, paths)):
            endpoint = view.as_matrix()
            endpoint_mask = corridor_visibility(endpoint, unknown, corridor_cloud, intr)
            endpoint_corridors[i] = endpoint_mask.sum()
            corridors[i] = endpoint_corridors[i]
            samples = sample_path_points(path, self.path_samples)
            if not samples:
                details.append(dict(eligible=False, samples=[]))
                continue
            # Endpoint information is exactly the baseline proxy. Extra samples
            # use true FK of the planned joint path, with the base transform.
            geometry_sets = [visible_rear_indices(p, view, p.downsample)]
            qualities = [contact_quality(endpoint, points, normals, cloud, intr)]
            masks = [endpoint_mask]
            sample_log = []
            for sample in samples:
                transforms = p.self_mask.transforms(sample['q'])
                pose = np.linalg.inv(transforms[p.base_frame]) @ transforms[p.cam_frame]
                if sample is not path['points'][-1]:
                    geometry_sets.append(bounded_rear_indices(p, Transform.from_matrix(pose), grid))
                    qualities.append(contact_quality(pose, points, normals, cloud, intr))
                    masks.append(corridor_visibility(pose, unknown, corridor_cloud, intr))
                sample_log.append(dict(t=sample['t'], camera_pose=pose.tolist()))
            end_pose = np.asarray(sample_log[-1]['camera_pose'])
            end_error = float(np.linalg.norm(end_pose[:3, 3]-endpoint[:3, 3]))
            if end_error > .005:
                raise ValueError(f'Camera FK/IK endpoint mismatch: {end_error:.4f} m')
            path_geometry[i] = union_count(geometry_sets)
            contacts[i] = best_contact_gain(qualities, prior, weights)
            corridors[i] = np.logical_or.reduce(masks).sum() if len(unknown) else 0.
            details.append(dict(eligible=True, samples=sample_log, endpoint_fk_error_m=end_error))
        base = combine_information(path_geometry, contacts, p.task_weight) if p.weighted else path_geometry
        combined = base.copy()
        if corridors.sum() > 0:
            combined = .5*base/max(base.sum(), 1e-12)+.5*corridors/corridors.sum()
        # Counterfactual on the SAME map and SAME planned paths: attribution of
        # changed choice does not depend on a separate stochastic execution.
        _, endpoint_choice, _ = self.rank_planned_views(gains, paths)
        _, path_choice, _ = self.rank_planned_views(combined, paths)
        return combined, dict(mode='path', samples_per_path=self.path_samples,
            geometry_union_gains=path_geometry.tolist(), contact_union_gains=contacts.tolist(),
            corridor_union_gains=corridors.tolist(), endpoint_corridor_gains=endpoint_corridors.tolist(),
            endpoint_information=np.asarray(gains).tolist(), path_information=combined.tolist(),
            endpoint_choice=endpoint_choice, path_choice=path_choice,
            choice_changed=endpoint_choice != path_choice, paths=details,
            additional_scoring_s=time.monotonic()-start)
