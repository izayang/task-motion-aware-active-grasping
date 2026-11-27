"""Whole-arm observation safety from measured surfaces, with bounded rechecks.

Keep sparse obstacle edges discarded by the original TSDF clustering. Camera
motions permit no object contact; grasp execution keeps its separate policy.
This is observed-space checking, not a guarantee about unobserved geometry.
"""
import time

import numpy as np
import open3d as o3d
import trimesh

from .observed_motion_selection import ObservedMotionCost, occupied_counts


def surface_hulls(points, padding=.006):
    """Retain every measured voxel, including isolated and planar surfaces."""
    if not len(points):
        return []
    cloud = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(points))
    labels = np.asarray(cloud.cluster_dbscan(eps=.0225, min_points=1))
    offsets = np.array([[x, y, z] for x in (-padding, padding)
                        for y in (-padding, padding) for z in (-padding, padding)])
    return [(f'camera_surface_{label}', trimesh.convex.convex_hull(
        (points[labels == label, None, :]+offsets).reshape(-1, 3)))
        for label in sorted(set(labels))]


class CameraSafety:
    padding = .006

    def __init__(self, model=None):
        self.model = model if model is not None else ObservedMotionCost()
        self.frames = None
        self.processed = 0
        self.points = np.empty((0, 3))
        self.trajectory = None
        self.path_index = 0

    def surfaces(self, policy):
        if self.frames is not policy.depth_frames:
            self.frames = policy.depth_frames
            self.processed = 0
            self.points = np.empty((0, 3))
        if self.processed == len(self.frames):
            return self.points
        chunks = [self.points]
        height = getattr(policy, 'support_height', None)
        if height is None:
            height = policy.bbox.min[2]
        for i in range(self.processed, len(self.frames)):
            depth, pose = self.frames[i], policy.camera_frames[i]
            points = (policy.rays*depth[..., None]).reshape(-1, 3) @ pose[:3, :3].T+pose[:3, 3]
            valid = (np.isfinite(depth.ravel()) & (depth.ravel() > .02) & (depth.ravel() < .999)
                     & (points[:, 2] > height+.005))
            points = points[valid]
            if len(points):
                points = points[~policy.self_mask.mask(points, policy.joint_frames[i])]
            chunks.append(points)
        points = np.concatenate(chunks)
        if len(points):
            cloud = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(points))
            points = np.asarray(cloud.voxel_down_sample(.0075).points).copy()
        self.points, self.processed = points, len(self.frames)
        return points

    def world_objects(self, controller):
        from robot_helpers.ros.moveit import create_collision_object_from_mesh
        from robot_helpers.spatial import Transform
        started = time.monotonic()
        points = self.surfaces(controller.policy)
        meshes = surface_hulls(points, self.padding)
        objects = [create_collision_object_from_mesh(name, controller.base_frame, Transform.identity(), mesh)
                   for name, mesh in meshes]
        return objects, dict(points=len(points), meshes=len(meshes), sparse_surfaces_retained=True,
            target_included=True, padding_m=self.padding, unobserved_space_globally_blocked=False,
            world_tsdf_crop_applied=False, wall_s=time.monotonic()-started)

    def check(self, points, joints, padding=None, soft_contact_links=()):
        """Sample the full arm and open hand against retained surface evidence.

        MoveIt also checks these meshes during planning. This independent check
        catches map-filter omissions and is reused on newly observed surfaces.
        """
        started = time.monotonic()
        padding = self.padding if padding is None else float(padding)
        qs = np.asarray(joints)
        length = np.r_[0., np.cumsum(np.linalg.norm(np.diff(qs, axis=0), axis=1))]
        count = max(2, int(np.ceil(length[-1]/.035))+1)
        states = qs[:1] if length[-1] < 1e-9 else np.stack([
            np.interp(np.linspace(0., length[-1], count), length, qs[:, i]) for i in range(qs.shape[1])], axis=1)
        model = self.model
        equations = model.equations.copy()
        equations[:, 3] -= padding
        bounds = model.bounds.copy()
        bounds[:, 0] -= padding
        bounds[:, 1] += padding
        soft_contact_links = set(soft_contact_links)
        soft_mask = np.array([n in soft_contact_links for n in model.names])
        hit = {}; soft_max = np.zeros(len(model.names), dtype=int)
        soft_total = 0.; contact_states = 0
        for k, q in enumerate(states):
            tf = model.robot.transforms(q)
            matrices = np.asarray([tf[n] @ offset for n, offset, *_ in model.robot.hulls])
            counts = occupied_counts(np.asarray(points, dtype=np.float64), matrices,
                                     equations, model.offsets, bounds)
            soft = np.where(soft_mask, counts, 0)
            soft_max = np.maximum(soft_max, soft)
            soft_total += float(soft.sum()); contact_states += bool(soft.any())
            hard = np.where(soft_mask, 0, counts)
            if hard.any():
                hit = {name: int(n) for name, n in zip(model.names, hard) if n}
                break
        # Same 7.5 mm surface sampling throughout. Magnitude and persistence
        # rank transit alternatives; they do not estimate forces or success.
        exposure = .5*float(soft_max.sum())+.5*soft_total/(k+1)
        return dict(blocked=bool(hit), link_points=hit, checked_states=k+1,
                    total_states=len(states), padding_m=padding,
                    soft_contact_points={n:int(v) for n,v in zip(model.names,soft_max) if v},
                    soft_contact_states=contact_states,
                    soft_contact_cost=float(1.-np.exp(-exposure/8.)),
                    wall_s=time.monotonic()-started, continuous_certificate=False)

    def remaining(self, controller, trajectory):
        if self.trajectory is not trajectory:
            self.trajectory, self.path_index = trajectory, 0
        q, _ = controller.arm.get_state()
        records = trajectory.joint_trajectory.points
        states = np.asarray([p.positions for p in records])
        times = np.asarray([p.time_from_start.to_sec() for p in records])
        nearest = self.path_index+int(np.argmin(np.linalg.norm(states[self.path_index:]-q, axis=1)))
        self.path_index = nearest
        # Check two seconds ahead, repeatedly, instead of rechecking the whole
        # already traversed route after every exposure.
        end = min(len(states), max(nearest+2, int(np.searchsorted(times, times[nearest]+2., side='right'))))
        joints = np.vstack([q, states[nearest+1:end]])
        check = self.check(self.surfaces(controller.policy), joints)
        check.update(frame=len(controller.policy.views), nearest_path_index=nearest, lookahead_s=2.)
        return check
