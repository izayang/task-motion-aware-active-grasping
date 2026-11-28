"""Grasp-transit geometry made only from accumulated, labelled RGB-D frames.

Positive part labels belong to the target; zero labels are the environment.
The finite table has its existing separate prior/check. This map retains the
observed occluders without importing simulator geometry or unseen occupancy.
"""
import time
from contextlib import contextmanager

import numpy as np
import open3d as o3d

from .camera_safety import surface_hulls


class ObservedObstacles:
    padding = .001  # Numerical thickness for planar observations, not a 6 mm safety envelope.
    contact_tolerance = .005  # Existing deep-interference scale; shallow contact is permitted.

    def __init__(self):
        self.frames = None
        self.processed = 0
        self.points = np.empty((0, 3))
        self.objects = None

    def surfaces(self, policy):
        if self.frames is not policy.depth_frames:
            self.frames = policy.depth_frames
            self.processed = 0
            self.points = np.empty((0, 3))
            self.objects = None
        if self.processed == len(self.frames):
            return self.points
        if len(policy.part_frames) != len(self.frames):
            raise ValueError('Obstacle map requires synchronized depth and target labels')
        chunks = [self.points]
        height = getattr(policy, 'support_height', None)
        if height is None:
            height = policy.bbox.min[2]
        for i in range(self.processed, len(self.frames)):
            depth, pose = self.frames[i], policy.camera_frames[i]
            labels = policy.part_frames[i]
            if labels.shape != depth.shape:
                raise ValueError('Depth/target label shape mismatch')
            points = (policy.rays * depth[..., None]).reshape(-1, 3) @ pose[:3, :3].T + pose[:3, 3]
            valid = ((labels.ravel() == 0) & np.isfinite(depth.ravel())
                     & (depth.ravel() > .02) & (depth.ravel() < .999)
                     & (points[:, 2] > height + .005))
            points = points[valid]
            if len(points):
                points = points[~policy.self_mask.mask(points, policy.joint_frames[i])]
            chunks.append(points)
        points = np.concatenate(chunks)
        if len(points):
            cloud = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(points))
            points = np.asarray(cloud.voxel_down_sample(.0075).points).copy()
        self.points, self.processed, self.objects = points, len(self.frames), None
        return points

    def world_objects(self, controller):
        from robot_helpers.ros.moveit import create_collision_object_from_mesh
        from robot_helpers.spatial import Transform
        started = time.monotonic()
        points = self.surfaces(controller.policy)
        cached = self.objects is not None
        if not cached:
            meshes = surface_hulls(points, self.padding)
            self.objects = [create_collision_object_from_mesh(
                name.replace('camera_surface_', 'transit_obstacle_'),
                controller.base_frame, Transform.identity(), mesh) for name, mesh in meshes]
        return self.objects, dict(points=len(points), meshes=len(self.objects),
            frame_count=self.processed, cached=cached, padding_m=self.padding,
            source='accumulated_observed_depth_with_visible_target_labels',
            target_included=False, hidden_geometry_used=False,
            unknown_space_globally_blocked=False, wall_s=time.monotonic()-started)


def obstacle_map(controller):
    if not hasattr(controller, '_transit_obstacles'):
        controller._transit_obstacles = ObservedObstacles()
    return controller._transit_obstacles


@contextmanager
def retreat_obstacle_scene(controller):
    """Restore observed obstacles for lifting, without forbidding hand contact.

    Target points are excluded by visible part labels. Hand contact stays soft,
    as in pregrasp transit; the arm still sees the obstacle world. Restore both
    the caller's world and ACM even after Cartesian failure or an exception.
    """
    from moveit_msgs.msg import CollisionObject, PlanningScene, PlanningSceneComponents
    from .checked_executor import allow_pairs
    old_world=controller.moveit.scene.get_objects()
    old_acm=controller.get_scene(PlanningSceneComponents(
        components=PlanningSceneComponents.ALLOWED_COLLISION_MATRIX)).scene.allowed_collision_matrix
    def replace(objects,acm):
        scene=PlanningScene(is_diff=True)
        scene.world.collision_objects=[CollisionObject(id=n,operation=CollisionObject.REMOVE)
            for n in controller.moveit.scene.get_known_object_names()]+list(objects)
        scene.allowed_collision_matrix=acm
        controller._apply(scene)
    try:
        objects,metadata=obstacle_map(controller).world_objects(controller)
        pairs=[(o.id,link) for o in objects for link in
               ('panda_hand','panda_leftfinger','panda_rightfinger')]
        replace(objects,allow_pairs(old_acm,pairs))
        yield metadata
    finally:
        replace(old_world.values(),old_acm)


def check_transit(controller, joints):
    """Keep arm-core checks, rank gripper contact as execution risk.

    This is a geometric approximation, not a force or jamming predictor. The
    unchanged simulator determines whether a tolerated contact impedes motion.
    """
    obstacles=obstacle_map(controller)
    check=controller.camera_safety().check(obstacles.surfaces(controller.policy),joints,
        padding=-obstacles.contact_tolerance,
        soft_contact_links=('panda_hand','panda_leftfinger','panda_rightfinger'))
    check['allowed_surface_contact_depth_m']=obstacles.contact_tolerance
    check['gripper_contact_policy']='soft_ranking_after_obstacle_aware_planning'
    return check


def check_final_approach(controller, trajectory):
    """Check all links against measured non-target surfaces along the approach."""
    points = obstacle_map(controller).surfaces(controller.policy)
    joints = [point.positions for point in trajectory.joint_trajectory.points]
    check=controller.camera_safety().check(points, joints, padding=0.)
    if check['blocked'] and getattr(controller,'strict_rejection_dir',None) is not None:
        from .strict_recording import store_rejection
        check['snapshot']=store_rejection(controller,trajectory,points,check)
    return check


def plan_observed_lift(controller, goal, start):
    """Use the SAME contact tolerance for lifting as for pregrasp transit.

    A mesh-only Cartesian failure may be a shallow contact or convex-hull
    approximation. A fallback is accepted only after the existing dense arm
    surface check. This does not grant a blanket exception to an arm link.
    """
    from moveit_msgs.msg import CollisionObject,PlanningScene
    from robot_helpers.ros.conversions import to_pose_msg
    group=controller.moveit.move_group;attempts=[]
    with retreat_obstacle_scene(controller) as mapping:
        for mode in ('observed_obstacle_lift','checked_contact_lift'):
            if mode=='checked_contact_lift':
                scene=PlanningScene(is_diff=True)
                scene.world.collision_objects=[CollisionObject(id=n,operation=CollisionObject.REMOVE)
                    for n in controller.moveit.scene.get_known_object_names()]
                controller._apply(scene)
            group.set_start_state(start)
            path,fraction=group.compute_cartesian_path([to_pose_msg(goal)],.01,avoid_collisions=True)
            entry=dict(mode=mode,fraction=float(fraction));attempts.append(entry)
            if fraction<1.-1e-6 or not path.joint_trajectory.points:continue
            check=check_lift(controller,[p.positions for p in path.joint_trajectory.points])
            entry['whole_arm_path_check']=check
            if check['blocked']:continue
            path=group.retime_trajectory(start,path,velocity_scaling_factor=.1,
                acceleration_scaling_factor=.1,algorithm='time_optimal_trajectory_generation')
            if path.joint_trajectory.points:
                return path,dict(result='ready',map=mapping,attempts=attempts)
    return None,dict(result='retreat_plan_incomplete',map=mapping,attempts=attempts)


def check_lift(controller,joints):
    """Permit leaving existing contact, never deepening it or adding a new one.

    Final approach intentionally permits contact. Rejecting every lift merely
    because its first state touches an obstacle would prevent an escape. Use
    the existing 5 mm surface tolerance and require a clear final arm state.
    """
    check=check_transit(controller,joints)
    if not check['blocked']:return check
    obstacles=obstacle_map(controller);points=obstacles.surfaces(controller.policy)
    model=controller.camera_safety().model;qs=np.asarray(joints)
    distance=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(qs,axis=0),axis=1))]
    count=max(2,int(np.ceil(distance[-1]/.035))+1)
    states=qs[:1] if distance[-1]<1e-9 else np.stack([
        np.interp(np.linspace(0,distance[-1],count),distance,qs[:,i]) for i in range(qs.shape[1])],axis=1)
    profiles=[];names=[]
    for q in states:
        transforms=model.robot.transforms(q);depths=[];names=[]
        for i,(name,offset,*_) in enumerate(model.robot.hulls):
            if name in ('panda_hand','panda_leftfinger','panda_rightfinger'):continue
            names.append(name);m=transforms[name]@offset
            local=(points-m[:3,3])@m[:3,:3]
            bounds=model.bounds[i];inside=((local>=bounds[0])&(local<=bounds[1])).all(axis=1)
            eq=model.equations[model.offsets[i]:model.offsets[i+1]]
            depth=0. if not inside.any() else max(0.,float(-np.max(local[inside]@eq[:,:3].T+eq[:,3],axis=1).min()))
            depths.append(max(0.,depth-obstacles.contact_tolerance))
        profiles.append(depths)
    values=np.asarray(profiles)
    escaping=bool(len(values)>1 and (values[-1]<=1e-6).all() and
                  (values<=values[0]+1e-6).all())
    check['contact_escape']=dict(accepted=escaping,links=names,excess_penetration_m=values.tolist(),
        tolerance_m=obstacles.contact_tolerance,requires_clear_final_arm=True,
        allows_new_or_deeper_arm_contact=False)
    if escaping:check['blocked']=False
    return check


def plan_transit(controller, goal, deadline):
    """Try an obstacle-aware detour, then a gripper-contact route if needed.

    Both attempts share the caller's wall-time budget. The fallback is never
    accepted without a dense whole-arm/open-hand check against observed points.
    Arm-core overlap rejects a route; gripper overlap is retained for ranking.
    No physical collision geometry or simulator contacts are disabled.
    """
    from moveit_msgs.msg import CollisionObject,PlanningScene
    group=controller.moveit.move_group
    attempts=[]
    for mode in ('observed_obstacle_detour','gripper_contact_fallback'):
        remaining=deadline-time.monotonic()
        if remaining<.06:break
        if mode=='gripper_contact_fallback':
            scene=PlanningScene(is_diff=True)
            scene.world.collision_objects=[CollisionObject(id=n,operation=CollisionObject.REMOVE)
                for n in controller.moveit.scene.get_known_object_names()]
            controller._apply(scene)
        group.set_planning_time(min(.20 if mode=='observed_obstacle_detour' else .25,
                                    max(.01,deadline-time.monotonic()-.03)))
        started=time.monotonic();success,path=controller.moveit.plan(goal,.2,.2)
        entry=dict(mode=mode,planning_wall_s=time.monotonic()-started,planner_success=bool(success))
        attempts.append(entry)
        if not success or not path.joint_trajectory.points:continue
        check=check_transit(controller,[p.positions for p in path.joint_trajectory.points])
        entry['whole_arm_path_check']=check
        if not check['blocked']:
            return path,dict(attempts=attempts,result='ready',
                soft_contact_cost=check.get('soft_contact_cost',0.),
                contact_free=not bool(check.get('soft_contact_points')))
    blocked=any(a.get('whole_arm_path_check',{}).get('blocked') for a in attempts)
    return None,dict(attempts=attempts,result='pregrasp_obstacle_path_blocked' if blocked else 'no_motion_plan_found')
