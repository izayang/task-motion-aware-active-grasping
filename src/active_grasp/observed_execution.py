"""Retain the fused-depth collision scene through grasp planning and execution."""
import copy
import time

import numpy as np
from moveit_msgs.msg import CollisionObject, PlanningScene, PlanningSceneComponents
from robot_helpers.ros.conversions import to_mesh_msg
from robot_helpers.ros.moveit import create_collision_object_from_mesh
from robot_helpers.spatial import Transform
from scipy.spatial import ConvexHull, HalfspaceIntersection, QhullError
from trimesh import Trimesh
from trimesh.voxel.ops import multibox

from .checked_executor import allow_pairs
from .observed_support import observed_support, support_mesh_with_padding

TERMINAL_APPROACH_M = .01
FINGERS = ('panda_leftfinger', 'panda_rightfinger')
PLANNING_SCENE_COMPONENTS = (
    PlanningSceneComponents.SCENE_SETTINGS | PlanningSceneComponents.ROBOT_STATE |
    PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS |
    PlanningSceneComponents.WORLD_OBJECT_GEOMETRY | PlanningSceneComponents.OCTOMAP |
    PlanningSceneComponents.TRANSFORMS | PlanningSceneComponents.ALLOWED_COLLISION_MATRIX |
    PlanningSceneComponents.LINK_PADDING_AND_SCALING
)


def mesh_vertices(obj):
    return np.asarray([(v.x, v.y, v.z) for mesh in obj.meshes for v in mesh.vertices]).reshape(-1, 3)


def use_measured_support(controller, map_log, world_cloud):
    """Use a fitted visible table patch when it covers the coarse local hull."""
    policy = controller.policy
    height = policy.known_table_prior['height_m']
    fit = map_log['expanded_map']['support_patch']
    padding = getattr(controller, 'execution_support_top_padding_m', .003)
    replacement = getattr(controller, 'execution_support_replacement', 'legacy_p95')
    geometry_id = 'support_extended'
    new_object = None
    if not fit['available'] or not fit['enabled']:
        mesh, fit = observed_support(world_cloud, height, top_padding=padding)
        geometry_id = 'support_observed_fit'
        if mesh is not None:
            new_object = create_collision_object_from_mesh(
                geometry_id, controller.base_frame, Transform.identity(), mesh)
    evidence = map_log['execution_support'] = dict(geometry_id=geometry_id, fit=fit,
        replacement_rule=replacement, replaced_local_hull=False)
    if not fit['available']:
        return
    plane = np.asarray(fit['plane_z_coefficients'])
    footprint = np.asarray(fit['footprint_xy'])
    pitch = policy.tsdf.voxel_size
    error = float(np.max(np.abs(footprint @ plane[:2] + plane[2]-height)))
    evidence.update(plane_max_prior_error_m=error, plane_max_prior_error_limit_m=pitch)
    if error > pitch:
        evidence['reason'] = 'observed_plane_disagrees_with_declared_table_height'
        return
    coarse = next((obj for obj in controller.observed_objects if obj.id == 'support'), None)
    diff = PlanningScene(is_diff=True)
    if coarse is not None:
        vertices = mesh_vertices(coarse)
        projected = np.c_[vertices[:, :2], vertices[:, :2] @ plane[:2] + plane[2]]
        signed_offset = vertices[:, 2]-projected[:, 2]
        offset = np.abs(signed_offset)
        hull = np.asarray(fit['hull_equations'])
        outside = float(np.max(projected @ hull[:, :3].T + hull[:, 3], initial=0.))
        evidence.update(coarse_vertex_count=len(vertices), coarse_footprint_overhang_m=outside,
                        coarse_footprint_overhang_limit_m=pitch)
        if len(offset):
            evidence.update(coarse_plane_offset_median_m=float(np.median(offset)),
                            coarse_plane_offset_p95_m=float(np.quantile(offset, .95)),
                            coarse_plane_offset_max_m=float(offset.max()),
                            coarse_plane_offset_p95_limit_m=2*pitch,
                            coarse_plane_offset_max_limit_m=3*pitch,
                            coarse_plane_signed_min_m=float(signed_offset.min()))
        if not len(offset):
            evidence['reason'] = 'empty_coarse_geometry'
        elif outside > pitch:
            evidence['reason'] = 'coarse_footprint_not_covered'
        elif replacement == 'covered_median':
            # An upward tail in the rough support hull is common near object
            # bases. Keep the prior/footprint guards and reject large lower
            # deviations, which could indicate a different support level.
            evidence.update(coarse_plane_offset_median_limit_m=pitch,
                            coarse_plane_signed_min_limit_m=-3*pitch)
            if evidence['coarse_plane_offset_median_m'] > pitch or signed_offset.min() < -3*pitch:
                evidence['reason'] = 'coarse_support_level_disagrees'
        elif evidence['coarse_plane_offset_p95_m'] > 2*pitch or offset.max() > 3*pitch:
            evidence['reason'] = 'coarse_support_height_tail_exceeds_limit'
        if 'reason' not in evidence:
            diff.world.collision_objects.append(CollisionObject(id=coarse.id, operation=CollisionObject.REMOVE))
            evidence['replaced_local_hull'] = True
    if geometry_id == 'support_extended' and padding != fit['top_padding_m']:
        mesh, fit = support_mesh_with_padding(fit, padding)
        evidence['fit'] = fit
        new_object = create_collision_object_from_mesh(
            geometry_id, controller.base_frame, Transform.identity(), mesh)
    if new_object is not None:
        diff.world.collision_objects.append(new_object)
    if diff.world.collision_objects:
        controller._apply(diff)
        if evidence['replaced_local_hull']:
            controller.observed_objects.remove(coarse)
        if new_object is not None:
            controller.observed_objects[:] = [obj for obj in controller.observed_objects
                                              if obj.id != new_object.id] + [new_object]


def use_visible_target_surface(controller, map_log):
    """Retain protected hulls and replace corroborated target hulls with surface cells."""
    policy = controller.policy
    points = policy.part_map.points
    if not len(points):
        return
    pitch = policy.tsdf.voxel_size
    replace = set()
    support = {}
    for obj in controller.observed_objects:
        if obj.id not in controller.target_names:
            continue
        distance, _ = policy.part_map.nearest(mesh_vertices(obj))
        agreement = float(np.mean(distance <= 2 * pitch))
        support[obj.id] = agreement
        if agreement >= .8:
            replace.add(obj.id)
    cells = np.unique(np.rint(points / pitch).astype(int), axis=0)
    mesh = multibox(cells * pitch, pitch, remove_internal_faces=True)
    target = create_collision_object_from_mesh('target_visible_surface',
        controller.base_frame, Transform.identity(), mesh)
    diff = PlanningScene(is_diff=True)
    diff.world.collision_objects = [
        CollisionObject(id=name, operation=CollisionObject.REMOVE) for name in sorted(replace)
    ] + [target]
    controller._apply(diff)
    controller.observed_objects = [obj for obj in controller.observed_objects if obj.id not in replace] + [target]
    controller.target_names = [target.id]
    map_log['target_surface'] = dict(voxel_m=pitch, observed_points=len(points), occupied_cells=len(cells),
        triangles=len(mesh.faces), replaced_hull_ids=sorted(replace), hull_vertex_observation_fraction=support)


def offset_convex_mesh(mesh, margin):
    """Offset each convex hull face outward by the requested distance."""
    vertices = np.array([(v.x, v.y, v.z) for v in mesh.vertices])
    hull = ConvexHull(vertices)
    halfspaces = hull.equations.copy()
    halfspaces[:, 3] -= margin
    expanded = HalfspaceIntersection(halfspaces, vertices[hull.vertices].mean(axis=0)).intersections
    expanded_hull = ConvexHull(expanded)
    return to_mesh_msg(Trimesh(vertices=expanded, faces=expanded_hull.simplices, process=False))


def inflate_non_target_obstacles(controller, map_log, target_ids, margin):
    padded = []
    for obj in controller.observed_objects:
        if obj.id in target_ids or obj.id == 'support' or obj.id.startswith('support_'):
            continue
        inflated = copy.deepcopy(obj)
        try:
            inflated.meshes = [offset_convex_mesh(mesh, margin) for mesh in obj.meshes]
        except QhullError as error:
            raise RuntimeError(f'Cannot offset obstacle {obj.id}') from error
        padded.append(inflated)
    if padded:
        diff = PlanningScene(is_diff=True)
        diff.world.collision_objects = padded
        controller._apply(diff)
        updated = {obj.id: obj for obj in padded}
        controller.observed_objects[:] = [updated.get(obj.id, obj) for obj in controller.observed_objects]
    map_log['execution_obstacle_margin'] = dict(margin_m=margin, object_ids=[obj.id for obj in padded])


class ObservedExecutionScene:
    def __init__(self, controller, world_cloud):
        self.controller = controller
        self.map_log = controller.refresh_observed_scene()
        use_measured_support(controller, self.map_log, world_cloud)
        original_target_ids = set(controller.target_names)
        use_visible_target_surface(controller, self.map_log)
        self.target_ids = list(controller.target_names)
        margin = getattr(controller, 'execution_obstacle_margin_m', 0.)
        if margin:
            inflate_non_target_obstacles(controller, self.map_log, original_target_ids.union(self.target_ids), margin)
        self.objects = [obj for obj in controller.observed_objects if obj.id in self.target_ids]
        self.acm = controller.get_scene(PlanningSceneComponents(
            components=PlanningSceneComponents.ALLOWED_COLLISION_MATRIX)).scene.allowed_collision_matrix
        self.contact_acm = allow_pairs(self.acm, [(obj, finger) for obj in self.target_ids for finger in FINGERS])
        self.target_removed = False

    def allow_target_fingers(self):
        self.controller._set_acm(self.contact_acm)

    def begin_retreat(self):
        """Keep the environment in the robot's collision check after target pickup."""
        diff = PlanningScene(is_diff=True)
        diff.allowed_collision_matrix = self.acm
        diff.world.collision_objects = [CollisionObject(id=name, operation=CollisionObject.REMOVE)
                                        for name in self.target_ids]
        self.controller._apply(diff)
        self.target_removed = bool(self.target_ids)

    def restore(self):
        try:
            if self.target_removed:
                world = PlanningScene(is_diff=True)
                world.world.collision_objects = self.objects
                self.controller._apply(world)
                self.target_removed = False
        finally:
            self.controller._set_acm(self.acm)
            self.controller.moveit.move_group.set_start_state_to_current_state()

    def stage_log(self, stage, target_fingers=False):
        group = self.controller.moveit.scene
        log = self.controller.executor_log
        log.setdefault('planning_stages', {})[stage] = dict(
            epoch_s=time.time(),
            world_ids=sorted(group.get_known_object_names()),
            permitted_pairs=[[obj, finger] for obj in self.target_ids for finger in FINGERS]
                            if target_fingers else [],
            removed_target_ids=list(self.target_ids) if self.target_removed else [],
        )

    def record_scene(self, stage, start_state=None):
        directory = getattr(self.controller, 'planning_scene_recording_dir', None)
        if directory is None:
            return
        from io import BytesIO

        snapshot = self.controller.get_scene(PlanningSceneComponents(components=PLANNING_SCENE_COMPONENTS)).scene
        if start_state is not None:
            snapshot.robot_state.joint_state = start_state.joint_state
        directory.mkdir(parents=True, exist_ok=True)
        index = sum(1 for _ in directory.glob('*.scene'))
        path = directory / f'{index:03d}-{stage}.scene'
        with BytesIO() as data:
            snapshot.serialize(data)
            path.write_bytes(data.getbuffer())
        self.controller.executor_log.setdefault('planning_scene_snapshots', {})[stage] = str(path)


def prepare_observed_action(controller, grasp, scene, pregrasp_joints=None):
    """Preflight all segments under the same world used by the executor."""
    from .author_execution import record_trajectory

    moveit = controller.moveit
    group = moveit.move_group
    limit = controller.grasp_planning_time_s
    group.set_start_state_to_current_state()
    group.set_planning_time(limit)
    target = controller.postprocess(copy.deepcopy(grasp.pose)) * controller.T_grasp_ee
    terminal_start = target * Transform.t_[0, 0, -TERMINAL_APPROACH_M]
    pregoal = target * Transform.t_[0, 0, -.06] if pregrasp_joints is None else pregrasp_joints
    already_open = controller.bounded_execution and controller.gripper.read() >= .078
    if not already_open:
        controller.gripper.move(.08)
    log = controller.executor_log = dict(execution_profile='observed_collision',
        grasp_map_policy='accumulated_observed_hulls', pregrasp_planning_time_s=limit,
        planner_id=group.get_planner_id(), terminal_approach_m=TERMINAL_APPROACH_M,
        target_names=scene.target_ids, target_permission_links=list(FINGERS),
        gripper_open_command_skipped=already_open, physical_contacts=True,
        full_action_preflight=True)

    def cartesian(goal, start, stage, target_fingers=False):
        scene.stage_log(stage, target_fingers)
        if target_fingers and getattr(controller, 'planning_scene_recording_dir', None) is not None:
            scene.record_scene('approach_terminal_planning', start)
        trajectory = controller.cartesian_plan(goal, start, stage)
        if trajectory is not None:
            record_trajectory(controller, 'planned_trajectories', stage, trajectory)
        else:
            log['planning_failure'] = log.get('cartesian_failure', dict(stage=stage, reason='cartesian_plan_failed'))
        return trajectory

    try:
        scene.stage_log('pregrasp')
        current = moveit.robot.get_current_state()
        valid, contacts = controller._validity(current)
        if not valid:
            log['invalid_start_contacts'] = contacts
            log['planning_failure'] = dict(stage='pregrasp', reason='invalid_start',
                first_invalid_state=dict(zip(current.joint_state.name, current.joint_state.position)),
                contacts=contacts)
            return 'observed_pregrasp_start_invalid'
        success, pre = moveit.plan(pregoal, .2, .2)
        if not success or not pre.joint_trajectory.points:
            log['planning_failure'] = dict(stage='pregrasp', reason='planner_failed',
                moveit_error_code=getattr(moveit, 'last_plan_error_code', None))
            return 'no_motion_plan_found'
        record_trajectory(controller, 'planned_trajectories', 'pregrasp', pre)
        approach = cartesian(terminal_start, controller._state_after(pre), 'approach')
        if approach is None:
            log['pregrasp_end_joints']=list(pre.joint_trajectory.points[-1].positions)
            return 'strict_approach_plan_incomplete'
        scene.allow_target_fingers()
        terminal = cartesian(target, controller._state_after(approach), 'approach_terminal', True)
        if terminal is None:
            return 'terminal_approach_plan_incomplete'
        closed = controller._joint_state(controller._state_after(terminal),
            terminal.joint_trajectory.points[-1].positions, float(np.clip(grasp.width, .005, .08)))
        scene.begin_retreat()
        retreat = cartesian(Transform.t_[0, 0, .05] * target, closed, 'retreat')
        if retreat is None:
            return 'retreat_plan_incomplete'
        return dict(target=target, pre=pre, approach=approach, approach_terminal=terminal,
                    terminal_start=terminal_start, retreat=retreat, observed_scene=scene)
    finally:
        scene.restore()
