"""Task-conditioned ActiveGrasp with collision-checked camera trajectories.

This extension retains the author's online TSDF/VGN integration and stability
test. MoveIt paths replace the unchecked Cartesian camera velocity command.
Every ablation evaluates the SAME paths; only information/cost ranking varies.
References and deviations are documented in docs/history/view-planning.md.
"""
import copy
import threading
import time

import numpy as np
import rospy
from moveit_msgs.msg import PlanningScene, CollisionObject

from .controller import ViewHalfSphere
from .expanded_map import ExpandedMapController, ExpandedMapNBV
from .task_nbv import TaskNextBestView
from .task_motion_score import direction_weights, visible_rear_indices
from .timer import Timer
from .view_objective import joint_path_length, rank_views


PANDA_VIEW_VELOCITIES = .15 * np.array([2.175]*4 + [2.61]*3)


def joint_motion_time_proxy(q_curr, q_target):
    dq = np.abs(np.asarray(q_target) - np.asarray(q_curr))
    return float(max(np.max(dq / PANDA_VIEW_VELOCITIES), .35 * np.linalg.norm(dq)))


def camera_target(policy, q, view):
    ref = getattr(policy, 'last_view_q_ref', None)
    if ref is not None and np.allclose(q, ref, atol=1e-4, rtol=0.):
        cached = policy.last_view_iks.get(view.as_matrix().tobytes())
        if cached is not None:
            return cached
    return policy.solve_cam_ik(q, view)


class PlannedTaskPolicy(TaskNextBestView, ExpandedMapNBV):
    """Cooperative inheritance: task filter/history plus auxiliary observed map.

    Both integrate methods call super exactly once, so each depth frame causes
    exactly one original local TSDF integration and one VGN forward pass.
    The auxiliary map never enters VGN. It is shared by all four scoring arms.
    """
    def filter_grasps(self, out, q):
        grasps, qualities = super().filter_grasps(out, q)
        self.candidate_count = len(grasps)
        return grasps, qualities

    def gains(self, views):
        field, metadata = direction_weights(self.latest_prediction, self.tsdf.voxel_size,
                                           self.bbox, self.T_base_task, self.task)
        indices = [visible_rear_indices(self, v, self.downsample) for v in views]
        geometry = np.asarray([len(i) for i in indices], float)
        task = np.asarray([field[tuple(i.T)].sum() for i in indices], float)
        return geometry, task, metadata


class PlannedCameraController(ExpandedMapController):
    """Stop to evaluate paths; observe continuously while executing a path.

    A full path is evaluated and sent unchanged to MoveIt. It can be cancelled
    when the shared grasp stability/observation cap is reached. The log keeps
    full planned cost separate from the actual executed prefix cost. This is
    a one-view receding loop, not ActPerMoMa's multi-view path-wise objective.
    """
    def __init__(self, policy):
        super().__init__(policy)
        self.map_mode = 'extended'
        self.motion_weight = 0.0
        self.view_planning_time = 0.2
        self.max_decisions = 8
        self.search_wall_limit = 180.0
        self.phase_callback = lambda phase: None

    def run(self):
        self.observation_trace, self.path_decisions = [], []
        self.executor_log = {}
        self.stop_reason = None
        bbox = self.reset()
        self.switch_to_joint_trajectory_control()
        with Timer('search_time'):
            grasp = self.search_grasp(bbox)
        result = self.stop_reason or 'aborted'
        if grasp is not None:
            self.phase_callback('grasp_execution')
            self.moveit.move_group.set_planning_time(3.0)
            with Timer('grasp_time'):
                result = self.execute_grasp(grasp)
        return self.collect_info(result)

    def observe(self, phase):
        img, pose, q = self.get_state()
        stamp = self.latest_depth_msg.header.stamp.to_nsec()
        if stamp == self.last_depth_stamp:
            return
        self.last_depth_stamp = stamp
        self.policy.integrate(img, pose, q)
        p = self.policy
        stable = bool(p.best_grasp_prediction_is_stable())
        self.observation_trace.append(dict(frame=len(p.views), phase=phase,
            elapsed_s=time.monotonic()-self.search_start, candidate_count=p.candidate_count,
            stable=stable, camera_pose=pose.as_matrix().tolist(), q=np.asarray(q).tolist()))
        if stable:
            self.stop_reason = 'quality_history_stable'
        elif len(p.views) >= p.max_views:
            self.stop_reason = 'maximum_observations'
        elif time.monotonic()-self.search_start >= self.search_wall_limit:
            self.stop_reason = 'search_wall_limit'

    def refresh_observed_scene(self):
        """Synchronously replace old observed hulls; no target contact exception.

        Camera motion must avoid target and obstacles alike. Collision meshes
        are built only from depth already integrated into the two TSDFs.
        """
        self.executor_log = {'meshes': []}
        self.observed_objects, self.target_names = [], []
        self.create_collision_scene()
        current = set(self.moveit.scene.get_known_object_names())
        incoming = {obj.id for obj in self.observed_objects}
        scene = PlanningScene(is_diff=True)
        scene.world.collision_objects = [CollisionObject(id=name, operation=CollisionObject.REMOVE)
                                         for name in current-incoming] + self.observed_objects
        self._apply(scene)
        return copy.deepcopy(self.executor_log)

    def plan_candidates(self, views, q):
        """Plan all candidates from one stationary state and one map snapshot."""
        group = self.moveit.move_group
        state = self.moveit.robot.get_current_state()
        group.set_start_state(state)
        group.set_planning_time(self.view_planning_time)
        trajectories, logs = [], []
        for view in views:
            start = time.monotonic()
            target_q = camera_target(self.policy, q, view)
            success, trajectory = (False, None)
            if target_q is not None:
                success, trajectory = self.moveit.plan(list(target_q), .15, .15)
            points = trajectory.joint_trajectory.points if trajectory is not None else []
            success = bool(success and points)
            trajectories.append(trajectory if success else None)
            logs.append(dict(feasible=success, ik_solved=target_q is not None, planning_s=time.monotonic()-start,
                joint_path_rad=joint_path_length([p.positions for p in points]) if success else None,
                duration_s=points[-1].time_from_start.to_sec() if success else None,
                points=[dict(t=p.time_from_start.to_sec(), q=list(p.positions)) for p in points]))
        group.set_start_state_to_current_state()
        return trajectories, logs

    def check_observation_remainder(self, trajectory):
        return None

    def execute_observation_path(self, trajectory):
        """One blocking MoveIt execution in a worker; main thread integrates VGN.

        No concurrent planning/scene changes occur while the worker is active.
        stop() is used only to cancel an ongoing path at the shared stop rule.
        """
        outcome = {}
        def execute():
            try:
                outcome['success'] = bool(self.moveit.execute(trajectory))
            except Exception as exc:
                outcome['error'] = repr(exc)
        worker = threading.Thread(target=execute, name='camera_trajectory', daemon=True)
        start = time.monotonic()
        worker.start()
        rate = rospy.Rate(self.policy_rate)
        cancelled = False
        try:
            while worker.is_alive() and not rospy.is_shutdown():
                self.observe('camera_motion')
                if not self.stop_reason:
                    check=self.check_observation_remainder(trajectory)
                    if check is not None:
                        outcome.setdefault('online_camera_checks',[]).append(check)
                        if check['blocked']:
                            self.moveit.move_group.stop()
                            outcome['replan_observation']=True
                            break
                if self.stop_reason:
                    self.moveit.move_group.stop()
                    cancelled = True
                    break
                rate.sleep()
        finally:
            # Also stop if perception raises (for example a transient TF error).
            # Never leave a motion running while the caller unwinds an error.
            if worker.is_alive():
                self.moveit.move_group.stop()
            worker.join(timeout=10.0)
        if worker.is_alive():
            raise RuntimeError('Camera trajectory did not stop within 10 seconds')
        outcome.update(cancelled_for_stop=cancelled, wall_s=time.monotonic()-start)
        return outcome

    def search_grasp(self, bbox):
        self.view_sphere = ViewHalfSphere(bbox, self.min_z_dist)
        self.policy.activate(bbox, self.view_sphere)
        self.last_depth_stamp = None
        self.search_start = time.monotonic()
        self.phase_callback('observation')
        try:
            self.observe('initial')
            for decision in range(self.max_decisions):
                if self.stop_reason:
                    break
                p = self.policy
                _, pose, q = self.get_state()
                views = p.generate_views(q)  # Exactly the original 16-view library / IK filter.
                # Avoid repeatedly selecting the current pose; shared by all arms.
                views = [v for v in views if np.linalg.norm(v.translation-pose.translation) > .025
                         or (v.rotation*pose.rotation.inv()).magnitude() > .12]
                if not views:
                    self.stop_reason = 'no_distinct_ik_view'
                    break
                geometry, task, metadata = p.gains(views)
                self.phase_callback('view_planning')
                map_log = self.refresh_observed_scene()
                trajectories, paths = self.plan_candidates(views, q)
                costs = [row['joint_path_rad'] if row['feasible'] else np.inf for row in paths]
                scores, chosen = rank_views(task if p.weighted else geometry, costs,
                                           [row['feasible'] for row in paths], self.motion_weight)
                row = dict(decision=decision, frame=len(p.views), geometry_gains=geometry.tolist(),
                    task_gains=task.tolist(), field=metadata, paths=paths,
                    scores=[float(x) if np.isfinite(x) else None for x in scores], chosen=chosen,
                    poses=[v.as_matrix().tolist() for v in views], map=map_log)
                self.path_decisions.append(row)
                if chosen is None:
                    self.stop_reason = 'no_collision_free_view_path'
                    break
                if geometry.max() < p.min_gain and len(p.views) >= p.T and p.best_grasp is not None:
                    self.stop_reason = 'low_information_gain'
                    break
                p.x_d = views[chosen]
                self.phase_callback('observation_motion')
                row['execution'] = self.execute_observation_path(trajectories[chosen])
                if not self.stop_reason and not row['execution'].get('success'):
                    self.stop_reason = 'camera_execution_failed'
                if not self.stop_reason:
                    self.observe('arrival')
            if not self.stop_reason:
                self.stop_reason = 'maximum_decisions'
        finally:
            self.policy.done = True
            self.policy.deactivate()
        # A planning/execution error is not a license to execute an unstable grasp.
        return self.policy.best_grasp if self.stop_reason in (
            'quality_history_stable', 'low_information_gain', 'maximum_observations') else None
