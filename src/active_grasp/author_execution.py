"""Reuse the author's grasp stage without invoking development map overrides.

This is an execution ablation, not a collision-distance adjustment: the author
plans to a pregrasp using local observed hulls, then clears that planning map.
Bullet contacts and robot self-collision settings are never changed here.
"""
import copy
import inspect
import time
import numpy as np
import rospy

from moveit_msgs.msg import CollisionObject, PlanningScene
from .controller import GraspController
from robot_helpers.spatial import Transform
from robot_helpers.ros.conversions import to_pose_msg,from_pose_msg


def execute_author_grasp(controller, grasp, prepare_only=False, pregrasp_joints=None,
                         observed_pregrasp_route=False, planning_deadline=None):
    # Camera planning uses a larger map. Remove it synchronously so that the
    # author's ADD-only construction cannot inherit extra/stale camera hulls.
    previous = sorted(controller.moveit.scene.get_known_object_names())
    scene = PlanningScene(is_diff=True)
    scene.world.collision_objects = [
        CollisionObject(id=name, operation=CollisionObject.REMOVE)
        for name in previous
    ]
    controller._apply(scene)
    group = controller.moveit.move_group
    group.set_start_state_to_current_state()
    planning_time=getattr(controller,'grasp_planning_time_s',3.0)
    group.set_planning_time(planning_time)

    # A plain author controller shares the live connections, but none of the
    # subclass's create_collision_scene/add_collision_mesh/postprocess hooks.
    # Do not call __init__: that would create extra subscriptions and clients.
    author = object.__new__(GraspController)
    for name in ('policy', 'base_frame', 'T_grasp_ee', 'gripper', 'moveit'):
        setattr(author, name, getattr(controller, name))
    controller.executor_log = dict(
        execution_profile='activegrasp',
        implementation=inspect.getfile(GraspController.execute_grasp),
        removed_camera_world_ids=previous,
        grasp_map='author_local_tsdf_hulls',
        full_action_preflight=False,
        target_component_required=False,
        clears_world_after_pregrasp_plan=True,
        physical_contacts=True,
        pregrasp_planning_time_s=planning_time,
        planner_id=group.get_planner_id(),
    )
    # Author postprocess mutates the pose; retain the selected prediction for
    # audit and avoid a second offset if a caller reuses it.
    result = (_execute_complete_approach(author,controller,copy.deepcopy(grasp),prepare_only,pregrasp_joints,
                                        observed_pregrasp_route,planning_deadline)
              if getattr(controller,'author_complete_approach',False)
              else GraspController.execute_grasp(author, copy.deepcopy(grasp)))
    controller.executor_log.update(
        author_result='prepared' if isinstance(result,dict) else result,
        final_gripper_width_m=float(controller.gripper.read()))
    return result


def execute_author_candidates(controller, prepared):
    """Retry only a pre-motion planning rejection, using already stable poses.

    There is no relaxed collision threshold and no retry after arm motion or
    closure: the observed scene could then have changed. One candidate is the
    exact existing execution path. All attempt time belongs to grasp_time.
    """
    candidates = prepared.get('fallback_candidates', [])
    if len(candidates) <= 1:
        return execute_author_grasp(controller, prepared['grasp'])
    attempts = []
    for rank, candidate in enumerate(candidates):
        controller.policy.best_grasp = candidate['grasp']
        started = time.monotonic()
        result = execute_author_grasp(controller, candidate['grasp'])
        attempts.append(dict(rank=rank, quality=candidate['quality'],
            pose=candidate['grasp'].pose.as_matrix().tolist(), result=result,
            wall_s=time.monotonic()-started, executor=copy.deepcopy(controller.executor_log)))
        if result not in ('no_motion_plan_found','approach_plan_incomplete','retreat_plan_incomplete'):
            break
    controller.executor_log.update(candidate_attempts=attempts,
        candidate_limit=len(candidates), selected_rank=rank,
        retry_rule='only plan rejection before any arm execution')
    return result


def _execute_complete_approach(author,controller,grasp,prepare_only=False,pregrasp_joints=None,
                               observed_pregrasp_route=False,planning_deadline=None):
    """Check path completion under the SAME author map-clearing semantics.

    This does not claim scene collision avoidance during closure. It prevents
    partial Cartesian paths from silently being executed as complete grasps.
    """
    log=controller.executor_log;group=author.moveit.move_group
    log.update(execution_profile='author_complete_approach',checks_cartesian_fraction=True,
               implementation=inspect.getfile(_execute_complete_approach),
               collision_map_policy='local hulls or explicit empty diagnostic; cleared Cartesian map')
    map_policy=('observed_pregrasp_route' if observed_pregrasp_route else
                getattr(controller,'author_grasp_map','local_hulls'))
    log['grasp_map_policy']=map_policy
    if map_policy=='observed_obstacles':
        from .observed_obstacles import obstacle_map
        objects,map_log=obstacle_map(controller).world_objects(controller)
        scene=PlanningScene(is_diff=True);scene.world.collision_objects=objects
        controller._apply(scene)
        log.update(observed_pregrasp_map=map_log,
            collision_map_policy='observed transit; relaxed final 6 cm; obstacles restored for lift',
            approach_obstacle_check=False,pregrasp_obstacle_check=True,retreat_obstacle_check=True)
    elif map_policy=='observed_pregrasp_route':
        objects,map_log=controller.camera_safety().world_objects(controller)
        scene=PlanningScene(is_diff=True);scene.world.collision_objects=objects
        controller._apply(scene)
        log['observed_pregrasp_map']=map_log
    elif map_policy=='local_hulls':author.create_collision_scene()
    elif map_policy!='empty_diagnostic':raise ValueError(map_policy)
    target=author.postprocess(grasp.pose)*author.T_grasp_ee
    pregrasp=target*Transform.t_[0,0,-.06]
    already_open=getattr(controller,'bounded_execution',False) and author.gripper.read()>=.078
    log['gripper_open_command_skipped']=bool(already_open)
    if not already_open:author.gripper.move(.08)
    # A joint goal preserves a particular redundant IK branch. A pose goal
    # would let the planner silently choose the original branch again.
    pregoal=pregrasp if pregrasp_joints is None else np.asarray(pregrasp_joints)
    log['pregrasp_goal_type']='pose' if pregrasp_joints is None else 'verified_joint_configuration'
    try:
        if map_policy=='observed_obstacles':
            # Endpoint evidence contributes to risk, not a blanket refusal.
            # Only the full transit check rejects arm-core overlap; another
            # IK branch may still reach the same hand placement.
            q0=group.get_current_joint_values()
            qpre=(controller.policy.solve_ee_ik(q0,pregrasp) if pregrasp_joints is None
                  else pregrasp_joints)
            if qpre is not None:
                from .observed_obstacles import check_transit
                goal_check=check_transit(controller,[qpre])
                log['pregrasp_obstacle_goal_check']=goal_check
        if planning_deadline is not None:
            # Map preparation consumes the same budget as the planner, rather
            # than granting the repair a second independent time allowance.
            remaining=planning_deadline-time.monotonic()
            if remaining<.15:return 'pregrasp_repair_budget_exhausted'
            group.set_planning_time(min(getattr(controller,'grasp_planning_time_s',.5),remaining))
        if map_policy=='observed_obstacles':
            from .observed_obstacles import plan_transit
            deadline=min(planning_deadline or float('inf'),
                         time.monotonic()+getattr(controller,'grasp_planning_time_s',.5))
            pre,transit_log=plan_transit(controller,pregoal,deadline)
            log['observed_transit_planning']=transit_log
            if pre is None:return transit_log['result']
            log['pregrasp_obstacle_path_check']=transit_log['attempts'][-1]['whole_arm_path_check']
        else:
            success,pre=author.moveit.plan(pregoal,.2,.2)
            if not success:return 'no_motion_plan_found'
    finally:
        # The transit map must not leak into the contact phase or the next
        # camera command, including when the bounded repair fails.
        scene=PlanningScene(is_diff=True)
        scene.world.collision_objects=[CollisionObject(id=n,operation=CollisionObject.REMOVE)
            for n in author.moveit.scene.get_known_object_names()]
        controller._apply(scene)

    def state_after(trajectory):
        state=author.moveit.robot.get_current_state()
        positions=dict(zip(state.joint_state.name,state.joint_state.position))
        positions.update(zip(trajectory.joint_trajectory.joint_names,
                             trajectory.joint_trajectory.points[-1].positions))
        state.joint_state.position=[positions[n] for n in state.joint_state.name]
        state.joint_state.header.stamp=rospy.Time(0)
        return state

    def linear(goal,start,stage):
        group.set_start_state(start)
        trajectory,fraction=group.compute_cartesian_path([to_pose_msg(goal)],.01,avoid_collisions=True)
        log[stage+'_fraction']=float(fraction)
        if fraction<1.-1e-6 or not trajectory.joint_trajectory.points:
            if hasattr(controller,'state_validity'):
                validity=controller.state_validity(robot_state=start,group_name='panda_arm')
                log[stage+'_start_validity']=dict(valid=bool(validity.valid),contacts=[dict(
                    body1=c.contact_body_1,body2=c.contact_body_2,depth_m=float(c.depth)) for c in validity.contacts])
            return None
        return group.retime_trajectory(start,trajectory,velocity_scaling_factor=.1,
            acceleration_scaling_factor=.1,algorithm='time_optimal_trajectory_generation')

    try:
        approach=linear(target,state_after(pre),'approach')
        if approach is None:return 'approach_plan_incomplete'
        if getattr(controller,'check_final_approach',False):
            from .observed_obstacles import check_final_approach
            check=check_final_approach(controller,approach)
            log.update(approach_obstacle_check=True,approach_surface_check=check,
                       collision_map_policy='observed transit, sampled non-target approach check and observed lift')
            if check['blocked']:return 'approach_obstacle_path_blocked'
        if map_policy=='observed_obstacles':
            from .observed_obstacles import plan_observed_lift
            retreat,lift_log=plan_observed_lift(controller,Transform.t_[0,0,.05]*target,state_after(approach))
            log['retreat_observed_map']=lift_log['map']
            log['retreat_obstacle_planning']=lift_log
        else:retreat=linear(Transform.t_[0,0,.05]*target,state_after(approach),'retreat')
        if retreat is None:return 'retreat_plan_incomplete'
    finally:group.set_start_state_to_current_state()
    prepared=dict(target=target,pre=pre,approach=approach,retreat=retreat)
    if prepare_only:return prepared
    return execute_prepared_author(controller,prepared)


def execute_prepared_author(controller,prepared):
    if getattr(controller,'bounded_execution',False):
        rospy.set_param('/bt_sim/verify_trajectory_goal',True)
        try:
            return _execute_prepared_author(controller,prepared)
        finally:
            rospy.set_param('/bt_sim/verify_trajectory_goal',False)
    return _execute_prepared_author(controller,prepared)


def accept_measured_endpoint(controller,goal,stage,started_epoch_s):
    """A joint-space timeout need not violate the existing task pose tolerance.

    Only a fresh, explicit timeout from this simulation adapter is handled.
    Other execution errors remain failures. No tolerance is enlarged.
    """
    status=rospy.get_param('/bt_sim/last_endpoint_abort',{})
    if (status.get('reason')!='joint_goal_tolerance' or
            status.get('finished_epoch_s',0)<started_epoch_s):
        return False
    actual=from_pose_msg(controller.moveit.move_group.get_current_pose().pose)
    position=float(np.linalg.norm(actual.translation-goal.translation))
    rotation=float((actual.rotation*goal.rotation.inv()).magnitude())
    accepted=position<=.005 and rotation<=np.deg2rad(5)
    controller.executor_log.setdefault('measured_endpoint_decisions',[]).append(dict(
        stage=stage,position_error_m=position,rotation_error_rad=rotation,
        joint_abort=status,accepted_by_existing_task_tolerance=accepted))
    return accepted


def _execute_prepared_author(controller,prepared):
    author=controller;log=controller.executor_log;group=author.moveit.move_group
    target,pre,approach,retreat=(prepared[k] for k in ('target','pre','approach','retreat'))
    bounded=getattr(controller,'bounded_execution',False)
    log['bounded_endpoint_feedback']=bounded
    def reconcile(trajectory,goal,stage,force=False):
        # A stale planned start is never accepted by enlarging MoveIt's tolerance.
        state=author.moveit.robot.get_current_state()
        positions=dict(zip(state.joint_state.name,state.joint_state.position))
        jt=trajectory.joint_trajectory
        error=max(abs(positions[n]-v) for n,v in zip(jt.joint_names,jt.points[0].positions))
        entry=dict(stage=stage,start_joint_error_rad=float(error),replanned=False)
        log.setdefault('start_reconciliation',[]).append(entry)
        if error<=.005 and not force:return trajectory
        tick=time.monotonic();group.set_start_state(state)
        try:
            if stage=='retreat' and getattr(controller,'author_grasp_map',None)=='observed_obstacles':
                from .observed_obstacles import plan_observed_lift
                new,lift_log=plan_observed_lift(controller,goal,state)
                entry.update(replanned=True,observed_lift=lift_log)
                if new is None:return None
            else:
                new,fraction=group.compute_cartesian_path([to_pose_msg(goal)],.01,avoid_collisions=True)
                entry.update(replanned=True,fraction=float(fraction))
                if fraction<1.-1e-6 or not new.joint_trajectory.points:return None
                new=group.retime_trajectory(state,new,velocity_scaling_factor=.1,
                    acceleration_scaling_factor=.1,algorithm='time_optimal_trajectory_generation')
                if stage=='approach' and getattr(controller,'check_final_approach',False):
                    from .observed_obstacles import check_final_approach
                    entry['approach_surface_check']=check_final_approach(controller,new)
                    if entry['approach_surface_check']['blocked']:return None
            if getattr(controller,'motion_feasibility',False):
                check=controller.action_feasibility_model.evaluate(
                    controller.motion_check_cloud,{stage:new},controller.policy.known_table_prior)
                entry['geometry']=check
                if check['gross_table_blocked']:return None
            return new
        finally:
            entry['wall_s']=time.monotonic()-tick
            group.set_start_state_to_current_state()
    def mark(stage):
        log.setdefault('execution_events', []).append(dict(stage=stage,
            epoch_s=time.time(), ros_s=rospy.Time.now().to_sec()))
    def execute_segment(trajectory,goal,stage):
        started=time.time()
        success=author.moveit.execute(trajectory)
        return success or (bounded and accept_measured_endpoint(author,goal,stage,started))
    recovered_pose=None
    def recover_endpoint():
        if not bounded or not getattr(controller,'contact_recovery_enabled',True):return None
        from .contact_recovery import recover_contact_at_actual_pose
        return recover_contact_at_actual_pose(controller,target)
    mark('pregrasp_start')
    if not execute_segment(pre,target*Transform.t_[0,0,-.06],'pregrasp'):
        return 'pregrasp_execution_failed'
    mark('pregrasp_end')
    rospy.sleep(.05 if bounded else .5)
    if bounded:
        approach=reconcile(approach,target,'approach')
        if approach is None:return 'approach_replan_failed'
    mark('approach_start')
    if not execute_segment(approach,target,'approach'):
        endpoint_checks=log.get('measured_endpoint_decisions',[])
        if not endpoint_checks or endpoint_checks[-1]['stage']!='approach':
            return 'approach_execution_failed'
        recovered_pose=recover_endpoint()
        if recovered_pose is None:return 'approach_execution_failed'
    mark('approach_end')
    rospy.sleep(.05 if bounded else .5)
    actual=from_pose_msg(group.get_current_pose().pose)
    log['hand_position_error_m']=float(np.linalg.norm(actual.translation-target.translation))
    log['hand_rotation_error_rad']=float((actual.rotation*target.rotation.inv()).magnitude())
    if log['hand_position_error_m']>.005 or log['hand_rotation_error_rad']>np.deg2rad(5):
        if recovered_pose is None:recovered_pose=recover_endpoint()
        if recovered_pose is None:return 'grasp_pose_not_reached'
    mark('closure_start')
    author.gripper.grasp()
    mark('closure_end')
    if bounded:
        # Lift from the accepted actual hand placement, without first dragging
        # the held object laterally toward an endpoint that was not reached.
        lift_target=Transform.t_[0,0,.05]*(recovered_pose if recovered_pose is not None else target)
        if getattr(controller,'author_grasp_map',None)=='observed_obstacles':
            from .observed_obstacles import check_lift
            retreat=reconcile(retreat,lift_target,'retreat',force=recovered_pose is not None)
            if retreat is not None:
                check=check_lift(controller,[x.positions for x in retreat.joint_trajectory.points])
                log['actual_retreat_obstacle_path_check']=check
                if check['blocked']:return 'retreat_obstacle_path_blocked'
        else:retreat=reconcile(retreat,lift_target,'retreat',force=recovered_pose is not None)
        if retreat is None:return 'retreat_replan_failed'
    else:lift_target=Transform.t_[0,0,.05]*target
    mark('retreat_start')
    if not execute_segment(retreat,lift_target,'retreat'):
        return 'retreat_execution_failed'
    mark('retreat_end')
    rospy.sleep(1.)
    return 'succeeded' if author.gripper.read()>.002 else 'failed'
