"""Nonadaptive observation controls for the paired simulation benchmark."""
import numpy as np
import rospy


def initialize_route(controller, camera):
    if controller.observation_protocol == 'stationary':
        return []
    delta = camera.translation - controller.view_sphere.center
    start = round(np.degrees(np.arctan2(delta[1], delta[0])) / 45) * 45
    return [(polar, int((start + controller.arc_sign * offset) % 360))
            for polar, offset in ((30, 0), (60, 45), (60, 90))]


def step(controller):
    _, camera, joints = controller.get_state()
    if controller.fixed_route is None:
        controller.fixed_route = initialize_route(controller, camera)
    index = len(controller.path_decisions)
    if index >= len(controller.fixed_route):
        controller.defer_grasp = False
        controller.phase_callback('observation')
        controller.observe('fixed_position')
        rospy.sleep(1.0 / controller.policy_rate)
        return

    polar, azimuth = controller.fixed_route[index]
    view = controller.view_sphere.get_view(np.radians(polar), np.radians(azimuth))
    controller.phase_callback('view_planning')
    controller.refresh_observed_scene()
    trajectories, paths = controller.plan_ranked_views([view], joints, np.ones(1))
    _, chosen, objective = controller.rank_planned_views(np.ones(1), paths)
    row = dict(decision=index, frame=len(controller.policy.views), polar=polar,
               azimuth=azimuth, paths=paths, view_objective=objective, chosen=chosen, poses=[view.as_matrix().tolist()])
    controller.path_decisions.append(row)
    if chosen is not None:
        controller.policy.x_d = view
        controller.phase_callback('observation_motion')
        execution = controller.execute_observation_path(trajectories[0])
        row['execution'] = execution
        if not (controller.stop_reason or execution.get('success') or execution.get('replan_observation')):
            controller.stop_reason = 'camera_execution_failed'
    if index + 1 == len(controller.fixed_route):
        controller.defer_grasp = False
    if not controller.stop_reason:
        controller.observe('arrival' if row['chosen'] is not None else 'waypoint_skipped')
