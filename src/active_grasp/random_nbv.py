"""Uniform candidate order with the standard planned-camera and clearance checks."""
import time

import numpy as np


def plan_random_view(controller, views, q, ordered=None, objective=None):
    decision = len(controller.path_decisions)
    if ordered is None:
        order_start = time.perf_counter()
        seed = [20261128, *controller.random_view_key, decision]
        order = np.random.Generator(np.random.PCG64(seed)).permutation(len(views)).tolist()
        objective = dict(method='random_nbv', seed=seed, order_wall_s=time.perf_counter()-order_start)
    else:
        order = list(ordered)
    controller.phase_callback('view_planning')
    map_log = controller.refresh_observed_scene()
    safety = controller.camera_safety()
    surfaces = safety.surfaces(controller.policy)
    paths = [dict(checked=False, feasible=False, points=[]) for _ in views]
    trajectories = [None] * len(views)
    checks = []
    chosen = None
    deadline = controller.search_start + controller.search_wall_limit
    recovery_limit = getattr(controller, 'candidate_recovery_deadline', None)
    if recovery_limit is not None:
        deadline = min(deadline, recovery_limit)
    plan_wall_s = 0.
    if objective is not None and objective.get('method') == 'voi_g4':
        # Count unsuccessful MoveIt plans against the v3 decision budget as well.
        order_to_check = order[:4]
    else:
        order_to_check = order
    for index in order_to_check:
        if time.monotonic() >= deadline or len(checks) >= 4:
            break
        plan_start = time.perf_counter()
        candidates, logs = controller.plan_candidates([views[index]], q)
        plan_wall_s += time.perf_counter() - plan_start
        path = paths[index] = dict(logs[0], checked=True)
        if not path['feasible']:
            continue
        check = safety.check(surfaces, [point['q'] for point in path['points']])
        path['camera_safety'] = check
        checks.append(dict(view=index, **check))
        if check['blocked']:
            path['feasible'] = False
            continue
        trajectories[index] = candidates[0]
        chosen = index
        break
    row = dict(decision=decision, frame=len(controller.policy.views), paths=paths, chosen=chosen,
               map=map_log, poses=[view.as_matrix().tolist() for view in views],
               view_objective=dict(objective, order=order, plan_wall_s=plan_wall_s,
                                   camera_safety_checks=checks),
               corridor_recovery_weight=0.)
    return trajectories, row
