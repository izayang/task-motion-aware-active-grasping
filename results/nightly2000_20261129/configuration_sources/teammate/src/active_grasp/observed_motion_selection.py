"""Choose among a few prepared actions using observed full-arm interference.

This is a soft ranking of sampled trajectories, not a continuous collision
certificate. No hidden geometry or unknown-space penalty is introduced.
"""
import copy
from pathlib import Path
import time
import numpy as np
from numba import njit
from .expanded_map import RobotSelfMask
from .author_execution import execute_author_grasp
from robot_helpers.spatial import Transform


def hand_interference_cost(points):
    """Bounded soft preference, not a new contact rejection threshold.

    Deep samples are already inset 5 mm by ActionFeasibility. A large overlap
    should cause a comparison with backups, without deleting a usable action
    when every candidate has some overlap in the partial surface map.
    """
    return .015 * min(max(float(points), 0.), 20.)


def action_selection_score(priority, table_severity, arm_points, hand_points=0,
                           transit_cost=0., soft_hand=True):
    """One quality/interference objective for previews and actual actions.

    This is a preference among candidates, not a probability of physical hold.
    Preview inputs can be coarse; execution still requires complete plans.
    """
    hand_cost=hand_interference_cost(hand_points) if soft_hand else .015*hand_points
    return float(priority-.15*table_severity-.015*arm_points-hand_cost-.3*transit_cost)


@njit(cache=True)
def occupied_counts(points, matrices, equations, offsets, bounds):
    counts = np.zeros(len(matrices), dtype=np.int64)
    for body in range(len(matrices)):
        m = matrices[body]
        for p in points:
            d = p-m[:3,3]
            x = d[0]*m[0,0]+d[1]*m[1,0]+d[2]*m[2,0]
            y = d[0]*m[0,1]+d[1]*m[1,1]+d[2]*m[2,1]
            z = d[0]*m[0,2]+d[1]*m[1,2]+d[2]*m[2,2]
            lo,hi = bounds[body,0],bounds[body,1]
            if x<lo[0] or x>hi[0] or y<lo[1] or y>hi[1] or z<lo[2] or z>hi[2]:
                continue
            inside = True
            for k in range(offsets[body], offsets[body+1]):
                e=equations[k]
                if e[0]*x+e[1]*y+e[2]*z+e[3] > 0.:
                    inside=False
                    break
            if inside:
                counts[body]+=1
    return counts


class ObservedMotionCost:
    def __init__(self):
        self.robot = RobotSelfMask(Path(__file__).resolve().parents[2]/'assets/franka/panda_arm_hand.urdf', padding=0.)
        self.names = [h[0] for h in self.robot.hulls]
        self.equations = np.concatenate([h[4] for h in self.robot.hulls])
        self.offsets = np.r_[0, np.cumsum([len(h[4]) for h in self.robot.hulls])]
        self.bounds = np.asarray([[h[2],h[3]] for h in self.robot.hulls])

    def state_counts(self, points, q, padding=0.):
        transforms = self.robot.transforms(q)
        matrices = np.asarray([transforms[name]@offset for name,offset,_,_,_ in self.robot.hulls])
        equations, bounds = self.equations, self.bounds
        if padding:
            equations, bounds = equations.copy(), bounds.copy()
            equations[:, 3] -= padding
            bounds[:, 0] -= padding
            bounds[:, 1] += padding
        return occupied_counts(np.asarray(points, dtype=np.float64), matrices,
                               equations, self.offsets, bounds)

    def warmup(self):
        self.state_counts(np.array([[10.,10.,10.]]), np.array([0.,-1.39,0.,-2.36,0.,1.57,.79]))

    def evaluate(self, cloud, prepared):
        start = time.perf_counter()
        samples = []
        for stage in ('pre','approach'):
            qs = np.asarray([p.positions for p in prepared[stage].joint_trajectory.points])
            if len(qs)==0:
                raise ValueError('Prepared motion must contain trajectory points')
            distances = np.r_[0., np.cumsum(np.linalg.norm(np.diff(qs,axis=0),axis=1))]
            count = min(24, max(2, int(np.ceil(distances[-1]/.15))+1))
            if distances[-1]<1e-9:
                configurations=qs[:1]
            else:
                knots=np.linspace(0., distances[-1], count)
                configurations=np.stack([np.interp(knots,distances,qs[:,i]) for i in range(qs.shape[1])],axis=1)
            for q in configurations:
                occupied=self.state_counts(cloud,q)
                samples.append(dict(stage=stage,q=q.tolist(),points=int(occupied.sum()),
                    by_link={name:int(n) for name,n in zip(self.names,occupied) if n}))
        maximum=max(s['points'] for s in samples)
        cost=float(1.-np.exp(-maximum/8.))
        return dict(cost=cost, maximum_points=maximum, samples=samples,
            sample_count=len(samples), measured_cloud_points=len(cloud), wall_s=time.perf_counter()-start,
            map_source='accumulated_observed_world_tsdf', robot_padding_m=0.,
            unknown_space_penalized=False, continuous_collision_guarantee=False)


def select_motion_candidate(controller):
    if getattr(controller,'motion_feasibility',False):
        return select_feasible_candidate(controller)
    p=controller.policy
    candidates=controller.eligible_candidates()[:controller.author_candidate_limit]
    cloud=np.asarray(p.world_tsdf.get_scene_cloud().points)+p.world_origin
    if p.support_height is None:
        raise ValueError('Motion interference comparison requires declared/measured table height')
    cloud=cloud[cloud[:,2]>p.support_height+.005]
    event=dict(frame=len(p.views),execution_profile='author_prepared',candidates=[],
        result='no_executable_candidate',full_action_preflight=True,
        selection='observed_motion_soft_cost',cost_weight=.3,
        early_stop_clear_points=2,no_hard_obstacle_rejection=True)
    controller.validation_trace.append(event)
    controller.phase_callback('grasp_validation')
    start=time.monotonic()
    ready=[]
    for rank,candidate in enumerate(candidates):
        if time.monotonic()-controller.search_start>=controller.search_wall_limit:
            break
        tick=time.monotonic()
        prepared=execute_author_grasp(controller,candidate['grasp'],prepare_only=True)
        valid=isinstance(prepared,dict)
        check=dict(rank=rank,quality=candidate['quality'],voxel=list(candidate['voxel_index']),
            pose=candidate['grasp'].pose.as_matrix().tolist(),result='ready' if valid else prepared,
            executor=copy.deepcopy(controller.executor_log),attempts=[])
        event['candidates'].append(check)
        if valid:
            risk=controller.observed_motion_model.evaluate(cloud,prepared)
            score=candidate.get('priority',candidate['quality'])-.3*risk['cost']
            check.update(observed_motion=risk,selection_score=float(score),
                         wall_s=time.monotonic()-tick,feedback='rank_prepared_actions')
            ready.append((score,rank,candidate,prepared,copy.deepcopy(controller.executor_log)))
            if risk['maximum_points']<=2:
                break
        else:
            check.update(wall_s=time.monotonic()-tick,feedback='try_other_candidate_then_resume_observation')
            controller.blocked_until[controller.candidate_key(candidate)]=len(p.views)+12
    event['wall_s']=time.monotonic()-start
    if not ready:
        return None
    score,rank,candidate,prepared,log=max(ready,key=lambda r:r[0])
    controller.executor_log=log
    p.best_grasp=candidate['grasp']
    event.update(result='ready',selected_rank=rank,selected_score=float(score),
                 ready_comparisons=len(ready),changed_first_ready=rank!=ready[0][1])
    return dict(prepared,execution_profile='author_prepared',grasp=candidate['grasp'])


def occluder_penalty(approach_arm, arm_occ, hand_occ):
    return .035 * min(approach_arm, 30) + .025 * min(arm_occ, 30) + .03 * min(hand_occ, 25)


def state_occluder_counts(model, obstacles, q, padding=.002):
    if not len(obstacles):
        return 0, 0
    counts = model.state_counts(obstacles, q, padding=padding) if padding else model.state_counts(obstacles, q)
    hand = sum(n for name, n in zip(model.names, counts)
               if name in ('panda_hand', 'panda_leftfinger', 'panda_rightfinger'))
    return int(sum(counts) - hand), int(hand)


def trajectory_occluder_counts(model, obstacles, trajectory, padding=.002, max_knots=10):
    if not len(obstacles):
        return 0, 0
    qs = np.asarray([pt.positions for pt in trajectory.joint_trajectory.points])
    distances = np.r_[0., np.cumsum(np.linalg.norm(np.diff(qs, axis=0), axis=1))]
    knots = np.linspace(0., distances[-1], max_knots) if distances[-1] > 0 else [0.]
    samples = np.column_stack([np.interp(knots, distances, col) for col in qs.T])
    counts = [state_occluder_counts(model, obstacles, q, padding) for q in samples]
    return tuple(map(max, zip(*counts)))


def approach_occluder_points(model, obstacles, trajectory):
    return trajectory_occluder_counts(model, obstacles, trajectory, padding=0., max_knots=8)[1]


def distinct_backup(primary, other):
    from .graspgen_geometry import author_postprocessed_pose
    a, b = (author_postprocessed_pose(c['grasp'].pose.as_matrix()) for c in (primary, other))
    separation = np.linalg.norm((a[:3,3] - .06*a[:3,2]) - (b[:3,3] - .06*b[:3,2]))
    return separation >= .015 or a[:3,2] @ b[:3,2] <= np.cos(np.deg2rad(20))


def select_feasible_candidate(controller):
    """Reuse stable proposals; at most four plans under one wall-time budget.

    Gross table penetration does not request more views. Observed arm overlap
    is a ranking cost: sampled point overlap alone cannot prove execution fails.
    A planning timeout alone is never cached as geometric impossibility.
    """
    p=controller.policy;started=time.monotonic()
    budget=controller.motion_check_budget_s
    original=controller.eligible_candidates()
    candidates=list(original)
    for c in getattr(p,'candidates',[]):
        ready=c.get('history_stable') or (getattr(p,'contact_readiness_enabled',False) and c.get('evidence_ready'))
        if getattr(p, 'voi_mode', False):
            from .voi_recovery import unblocked_candidate
            if not unblocked_candidate(controller, c):
                continue
        elif getattr(p,'contact_readiness_enabled',False) and c.get('known_endpoint_blocked'):
            continue
        if ready and all(c['track_id']!=x['track_id'] for x in candidates):
            if len(p.views)>=controller.blocked_until.get(controller.candidate_key(c),0):candidates.append(c)
    def blocked_last(candidate):
        return candidate.get('known_endpoint_blocked', False)
    if getattr(p, 'voi_mode', False):
        candidates.sort(key=blocked_last)
    early_only = bool(getattr(p, 'voi_early_stop', False) and len(p.views) < p.T
                      and not any(c.get('history_stable', False) for c in candidates))
    cloud=np.asarray(p.world_tsdf.get_scene_cloud().points)+p.world_origin
    cloud=cloud[cloud[:,2]>p.support_height+.005]
    soft_rank = getattr(controller, 'approach_occluder_soft_rank', False)
    if soft_rank:
        from .observed_obstacles import obstacle_map
        obstacles = obstacle_map(controller).surfaces(p)
    controller.motion_check_cloud=cloud
    event=dict(frame=len(p.views),execution_profile='author_prepared',candidates=[],
               result='no_executable_candidate',full_action_preflight=True,
               selection='bounded_action_feasibility',budget_s=budget,
               near_best_count=len(original),stable_backup_count=len(candidates)-len(original))
    if soft_rank or getattr(p, 'voi_early_stop', False) or getattr(p, 'voi_mode', False):
        event['early_only_validation'] = early_only
    alternatives=getattr(controller,'arm_configurations',False)
    extra_cap = 3.5 if soft_rank else 1.5
    if alternatives:
        event.update(arm_configurations=True,max_alternatives_per_grasp=2,
                     extra_nominal_motion_cap_s=extra_cap)
    controller.validation_trace.append(event);controller.phase_callback('grasp_validation')
    screen_pending=getattr(controller,'candidate_screening',False)
    balanced=alternatives and getattr(controller,'balanced_search',False)
    if balanced:
        from .candidate_screening import primary_plan_quota
        quota=primary_plan_quota(len(candidates),controller.author_candidate_limit)
        event['primary_plan_quota']=quota
    ready=[];blocked=0;repairable=[];unplanned=[]
    def attempt(candidate,grasp_rank,configuration=None,reference_duration=None,observed_route=False):
        nonlocal blocked
        remaining=budget-(time.monotonic()-started)
        if remaining<.15 or len(event['candidates'])>=controller.author_candidate_limit:
            return None
        controller.grasp_planning_time_s=min(.5,remaining)
        kwargs=dict(planning_deadline=started+budget)
        if configuration is not None:kwargs['pregrasp_joints']=configuration['q']
        if observed_route:kwargs.update(observed_pregrasp_route=True,planning_deadline=started+budget)
        prepared=execute_author_grasp(controller,candidate['grasp'],prepare_only=True,**kwargs)
        rank=len(event['candidates'])
        check=dict(rank=rank,grasp_rank=grasp_rank,
                       quality=candidate['quality'],track_id=int(candidate['track_id']),
                       priority=float(candidate.get('priority',candidate['quality'])),voxel=list(candidate['voxel_index']),
                       pose=candidate['grasp'].pose.as_matrix().tolist(),
                       result='ready' if isinstance(prepared,dict) else prepared,
                       executor=copy.deepcopy(controller.executor_log),attempts=[])
        if observed_route:check['observed_route_repair']=True
        if configuration is not None:
            check['alternative_configuration']={k:(v.tolist() if isinstance(v,np.ndarray) else v)
                                                for k,v in configuration.items()}
        event['candidates'].append(check)
        if not isinstance(prepared,dict):return None
        duration=sum(prepared[k].joint_trajectory.points[-1].time_from_start.to_sec()
                     for k in ('pre','approach','retreat'))
        check['nominal_motion_s']=duration
        if reference_duration is not None and duration>reference_duration+extra_cap:
            check.update(result='extra_motion_budget',reference_nominal_s=reference_duration)
            return None
        geometry=controller.action_feasibility_model.evaluate(cloud,
                {k:prepared[k] for k in ('pre','approach')},p.known_table_prior)
        check['geometry']=geometry
        soft_hand=getattr(controller,'continuation_hand_cost',False)
        hand_points=geometry.get('pregrasp_deep_hand_points',0) if (soft_hand or getattr(controller,'pregrasp_hand_check',False)) else 0
        hand_blocked=getattr(controller,'pregrasp_hand_check',False) and hand_points>=8
        if soft_rank:
            arm_occ = total_occ = 0
            for stage, label, knots in (('pre', 'pregrasp', 10), ('approach', 'approach', 8), ('retreat', 'retreat', 8)):
                arm, hand = trajectory_occluder_counts(controller.observed_motion_model, obstacles,
                                                      prepared[stage], max_knots=knots)
                check[label + '_occluder_points'] = hand
                arm_occ = max(arm_occ, arm)
                total_occ += hand
            approach_arm = max((s['deep_arm_points'] for s in geometry.get('samples', [])
                                if s['stage'] == 'approach'), default=0)
            check.update(arm_occluder_points=arm_occ, total_occluder_points=total_occ,
                         approach_deep_arm_points=approach_arm)
        transit_contact = controller.executor_log.get('observed_transit_planning', {}).get('soft_contact_cost', 0.)
        pre_hand = geometry.get('pregrasp_deep_hand_points', 0)
        if soft_rank or early_only:
            no_overlap = (geometry['deep_arm_points'] == 0 and pre_hand == 0 and transit_contact == 0.
                          and (not soft_rank or (arm_occ == 0 and total_occ == 0)))
            check['strictly_clear'] = (no_overlap and configuration is None and not observed_route
                                       and geometry['table_severity'] <= .15)
        if geometry['gross_table_blocked'] or hand_blocked:
            check.update(result='known_geometry_blocked',feedback='try_stable_backup_without_new_view')
            check['blocked_component']='pregrasp_hand_path' if hand_blocked else 'known_table'
            blocked+=1
        else:
            hand_cost=hand_interference_cost(hand_points) if soft_hand else .015*hand_points
            score=action_selection_score(candidate.get('priority',candidate['quality']),
                geometry['table_severity'],geometry['deep_arm_points'],hand_points,transit_contact,soft_hand)
            if soft_rank:
                score -= occluder_penalty(approach_arm, arm_occ, total_occ)
                if not soft_hand:
                    extra_pre_hand = hand_interference_cost(pre_hand)
                    score -= extra_pre_hand
                    hand_cost += extra_pre_hand
                if no_overlap:
                    score += .06
                if configuration is not None:
                    score -= .05
                    if reference_duration is not None:
                        score -= .02 * max(0., duration - reference_duration)
            check['transit_contact_soft_cost']=transit_contact
            check['pregrasp_hand_soft_cost']=hand_cost
            check['selection_score']=float(score)
            ready.append((score,rank,candidate,prepared,copy.deepcopy(controller.executor_log)))
        clear=geometry['deep_arm_points']<=2 and hand_points<=2 and geometry['table_severity']<=.25 and transit_contact==0.
        if soft_rank:
            clear = clear and arm_occ == 0 and total_occ == 0 and pre_hand == 0 and configuration is None
        return prepared,check['strictly_clear'] if early_only else clear,duration,check
    def compare_approach_backup(candidate, primary, queue):
        from .observed_obstacles import obstacle_map
        if not queue or not ready or ready[-1][1] != primary[3]['rank']:
            return
        sides = obstacle_map(controller).surfaces(p)
        checker = controller.camera_safety()
        def risky(prepared):
            joints = [point.positions for point in prepared['approach'].joint_trajectory.points]
            return checker.check(sides, joints, padding=0.)['blocked']
        status = dict(triggered=False, switched=False)
        event['approach_backup'] = status
        if not risky(primary[0]):
            return
        status['triggered'] = True
        if started + budget - time.monotonic() < .15:
            status['reason'] = 'insufficient_time'
            return
        def prepoint(c):
            pose = c['grasp'].pose.as_matrix()
            return pose[:3, 3] - .06 * pose[:3, 2]
        start = prepoint(candidate)
        backup = max(queue, key=lambda c: np.linalg.norm(prepoint(c) - start))
        distance = float(np.linalg.norm(prepoint(backup) - start))
        status['pregrasp_separation_m'] = distance
        if distance < .015:
            status['reason'] = 'similar_corridors'
            return
        old_length = len(ready)
        other = attempt(backup, next(i for i, c in enumerate(candidates) if c is backup))
        if len(ready) == old_length:
            status['reason'] = 'no_valid_backup'
            return
        if other[1] and not risky(other[0]) and time.monotonic() <= started + budget:
            status['switched'] = True
            status['preferred_rank'] = other[3]['rank']
        else:
            status['reason'] = 'keep_primary'

    def sample_configurations(target, reference):
        pregoal = target * Transform.t_[0, 0, -.06]
        sampler = controller.arm_configuration_model.sample
        if not soft_rank:
            return sampler(pregoal, reference, started+budget-.15)

        def branch_cost(config):
            pre = np.asarray(config['q'])
            goal = p.solve_ee_ik(pre, target)
            if goal is None:
                return 1e3
            cost = 0.
            for q in (pre, .5 * (pre + goal), goal):
                arm, depths = controller.action_feasibility_model.state(cloud, q, p.known_table_prior)
                table = max((d / (.012 if 'finger' in n else .008) for n, d in depths.items()), default=0.)
                arm_occ, _ = state_occluder_counts(controller.observed_motion_model, obstacles, q)
                cost = max(cost, .015 * arm + .15 * table + .025 * arm_occ)
            return cost

        configs = sampler(pregoal, reference, started+budget-.15, wide=True)
        return sorted(configs, key=branch_cost)

    def try_alternatives(candidate,grasp_rank,primary):
        prepared,clear,duration,check=primary
        _,terminal_plane=controller.action_feasibility_model.state(
            np.empty((0,3)),prepared['approach'].joint_trajectory.points[-1].positions,
            p.known_table_prior)
        if any(depth>(.012 if 'finger' in name else .008)
               for name,depth in terminal_plane.items()
               if name=='panda_hand' or 'finger' in name):
            check['alternative_ik_skipped']='fixed_hand_goal_below_table'
            return False
        tick=time.monotonic()
        configurations=sample_configurations(prepared['target'], prepared['pre'].joint_trajectory.points[-1].positions)
        check.update(alternative_ik_wall_s=time.monotonic()-tick,
                     distinct_ik_configurations=len(configurations))
        if balanced and not soft_rank:
            # Both IK branches are cheap; spend the remaining full-plan slot
            # on the less obstructed pregrasp branch, without adding a new veto.
            def branch_cost(config):
                arm,depth=controller.action_feasibility_model.state(cloud,config['q'],p.known_table_prior)
                table=max((d/(.012 if 'finger' in n else .008) for n,d in depth.items()),default=0.)
                return .015*arm+.15*table
            configurations.sort(key=branch_cost)
        for configuration in configurations[:2] if soft_rank else configurations:
            result=attempt(candidate,grasp_rank,configuration,duration)
            if result is not None and result[1]:return True
        return False
    try:
        clear=False;queue=list(candidates);checked_ids=set();primary_count=0;route_repair_tried=False
        primary_limit=quota if balanced else controller.author_candidate_limit
        if alternatives and getattr(controller,'author_grasp_map',None)=='observed_obstacles':
            primary_limit=min(primary_limit,2)  # Reserve a slot for another elbow branch.
        while queue and primary_count<primary_limit:
            candidate=queue.pop(0)
            if candidate['track_id'] in checked_ids:continue
            checked_ids.add(candidate['track_id']);grasp_rank=primary_count;primary_count+=1
            primary=attempt(candidate,grasp_rank)
            if primary is not None and primary[1]:
                clear=True
                if not soft_rank and getattr(controller, 'approach_backup', False) and primary_count == 1:
                    compare_approach_backup(candidate, primary, queue)
                break
            if (primary is not None and getattr(controller,'pregrasp_route_repair',False)
                    and not route_repair_tried):
                geometry=primary[3]['geometry']
                if (primary[3].get('blocked_component')=='pregrasp_hand_path'
                        and not geometry['gross_table_blocked']
                        and geometry.get('pregrasp_endpoint_hand_points',8)<8):
                    # A blocked route is not a blocked grasp. Try the measured
                    # obstacle map once; count it among the same four plans.
                    route_repair_tried=True
                    repaired=attempt(candidate,grasp_rank,observed_route=True)
                    if repaired is not None and repaired[1]:
                        clear=True
                        break
            if screen_pending:
                # Preserve an already good first action. Rescue is conditional
                # on a failed/obstructed full plan, and never deletes that plan.
                from .candidate_screening import screen_candidates
                candidates,event['prescreen']=screen_candidates(controller,candidates,cloud,started+budget-.15)
                event['prescreen']['trigger']='first_full_plan_not_clear'
                queue=[c for c in candidates if c['track_id'] not in checked_ids]
                if getattr(p, 'voi_mode', False):
                    queue.sort(key=blocked_last)
                screen_pending=False
                if balanced:
                    primary_limit=primary_plan_quota(primary_count+len(queue),controller.author_candidate_limit)
                    event['primary_plan_quota']=primary_limit
            arm_interferes = soft_rank and primary is not None and (
                primary[3]['geometry']['deep_arm_points'] > 0 or primary[3]['arm_occluder_points'] > 0)
            if soft_rank and primary and primary[3]['total_occluder_points']:
                queue.sort(key=lambda other: (blocked_last(other), not distinct_backup(candidate, other)))
            if early_only or (soft_rank and primary and not arm_interferes):
                primary_limit = controller.author_candidate_limit
            if primary is None:
                if (event['candidates'] and event['candidates'][-1]['result'] in
                        ('no_motion_plan_found','pregrasp_obstacle_path_blocked','approach_plan_incomplete',
                         'retreat_plan_incomplete','retreat_obstacle_path_blocked')):
                    unplanned.append((candidate,grasp_rank))
                continue
            if (alternatives and not early_only and (not soft_rank or arm_interferes)
                    and len(event['candidates'])<controller.author_candidate_limit):
                if balanced:
                    repairable.append((candidate,grasp_rank,primary))
                elif try_alternatives(candidate,grasp_rank,primary):
                    clear=True
                    break
        if alternatives and not early_only and not clear and getattr(controller,'author_grasp_map',None)=='observed_obstacles':
            # A failed pose-goal plan is not proof that every redundant arm
            # configuration is blocked. Try at most two other IK branches,
            # sharing the original four-plan / 1.5-second budget.
            for candidate,grasp_rank in unplanned:
                if started+budget-time.monotonic()<.18:break
                if soft_rank and len(event['candidates']) >= controller.author_candidate_limit:break
                from .graspgen_geometry import author_postprocessed_pose
                target=Transform.from_matrix(author_postprocessed_pose(candidate['grasp'].pose.as_matrix()))*p.T_grasp_ee
                pregoal=target*Transform.t_[0,0,-.06]
                reference=p.solve_ee_ik(controller.moveit.move_group.get_current_joint_values(),pregoal)
                if reference is None:continue
                configs=sample_configurations(target, reference)
                for config in configs[:2] if soft_rank else configs:
                    result=attempt(candidate,grasp_rank,config)
                    if result is not None and result[1]:clear=True;break
                if clear:break
        if balanced and not clear:
            repairable.sort(key=lambda r:r[2][3].get('selection_score',-np.inf),reverse=True)
            for candidate,grasp_rank,primary in repairable:
                if len(event['candidates'])>=controller.author_candidate_limit:break
                if try_alternatives(candidate,grasp_rank,primary):
                    clear=True
                    break
            if not clear:
                while queue and len(event['candidates'])<controller.author_candidate_limit:
                    candidate=queue.pop(0)
                    if candidate['track_id'] in checked_ids:continue
                    checked_ids.add(candidate['track_id'])
                    primary=attempt(candidate,primary_count);primary_count+=1
                    if primary is not None and primary[1]:break
    finally:
        controller.grasp_planning_time_s=3.0
        event['wall_s']=time.monotonic()-started
        event['budget_overrun_s']=max(0.,event['wall_s']-budget)
    if early_only:
        ready = [r for r in ready if event['candidates'][r[1]]['strictly_clear']]
        if not ready:
            event['result'] = controller.validation_terminal_reason = 'early_stop_deferred_for_clearance'
            return None
    if not ready:
        transit=getattr(controller,'author_grasp_map',None)=='observed_obstacles'
        event['result']=('observed_transit_unresolved' if transit else
                         'known_geometry_blocked' if blocked else 'planning_budget_exhausted')
        controller.validation_terminal_reason=event['result']
        return None
    backup_log = event.get('approach_backup', {})
    if backup_log.get('triggered') and len(ready) > 1:
        selected = backup_log.get('preferred_rank', ready[0][1])
        score,rank,candidate,prepared,log=next(r for r in ready if r[1] == selected)
    else:
        score,rank,candidate,prepared,log=max(ready,key=lambda r:r[0])
    controller.executor_log=log;p.best_grasp=candidate['grasp']
    event.update(result='ready',selected_rank=rank,selected_score=float(score),ready_comparisons=len(ready))
    return dict(prepared,execution_profile='author_prepared',grasp=candidate['grasp'])
