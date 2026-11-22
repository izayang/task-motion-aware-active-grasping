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

MIN_PLAN_START_BUDGET_S = .15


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

    def state_counts(self, points, q):
        transforms = self.robot.transforms(q)
        matrices = np.asarray([transforms[name]@offset for name,offset,_,_,_ in self.robot.hulls])
        return occupied_counts(np.asarray(points, dtype=np.float64), matrices,
                               self.equations, self.offsets, self.bounds)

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
        if c.get('history_stable') and all(c['track_id']!=x['track_id'] for x in candidates):
            if len(p.views)>=controller.blocked_until.get(controller.candidate_key(c),0):candidates.append(c)
    world_cloud=np.asarray(p.world_tsdf.get_scene_cloud().points)+p.world_origin
    cloud=world_cloud[world_cloud[:,2]>p.support_height+.005]
    controller.motion_check_cloud=cloud
    event=dict(frame=len(p.views),execution_profile='author_prepared',candidates=[],
               result='no_executable_candidate',full_action_preflight=True,
               selection='bounded_action_feasibility',budget_s=budget,
               candidate_limit=controller.author_candidate_limit,
               minimum_plan_start_budget_s=MIN_PLAN_START_BUDGET_S,
               near_best_count=len(original),stable_backup_count=len(candidates)-len(original))
    alternatives=getattr(controller,'arm_configurations',False)
    if alternatives:
        event.update(arm_configurations=True,max_alternatives_per_grasp=2,
                     extra_nominal_motion_cap_s=1.5)
    controller.validation_trace.append(event);controller.phase_callback('grasp_validation')
    revisit=getattr(controller,'validation_revisit',None)
    if revisit is not None:
        from .candidate_screening import stable_memory_candidates
        existing_ids={c['track_id'] for c in candidates}
        extra=[c for c in stable_memory_candidates(controller,candidates) if c['track_id'] not in existing_ids]
        candidates=revisit.order(candidates+extra,cloud)
        recovery_priority={entry['track_id']:entry['dispatch_priority'] for entry in revisit.log['recheck_pool']
                           if not entry['skipped']}
        event['recovery_validation']=True
    observed_scene=None
    if getattr(controller,'observed_execution_collision',False) and candidates:
        from .observed_execution import ObservedExecutionScene
        observed_scene=ObservedExecutionScene(controller,world_cloud)
        event.update(execution_collision='observed', map=observed_scene.map_log)
    screen_pending=getattr(controller,'candidate_screening',False)
    balanced=alternatives and getattr(controller,'balanced_search',False)
    if balanced:
        from .candidate_screening import primary_plan_quota
        quota=primary_plan_quota(len(candidates),controller.author_candidate_limit)
        event['primary_plan_quota']=quota
    ready=[];blocked=0;repairable=[]
    def remaining_budget():
        return budget-(time.monotonic()-started)

    def can_start(candidate):
        remaining=remaining_budget()
        if len(event['candidates'])>=controller.author_candidate_limit:
            trigger='candidate_cap_reached'
        elif remaining<MIN_PLAN_START_BUDGET_S:
            trigger='time_budget_exceeded'
        else:
            return True
        event.setdefault('blocked_plan_dispatch', dict(trigger=trigger,
            track_id=int(candidate['track_id']), remaining_s=remaining))
        return False

    def attempt(candidate,grasp_rank,configuration=None,reference_duration=None):
        nonlocal blocked
        controller.grasp_planning_time_s=min(.5,remaining_budget())
        kwargs={} if configuration is None else dict(pregrasp_joints=configuration['q'])
        tick=time.monotonic()
        cpu_start=time.process_time()
        if observed_scene is None:
            prepared=execute_author_grasp(controller,candidate['grasp'],prepare_only=True,**kwargs)
        else:
            from .observed_execution import prepare_observed_action
            prepared=prepare_observed_action(controller,candidate['grasp'],observed_scene,**kwargs)
        planning_wall_s=time.monotonic()-tick
        planning_client_cpu_s=time.process_time()-cpu_start
        rank=len(event['candidates'])
        check=dict(rank=rank,grasp_rank=grasp_rank,
                       quality=candidate['quality'],track_id=int(candidate['track_id']),
                       priority=float(candidate.get('priority',candidate['quality'])),voxel=list(candidate['voxel_index']),
                       pose=candidate['grasp'].pose.as_matrix().tolist(),
                       result='ready' if isinstance(prepared,dict) else prepared,
                       executor=copy.deepcopy(controller.executor_log),attempts=[],
                       planning_wall_s=planning_wall_s,planning_client_cpu_s=planning_client_cpu_s)
        width=getattr(candidate['grasp'],'width',None)
        if width is not None:
            check['grasp_width_m']=float(width)
        if 'planning_failure' in controller.executor_log:
            check['planning_failure']=check['executor']['planning_failure']
        if configuration is not None:
            check['alternative_configuration']={k:(v.tolist() if isinstance(v,np.ndarray) else v)
                                                for k,v in configuration.items()}
        event['candidates'].append(check)
        if not isinstance(prepared,dict):
            return None,False,None,check
        ingress={key:prepared[key] for key in ('pre','approach','approach_terminal') if key in prepared}
        duration=sum(segment.joint_trajectory.points[-1].time_from_start.to_sec()
                     for segment in (*ingress.values(),prepared['retreat']))
        check['nominal_motion_s']=duration
        if reference_duration is not None and duration>reference_duration+1.5:
            check.update(result='extra_motion_budget',reference_nominal_s=reference_duration)
            return None,False,None,check
        geometry=controller.action_feasibility_model.evaluate(cloud,ingress,p.known_table_prior)
        check['geometry']=geometry
        if geometry['gross_table_blocked']:
            check.update(result='known_geometry_blocked',feedback='try_stable_backup_without_new_view')
            blocked+=1
        else:
            score=candidate.get('priority',candidate['quality'])-.15*geometry['table_severity']-.015*geometry['deep_arm_points']
            check['selection_score']=float(score)
            ready.append((score,rank,candidate,prepared,copy.deepcopy(controller.executor_log)))
        clear=geometry['deep_arm_points']<=2 and geometry['table_severity']<=.25
        return prepared,clear,duration,check
    def try_alternatives(candidate,grasp_rank,primary):
        prepared,_,duration,check=primary
        check['alternative_ik_trigger']=check['result']
        if not can_start(candidate):
            check['alternative_ik_skipped']=event['blocked_plan_dispatch']['trigger']
            return False
        tick=time.monotonic()
        if prepared is None:
            target=controller.postprocess(copy.deepcopy(candidate['grasp'].pose))*controller.T_grasp_ee
            goal=target*Transform.t_[0,0,-.06]
            reference=check['executor'].get('pregrasp_end_joints')
            if reference is None:
                current=controller.moveit.move_group.get_current_joint_values()
                reference=p.solve_ee_ik(current,goal)
                if reference is None:
                    reference=current
        else:
            goal=prepared['target']*Transform.t_[0,0,-.06]
            reference=prepared['pre'].joint_trajectory.points[-1].positions
            _,terminal_plane=controller.action_feasibility_model.state(
                np.empty((0,3)),prepared.get('approach_terminal',prepared['approach']).joint_trajectory.points[-1].positions,
                p.known_table_prior)
            if any(depth>(.012 if 'finger' in name else .008)
                   for name,depth in terminal_plane.items()
                   if name=='panda_hand' or 'finger' in name):
                check['alternative_ik_skipped']='fixed_hand_goal_below_table'
                return False
        configurations=controller.arm_configuration_model.sample(goal,reference,started+budget-MIN_PLAN_START_BUDGET_S)
        check.update(alternative_ik_wall_s=time.monotonic()-tick,
                     distinct_ik_configurations=len(configurations))
        if balanced:
            # Both IK branches are cheap; spend the remaining full-plan slot
            # on the less obstructed pregrasp branch, without adding a new veto.
            def branch_cost(config):
                arm,depth=controller.action_feasibility_model.state(cloud,config['q'],p.known_table_prior)
                table=max((d/(.012 if 'finger' in n else .008) for n,d in depth.items()),default=0.)
                return .015*arm+.15*table
            configurations.sort(key=branch_cost)
        for configuration in configurations:
            if not can_start(candidate):
                break
            result=attempt(candidate,grasp_rank,configuration,duration)
            if result[1]:return True
        return False
    table_screen=getattr(controller,'screen_table_crossing',False)
    def screen_table(pool):
        if not table_screen:
            return pool
        kept=[]
        for candidate in pool:
            cross=p.observed_sweep_model.strict_table_crossing(candidate['grasp'].pose.as_matrix(),p.known_table_prior)
            if cross is None:
                kept.append(candidate)
            else:
                event.setdefault('table_crossing_rejections',{})[str(candidate['track_id'])]=cross
        return kept
    try:
        clear=False;queue=screen_table(list(candidates));checked_ids=set();primary_count=0
        if candidates and not queue and screen_pending:
            from .candidate_screening import screen_candidates
            candidates,event['prescreen']=screen_candidates(controller,candidates,cloud,started+budget-MIN_PLAN_START_BUDGET_S)
            event['prescreen']['trigger']='initial_candidates_cross_table'
            queue=screen_table(candidates)
            if revisit is not None:
                queue=[c for c in queue if c['track_id'] in recovery_priority]
                queue.sort(key=lambda c:recovery_priority[c['track_id']])
            screen_pending=False
        primary_limit=quota if balanced else controller.author_candidate_limit
        while queue and primary_count<primary_limit:
            candidate=queue.pop(0)
            if candidate['track_id'] in checked_ids:continue
            if not can_start(candidate):
                queue.insert(0,candidate)
                break
            checked_ids.add(candidate['track_id']);grasp_rank=primary_count;primary_count+=1
            primary=attempt(candidate,grasp_rank)
            if primary[1]:
                clear=True
                break
            if screen_pending:
                # Preserve an already good first action. Rescue is conditional
                # on a failed/obstructed full plan, and never deletes that plan.
                from .candidate_screening import screen_candidates
                candidates,event['prescreen']=screen_candidates(
                    controller,candidates,cloud,started+budget-MIN_PLAN_START_BUDGET_S)
                event['prescreen']['trigger']='first_full_plan_not_clear'
                queue=screen_table([c for c in candidates if c['track_id'] not in checked_ids])
                if revisit is not None:
                    queue=[c for c in queue if c['track_id'] in recovery_priority]
                    queue.sort(key=lambda c:recovery_priority[c['track_id']])
                screen_pending=False
                if balanced:
                    primary_limit=primary_plan_quota(primary_count+len(queue),controller.author_candidate_limit)
                    event['primary_plan_quota']=primary_limit
            early_plan_failure=(observed_scene is not None and primary[3]['result'] in
                                ('no_motion_plan_found','strict_approach_plan_incomplete'))
            if alternatives and (primary[0] is not None or early_plan_failure):
                if balanced:
                    repairable.append((candidate,grasp_rank,primary))
                elif try_alternatives(candidate,grasp_rank,primary):
                    clear=True
                    break
        if balanced and not clear:
            repairable.sort(key=lambda r:r[2][3].get('selection_score',-np.inf),reverse=True)
            for candidate,grasp_rank,primary in repairable:
                if not can_start(candidate):break
                if try_alternatives(candidate,grasp_rank,primary):
                    clear=True
                    break
            if not clear:
                while queue:
                    candidate=queue.pop(0)
                    if candidate['track_id'] in checked_ids:continue
                    if not can_start(candidate):
                        queue.insert(0,candidate)
                        break
                    checked_ids.add(candidate['track_id'])
                    primary=attempt(candidate,primary_count);primary_count+=1
                    if primary[1]:break
    finally:
        controller.grasp_planning_time_s=3.0
        event['wall_s']=time.monotonic()-started
        event['budget_overrun_s']=max(0.,event['wall_s']-budget)
        event['first_candidate_result']=event['candidates'][0]['result'] if event['candidates'] else None
        event['remaining_primary_track_ids']=[int(c['track_id']) for c in queue
                                               if c['track_id'] not in checked_ids]
    if not ready:
        dispatch=event.get('blocked_plan_dispatch')
        cap_pending=event['remaining_primary_track_ids'] and len(event['candidates'])>=controller.author_candidate_limit
        event['stop_trigger']=(dispatch['trigger'] if dispatch else
                               'candidate_cap_reached' if cap_pending else 'pool_exhausted')
        event['result']='known_geometry_blocked' if blocked else 'planning_budget_exhausted'
        controller.validation_terminal_reason=event['result']
        return None
    score,rank,candidate,prepared,log=max(ready,key=lambda r:r[0])
    if revisit is not None:
        selected=next(c for c in revisit.log['recheck_pool'] if c['track_id']==candidate['track_id'])
        revisit.log.update(selected_origin=selected['origin'], selected_track_id=selected['track_id'],
                           selected_generated_after_view=selected['generated_after_view'],
                           selected_previously_rejected=selected['origin']=='prior_rejected')
    controller.executor_log=log;p.best_grasp=candidate['grasp']
    event.update(result='ready',selected_rank=rank,selected_score=float(score),ready_comparisons=len(ready))
    return dict(prepared,execution_profile='author_prepared',grasp=candidate['grasp'])
