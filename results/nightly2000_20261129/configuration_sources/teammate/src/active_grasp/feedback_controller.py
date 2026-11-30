"""Task grasp validation feeds candidate rejection and missing geometry to NBV.

Uses the existing online sensing and planned-camera backend. recovery=False is
the controlled one-candidate, one-validation baseline with the SAME checker.
"""
import copy
import itertools
import time
import numpy as np
import rospy
import trimesh
from moveit_msgs.srv import GetStateValidity,GetPositionFK
from robot_helpers.ros.moveit import create_collision_object_from_mesh
from robot_helpers.spatial import Transform
from . import observation_protocol, voi_recovery
from .controller import ViewHalfSphere
from .planned_camera import PlannedCameraController
from .graspgen_geometry import pose_key
from .grasp_validation import GraspValidation
from .corridor_observation import corridor_view_gains,seen_free
from .view_objective import rank_views
from .timer import Timer
from .author_execution import execute_author_candidates,execute_prepared_author


class FeedbackGraspController(GraspValidation,PlannedCameraController):
    recovery=True
    environment_padding=.0075
    grasp_execution_profile='checked'

    def __init__(self,policy):
        super().__init__(policy)
        self.state_validity=rospy.ServiceProxy('/check_state_validity',GetStateValidity)
        self.forward_kinematics=rospy.ServiceProxy('/compute_fk',GetPositionFK)

    def configure_grasp_execution(self, profile):
        if profile not in ('checked','activegrasp'):
            raise ValueError('Expected checked or activegrasp grasp execution')
        self.grasp_execution_profile=profile

    def select_author_candidate(self):
        """Keep online stability/quality; defer motion to the author executor."""
        candidates=self.eligible_candidates()
        event=dict(frame=len(self.policy.views),candidates=[],
            execution_profile='activegrasp',full_action_preflight=False,
            result='no_stable_candidate')
        self.validation_trace.append(event)
        if not candidates:return None
        candidate=candidates[0]
        event['candidates'].append(dict(rank=0,quality=candidate['quality'],
            voxel=list(candidate['voxel_index']),pose=candidate['grasp'].pose.as_matrix().tolist(),
            attempts=[],feedback='deferred_to_author_executor'))
        event.update(result='selected_for_author_execution',selected_rank=0)
        self.policy.best_grasp=candidate['grasp']
        return dict(execution_profile='activegrasp',grasp=candidate['grasp'],
            fallback_candidates=candidates[:getattr(self,'author_candidate_limit',1)])

    def add_collision_mesh(self,name,mesh):
        super().add_collision_mesh(name,mesh)
        if self.executor_log['meshes'][-1]['classification']=='protected_environment':
            # One-voxel conservative Minkowski box dilation, shared by every
            # new comparison arm. Target-finger contact permissions are intact.
            offsets=np.array(list(itertools.product([-1.,1.],repeat=3)))*self.environment_padding
            vertices=(np.asarray(mesh.vertices)[:,None,:]+offsets).reshape(-1,3)
            padded=trimesh.convex.convex_hull(vertices)
            self.observed_objects[-1]=create_collision_object_from_mesh(name,self.base_frame,Transform.identity(),padded)
            self.executor_log['meshes'][-1].update(padding_m=self.environment_padding,padded_vertices=len(padded.vertices))

    @staticmethod
    def candidate_key(candidate):
        rot=candidate['grasp'].pose.rotation.as_matrix()
        return pose_key(candidate['voxel_index'], rot)

    def eligible_candidates(self):
        if getattr(self,'candidate_recovery_deadline',None) is not None and hasattr(self.policy,'memory'):
            # After an action is rejected, its high priority must not hide a
            # stable alternative outside the original near-best/top-eight set.
            from .candidate_screening import stable_memory_candidates
            voi = getattr(self, 'observation_protocol', None) == 'voi_g4'
            ready = []
            if voi and getattr(self.policy, 'voi_early_stop', False):
                ready = [c for c in self.policy.candidates if c.get('voi_ready', False)
                         and voi_recovery.unblocked_candidate(self, c)]
            candidates = stable_memory_candidates(self, ready)
            if voi:
                candidates = [c for c in candidates if voi_recovery.unblocked_candidate(self, c)]
            if getattr(self,'author_grasp_map',None)=='observed_obstacles':
                from .candidate_screening import transit_recovery_candidates
                candidates=transit_recovery_candidates(self,candidates)
            return candidates
        return [c for c in self.policy.stable_candidates()
                if len(self.policy.views)>=self.blocked_until.get(self.candidate_key(c),0)]

    def begin_candidate_recovery(self,reason):
        """One short evidence window, only after existing action plans fail.

        Rejected poses are deferred for this episode, not declared globally
        impossible. The same quality/history/part checks still apply to backups.
        """
        if getattr(self, 'observation_protocol', None) == 'voi_g4':
            if getattr(self, 'validation_terminal_reason', None) == 'early_stop_deferred_for_clearance':
                frame = len(self.policy.views)
                self.validation_after = max(frame + 2, self.policy.T)
                self.validation_terminal_reason = self.stop_reason = None
                self.feedback_trace.append(dict(action='voi_early_defer_to_full_window', frame=frame,
                                                resume_at_frame=self.validation_after))
                return True
            last_cands = self.validation_trace[-1].get('candidates', []) if self.validation_trace else []
            if self.voi_recovery_cycles >= 1 and last_cands and all(
                    c.get('result') == 'known_geometry_blocked' for c in last_cands):
                return False
            now = time.monotonic()
            remaining = self.search_start + self.search_wall_limit - now
            if (reason != 'quality_history_stable' or not self.recovery
                    or not getattr(self, 'bounded_candidate_recovery_enabled', True)
                    or self.voi_recovery_cycles >= 3 or len(self.path_decisions) >= self.max_decisions
                    or len(self.policy.views) >= self.policy.max_views or remaining < 2.5):
                return False
            self.voi_recovery_cycles += 1
            self.voi_moved_since_rejection = False
            self.candidate_recovery_deadline = now + min(10., remaining)
            self.validation_after = len(self.policy.views) + 2
            self.policy.force_generate_next = True
            self.policy.recovery_start_allowed_count = self.policy.last_allowed_count
            self.feedback_trace.append(dict(action='voi_candidate_recovery', cycle=self.voi_recovery_cycles,
                frame=len(self.policy.views), trigger=self.validation_terminal_reason))
            self.validation_terminal_reason = self.stop_reason = None
            return True
        transit=self.validation_terminal_reason=='observed_transit_unresolved'
        if (not getattr(self,'bounded_candidate_recovery_enabled',True) or not self.recovery
                or self.validation_terminal_reason not in ('known_geometry_blocked','observed_transit_unresolved')
                or reason!='quality_history_stable'
                or getattr(self,'candidate_recovery_deadline',None) is not None):
            return False
        now=time.monotonic()
        if self.search_start+self.search_wall_limit-now<1.5:return False
        event=self.validation_trace[-1]
        for item in event['candidates']:
            if not transit and item['result']!='known_geometry_blocked':continue
            rot=np.asarray(item['pose'])[:3,:3]
            key=pose_key(item['voxel'], rot)
            fixed=item['result'] in ('known_geometry_blocked','pregrasp_endpoint_obstacle_blocked')
            self.blocked_until[key]=(self.policy.max_views+1 if fixed else len(self.policy.views)+4)
            item['feedback']=('defer_fixed_endpoint_and_verify_other_candidates' if fixed
                              else 'defer_current_route_then_recheck_from_new_observation_state')
        self.candidate_recovery_deadline=min(now+6.,self.search_start+self.search_wall_limit)
        self.validation_after=len(self.policy.views)+1
        self.feedback_trace.append(dict(frame=len(self.policy.views),
            action='bounded_candidate_recovery',observation_budget_s=self.candidate_recovery_deadline-now,
            trigger=self.validation_terminal_reason,quality_threshold_unchanged=True,
            history_window_unchanged=True,max_additional_validations=1))
        self.validation_terminal_reason=None;self.stop_reason=None
        return True

    def candidate_recovery_stop(self,now):
        deadline=getattr(self,'candidate_recovery_deadline',None)
        if deadline is None:return None
        if len(self.policy.views)>=self.validation_after and self.eligible_candidates():
            return 'quality_history_stable'
        if now>=deadline:return 'candidate_recovery_time_limit'
        return None

    def recovery_evidence_event(self):
        """Extension point: default feedback waits for the recovery endpoint."""
        return False

    def plan_ranked_views(self, views, q, gains):
        return self.plan_candidates(views, q)

    def rank_planned_views(self, gains, paths):
        """Extension point; the established feedback baseline has zero cost."""
        costs=[x['joint_path_rad'] if x['feasible'] else np.inf for x in paths]
        scores,chosen=rank_views(gains,costs,[x['feasible'] for x in paths],0.)
        return scores,chosen,{}

    def information_for_paths(self, views, paths, gains, geometry, field):
        """Default endpoint scoring is unchanged; extensions may score paths."""
        return gains, {}

    def observe(self,phase):
        previous=len(self.policy.views)
        if getattr(self, 'observation_protocol', None) == 'voi_g4':
            self.policy.recovery_arrival = phase == 'arrival'
        super().observe(phase)
        if self.stop_reason=='quality_history_stable' and ((self.await_recovery_arrival and not self.recovery_evidence_event()) or
                len(self.policy.views)<self.validation_after or not self.eligible_candidates()):
            self.stop_reason=None
        # A new stable alternative may stop the recovery motion immediately;
        # it need not wait for the camera destination or a rejected near-best pose.
        recovery_stop=self.candidate_recovery_stop(time.monotonic())
        if recovery_stop:self.stop_reason=recovery_stop
        if len(self.policy.views)>=self.policy.max_views:self.stop_reason='maximum_observations'
        elif time.monotonic()-self.search_start>=self.search_wall_limit:self.stop_reason='search_wall_limit'
        if getattr(self, 'defer_grasp', False) and self.stop_reason == 'quality_history_stable':
            self.stop_reason = None
        if len(self.policy.views)>previous:
            self.observation_trace[-1].update(stable_candidates=len(self.policy.stable_candidates()),
                validation_eligible=bool(self.eligible_candidates()),feedback_cooldown_until=self.validation_after)

    def validate_candidates(self):
        if self.grasp_execution_profile=='activegrasp':
            result = self.select_author_candidate()
            if (result is None and getattr(self, 'observation_protocol', None) == 'voi_g4'
                    and getattr(self, 'validation_terminal_reason', None) != 'early_stop_deferred_for_clearance'):
                from .voi_recovery import record_rejections
                record_rejections(self)
            return result
        self.phase_callback('grasp_validation')
        start=time.monotonic()
        map_log=self.refresh_observed_scene()
        self.executor_log.update(target_padding_m=self.policy.tsdf.voxel_size,
            target_permission_links=['panda_leftfinger','panda_rightfinger'])
        event=dict(frame=len(self.policy.views),recovery=self.recovery,candidates=[],map=map_log,
            collision_profile=getattr(self,'collision_profile','strict_depth_evidence'),
            minimum_corridor_free=self.minimum_corridor_free,
            corridor_gate_enabled=self.minimum_corridor_free>0,
            environment_padding_m=self.environment_padding)
        if len(self.unknown_points):
            p=self.policy
            intr={k:getattr(p.intrinsic,k) for k in ('fx','fy','cx','cy','width','height')}
            newly_free=seen_free(self.unknown_points,p.camera_frames,p.depth_frames,intr,
                far_clip=getattr(p,'depth_far_clip_free',None))
            event['previous_unknown_recheck']=dict(samples=len(newly_free),
                now_free=int(newly_free.sum()),now_free_fraction=float(newly_free.mean()))
        self.validation_trace.append(event)
        if not self.target_names:
            self.unknown_points=np.empty((0,3))
            event.update(result='target_geometry_unresolved',wall_s=time.monotonic()-start)
            return None
        unknown_options=[]
        candidates=self.eligible_candidates()[:self.candidate_limit if self.recovery else 1]
        for rank,candidate in enumerate(candidates):
            if time.monotonic()-self.search_start>=self.search_wall_limit:break
            prepared,attempts=self.prepare_candidate(candidate)
            item=dict(rank=rank,quality=candidate['quality'],voxel=list(candidate['voxel_index']),
                pose=candidate['grasp'].pose.as_matrix().tolist(),attempts=attempts)
            event['candidates'].append(item)
            ready=prepared is not None and prepared['evidence']['free_fraction']>=self.minimum_corridor_free
            if ready:
                self.policy.best_grasp=candidate['grasp']
                event.update(result='ready',selected_rank=rank,wall_s=time.monotonic()-start)
                return prepared
            reasons=[a['reason'] for a in attempts]
            if prepared is not None:
                unknown_options.append(prepared)
                self.blocked_until[self.candidate_key(candidate)]=len(self.policy.views)+8
            else:self.blocked_until[self.candidate_key(candidate)]=len(self.policy.views)+12
            item['feedback']='observe_unknown_corridor' if prepared is not None else 'try_other_candidate_or_configuration'
        if unknown_options:
            choice=max(unknown_options,key=lambda p:p['evidence']['free_fraction'])
            self.unknown_points=choice['unknown']
            event.update(result='observe_unknown_corridor',unknown_points=self.unknown_points.tolist(),
                         best_free_fraction=choice['evidence']['free_fraction'])
        else:
            self.unknown_points=np.empty((0,3))
            event['result']='no_executable_candidate'
        event['wall_s']=time.monotonic()-start
        return None

    def search_prepared_grasp(self,bbox):
        self.view_sphere=ViewHalfSphere(bbox,self.min_z_dist)
        self.policy.activate(bbox,self.view_sphere)
        self.fixed_route = None
        self.defer_grasp = getattr(self, 'observation_protocol', None) == 'fixed_full'
        self.search_start=time.monotonic();self.last_depth_stamp=None
        self.phase_callback('observation')
        try:
            self.observe('initial')
            while not rospy.is_shutdown():
                if self.stop_reason:
                    reason=self.stop_reason
                    if reason in ('quality_history_stable','maximum_observations') and self.eligible_candidates():
                        prepared=self.validate_candidates()
                        if prepared is not None:
                            self.stop_reason=('stable_grasp_for_author_execution'
                                if prepared.get('execution_profile')=='activegrasp'
                                else 'executable_grasp_found')
                            return prepared
                        if self.validation_terminal_reason:
                            if self.begin_candidate_recovery(reason):continue
                            self.stop_reason=self.validation_terminal_reason
                            return None
                        if not self.recovery:
                            self.stop_reason='single_candidate_rejected';return None
                        self.feedback_trace.append(dict(frame=len(self.policy.views),
                            action=self.validation_trace[-1]['result']))
                        if reason=='maximum_observations':return None
                        self.validation_after=len(self.policy.views)+8
                        self.stop_reason=None
                    else:return None
                if time.monotonic()-self.search_start>=self.search_wall_limit:
                    self.stop_reason='search_wall_limit';return None
                deadline=getattr(self,'candidate_recovery_deadline',None)
                if deadline is not None and time.monotonic()>=deadline:
                    self.stop_reason='candidate_recovery_time_limit';return None
                if getattr(self, 'observation_protocol', None) in ('stationary', 'fixed_full', 'fixed_early'):
                    observation_protocol.step(self)
                    continue
                if (getattr(self, 'observation_protocol', None) == 'voi_g4'
                        and voi_recovery.should_stay_and_confirm(self)):
                    self.phase_callback('observation')
                    rospy.sleep(1.0 / self.policy_rate)
                    self.observe('voi_stay_confirm')
                    self.voi_stay_frames += 1
                    if self.voi_stay_frames == 1:
                        self.feedback_trace.append(dict(action='voi_stay_confirm', frame=len(self.policy.views)))
                    continue
                if len(self.path_decisions)>=self.max_decisions:
                    self.stop_reason='maximum_decisions';return None
                _,pose,q=self.get_state();p=self.policy
                views=p.generate_views(q)
                views=[v for v in views if np.linalg.norm(v.translation-pose.translation)>.025
                       or (v.rotation*pose.rotation.inv()).magnitude()>.12]
                if not views:self.stop_reason='no_distinct_ik_view';return None
                if getattr(self, 'observation_protocol', None) in ('random_nbv', 'lazy_g4', 'voi_g4'):
                    from .random_nbv import plan_random_view
                    if self.observation_protocol == 'voi_g4':
                        from .voi_view_selector import voi_view_order
                        order, objective = voi_view_order(self, views, q)
                        trajectories, row = plan_random_view(self, views, q, order, objective)
                    elif self.observation_protocol == 'lazy_g4':
                        from .lazy_contact_view import cheap_view_order
                        scoring_start = time.perf_counter()
                        geometry, task, _ = p.gains(views)
                        gain = task if p.weighted else geometry
                        corridor = corridor_view_gains(p, views, self.unknown_points) if self.recovery else None
                        order, objective = cheap_view_order(pose.translation, [v.translation for v in views], gain, corridor)
                        objective['order_wall_s'] = time.perf_counter() - scoring_start
                        trajectories, row = plan_random_view(self, views, q, order, objective)
                    else:
                        trajectories, row = plan_random_view(self, views, q)
                    chosen = row['chosen']
                    now = time.monotonic()
                    if now >= self.search_start + self.search_wall_limit:
                        self.path_decisions.append(row)
                        self.stop_reason = 'search_wall_limit'
                        return None
                    if deadline is not None and now >= deadline:
                        self.path_decisions.append(row)
                        self.stop_reason = 'candidate_recovery_time_limit'
                        return None
                else:
                    external = getattr(self, 'observation_protocol', None) == 'gcn'
                    if external:
                        gains, field = self.gcn_ranker.score(p, views)
                        if gains is None:
                            self.feedback_trace.append(dict(frame=len(p.views), gcn=field))
                            self.stop_reason = 'gcn_no_rankable_field'
                            return None
                        geometry = corridor = np.zeros(len(views))
                        task = gains
                    else:
                        geometry,task,field=p.gains(views)
                        base_gain=task if p.weighted else geometry
                        corridor=corridor_view_gains(p,views,self.unknown_points) if self.recovery else np.zeros(len(views))
                        gains=np.asarray(base_gain,float)
                        if corridor.sum()>0:
                            gains=.5*gains/max(gains.sum(),1e-12)+.5*corridor/corridor.sum()
                    self.phase_callback('view_planning')
                    map_log=self.refresh_observed_scene()
                    trajectories,paths=self.plan_ranked_views(views,q,gains)
                    deadline=getattr(self,'candidate_recovery_deadline',None)
                    if deadline is not None and time.monotonic()>=deadline:
                        self.stop_reason='candidate_recovery_time_limit';return None
                    if external:
                        information_log = dict(method='gcngrasp_vp_shared_views')
                    else:
                        gains,information_log=self.information_for_paths(views,paths,gains,geometry,field)
                    scores,chosen,objective_log=self.rank_planned_views(gains,paths)
                    row=dict(decision=len(self.path_decisions),frame=len(p.views),geometry_gains=geometry.tolist(),
                        task_gains=task.tolist(),field=field,paths=paths,chosen=chosen,map=map_log,
                        view_objective=objective_log,
                        path_information=information_log,
                        scores=[float(x) if np.isfinite(x) else None for x in scores],
                        corridor_gains=corridor.tolist(),corridor_recovery_weight=.5 if corridor.sum()>0 else 0.,
                        poses=[v.as_matrix().tolist() for v in views])
                self.path_decisions.append(row)
                if chosen is None:self.stop_reason='no_collision_free_view_path';return None
                p.x_d=views[chosen];self.phase_callback('observation_motion')
                # A rejected but still high-quality candidate must not keep
                # cancelling the recovery view before its destination. Keep
                # integrating online; observation/time caps can still stop it.
                self.await_recovery_arrival=bool(self.recovery and self.validation_trace)
                try:row['execution']=self.execute_observation_path(trajectories[chosen])
                finally:self.await_recovery_arrival=False
                if getattr(self, 'observation_protocol', None) == 'voi_g4':
                    self.voi_moved_since_rejection = True
                    self.voi_stay_frames = 0
                if not self.stop_reason and row['execution'].get('replan_observation'):
                    self.feedback_trace.append(dict(frame=len(p.views),action=row['execution'].get('replan_reason','new_camera_obstacle_replan')))
                    continue
                if not self.stop_reason and not row['execution'].get('success'):
                    self.stop_reason='camera_execution_failed';return None
                if not self.stop_reason:self.observe('arrival')
        finally:
            self.policy.done=True;self.policy.deactivate()

    def run(self):
        self.observation_trace=[];self.path_decisions=[];self.validation_trace=[];self.feedback_trace=[]
        self.executor_log={};self.stop_reason=None;self.blocked_until={};self.validation_after=0
        self.validation_terminal_reason=None
        self.candidate_recovery_deadline=None
        self.await_recovery_arrival=False
        self.unknown_points=np.empty((0,3))
        if getattr(self, 'observation_protocol', None) == 'voi_g4':
            self.voi_blocked_tracks = set()
            self.voi_blocked_approaches = []
            self.voi_recovery_cycles = 0
            self.voi_moved_since_rejection = True
            self.voi_stay_frames = 0
        self.policy.force_generate_next = False
        bbox=self.reset();self.switch_to_joint_trajectory_control()
        with Timer('search_time'):prepared=self.search_prepared_grasp(bbox)
        result=self.stop_reason or 'aborted'
        if prepared is not None:
            self.phase_callback('grasp_execution')
            with Timer('grasp_time'):
                result=(execute_author_candidates(self,prepared)
                    if prepared.get('execution_profile')=='activegrasp'
                    else execute_prepared_author(self,prepared)
                    if prepared.get('execution_profile')=='author_prepared'
                    else self.execute_prepared(prepared))
        return self.collect_info(result)
