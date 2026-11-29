"""Synchronized depth, visible labels, and calibrated robot-camera pose."""
import cv_bridge
import message_filters
import numpy as np
import rospy
import time
import copy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Image
from robot_helpers.ros.conversions import from_pose_msg
from .motion_feedback import MotionCostFeedbackController
from .author_execution import execute_author_grasp


class PartGraspController(MotionCostFeedbackController):
    def run(self):
        self.active_observation_action=None
        return super().run()

    def begin_candidate_recovery(self, reason):
        if not super().begin_candidate_recovery(reason):
            return False
        if getattr(self, 'reasoned_recovery', False):
            from .recovery_observation import choose_recovery
            choose_recovery(self)
        return True

    def eligible_candidates(self):
        candidates=super().eligible_candidates()
        if not getattr(self,'coupled_observation_action',False):return candidates
        from .observation_action import prefer_reference
        return prefer_reference(candidates,getattr(self,'active_observation_action',None))

    def execute_observation_path(self,trajectory):
        if not getattr(self,'coupled_observation_action',False):
            return super().execute_observation_path(trajectory)
        decision=self.path_decisions[-1]
        paired=decision['view_objective'].get('paired_observation_action',{})
        self.active_observation_action=paired.get('selected_pair') if paired.get('applied') else None
        outcome=super().execute_observation_path(trajectory)
        if self.active_observation_action is not None:
            q,_=self.arm.get_state();p=self.policy;tf=p.self_mask.transforms(q)
            actual=np.linalg.inv(tf[p.base_frame])@tf[p.cam_frame]
            predicted=np.asarray(self.active_observation_action['predicted_stop_pose'])
            outcome['paired_stop']=dict(track_id=self.active_observation_action['track_id'],
                predicted_stop_s=self.active_observation_action['predicted_stop_s'],
                actual_stopped_q=np.asarray(q).tolist(),actual_stopped_pose=actual.tolist(),
                camera_translation_error_m=float(np.linalg.norm(actual[:3,3]-predicted[:3,3])),
                stop_reason=self.stop_reason,frame=len(p.views))
        return outcome

    def camera_safety(self):
        from .camera_safety import CameraSafety
        if not hasattr(self,'_camera_safety'):
            self._camera_safety=CameraSafety(getattr(self,'observed_motion_model',None))
        return self._camera_safety

    def refresh_observed_scene(self):
        metadata=super().refresh_observed_scene()
        if not getattr(self,'camera_safety_enabled',True):return metadata
        from moveit_msgs.msg import PlanningScene
        objects,log=self.camera_safety().world_objects(self)
        scene=PlanningScene(is_diff=True);scene.world.collision_objects=objects
        self._apply(scene)
        metadata['camera_surface_map']=log
        return metadata

    def rank_planned_views(self,gains,paths):
        scores,chosen,metadata=super().rank_planned_views(gains,paths)
        if getattr(self,'view_action_lookahead',False):
            from .action_view import rank_with_continuations
            scores,chosen,metadata['action_continuation']=rank_with_continuations(scores,paths)
        if getattr(self,'coupled_observation_action',False):
            from .observation_action import rank_observation_actions
            scores,chosen,metadata['paired_observation_action']=rank_observation_actions(scores,paths,self.motion_objective.weight)
        if not getattr(self,'camera_safety_enabled',True):return scores,chosen,metadata
        safety=self.camera_safety();points=safety.surfaces(self.policy);checks=[]
        while chosen is not None and len(checks)<4:
            check=safety.check(points,[p['q'] for p in paths[chosen]['points']])
            checks.append(dict(view=int(chosen),**check))
            paths[chosen]['camera_safety']=check
            if not check['blocked']:break
            paths[chosen]['feasible']=False
            scores,chosen,metadata=super().rank_planned_views(gains,paths)
            if getattr(self,'view_action_lookahead',False):
                scores,chosen,metadata['action_continuation']=rank_with_continuations(scores,paths)
            if getattr(self,'coupled_observation_action',False):
                scores,chosen,metadata['paired_observation_action']=rank_observation_actions(scores,paths,self.motion_objective.weight)
        if chosen is not None and not any(c['view']==chosen and not c['blocked'] for c in checks):
            chosen=None
        metadata.update(camera_safety_checks=checks,chosen=chosen)
        return scores,chosen,metadata

    def check_observation_remainder(self,trajectory):
        if not getattr(self,'camera_safety_enabled',True):return None
        return self.camera_safety().remaining(self,trajectory)

    def information_for_paths(self,views,paths,gains,geometry,field):
        if getattr(self,'coupled_observation_action',False):
            from .observation_action import preview_observation_actions
            preview=preview_observation_actions(self,gains,paths,geometry,field)
            if paths:paths[0]['observation_action']=preview
            return gains,dict(mode='paired_observation_prefix_and_grasp',paired_preview=preview,
                              additional_scoring_s=preview['wall_s'])
        if getattr(self,'view_action_lookahead',False):
            from .action_view import preview_continuations
            preview=preview_continuations(self,gains,paths)
            if paths:paths[0]['action_preview']=preview
            return gains,dict(mode='endpoint_with_action_continuation',action_preview=preview,
                              additional_scoring_s=preview['wall_s'])
        if not getattr(self,'contact_path_samples',False) or self.policy.focused_context is None:
            return gains,dict(mode='endpoint',additional_scoring_s=0.)
        from .focused_contact import contact_quality,deficit_gain,combine_focused
        from .path_information import sample_path_points
        start=time.monotonic();p=self.policy;c=p.focused_context
        endpoint_scores,endpoint_choice,_=self.rank_planned_views(gains,paths)
        indices=[int(i) for i in np.argsort(-endpoint_scores,kind='stable') if paths[int(i)]['feasible']][:4]
        contacts=np.asarray(field['contact_gains']).copy();details=[]
        timed=getattr(self,'contact_time_discount',False)
        time_progress={}
        for i in indices:
            best=c['qualities'][i].copy();samples=sample_path_points(paths[i],3);logged=[]
            cumulative=c['prior'].copy() if timed else None;progress=[]
            for sample in samples:
                transforms=p.self_mask.transforms(sample['q'])
                pose=np.linalg.inv(transforms[p.base_frame])@transforms[p.cam_frame]
                if sample is paths[i]['points'][-1]:
                    quality=c['qualities'][i]
                    error=float(np.linalg.norm(pose[:3,3]-views[i].translation))
                    if error>.005:raise ValueError(f'Camera path endpoint FK mismatch {error} m')
                else:
                    quality=contact_quality(pose,c['points'],c['normals'],c['scene'],c['target'],c['intrinsic'])
                    best=np.maximum(best,quality)
                    logged.append(dict(t=sample['t'],pose=pose.tolist()))
                if timed:
                    cumulative=np.maximum(cumulative,quality)
                    progress.append(dict(t=sample['t'],contact_gain=deficit_gain(cumulative,c['prior'],c['weights'])))
            contacts[i]=deficit_gain(best,c['prior'],c['weights'])
            if timed:time_progress[i]=progress
            details.append(dict(view=i,intermediate_samples=logged,contact_gain=float(contacts[i])))
        combined=combine_focused(geometry,field['region_gains'],contacts)
        timing_log={}
        if timed:
            from .contact_time import contact_time_costs
            timing_log=contact_time_costs(combined,field['region_gains'],contacts,
                time_progress,paths,self.motion_objective)
            for i,entry in timing_log.items():
                paths[i]['information_equivalent_cost_s']=entry['equivalent_cost_s']
        _,choice,_=self.rank_planned_views(combined,paths)
        without_time=choice
        if timed:
            from .motion_cost import rank_motion_views
            _,without_time,_=rank_motion_views(combined,paths,self.motion_objective)
        return combined,dict(mode='timed_contact_path' if timed else 'shortlisted_contact_path',shortlist_limit=4,
            intermediate_samples_per_path=2,paths=details,endpoint_choice=endpoint_choice,
            chosen=choice,choice_changed=choice!=endpoint_choice,
            endpoint_contact_gains=field['contact_gains'],path_contact_gains=contacts.tolist(),
            time_discount=[dict(view=i,**entry) for i,entry in timing_log.items()],
            choice_without_time_discount=without_time,
            time_discount_choice_changed=bool(timed and choice!=without_time),
            additional_scoring_s=time.monotonic()-start,
            duplicate_contacts_counted_once=True,full_geometry_raycast_added=False)

    def select_author_candidate(self):
        if getattr(self,'observed_motion_selection',False):
            from .observed_motion_selection import select_motion_candidate
            result=select_motion_candidate(self)
            reference=getattr(self,'active_observation_action',None)
            if getattr(self,'coupled_observation_action',False) and reference is not None and self.validation_trace:
                event=self.validation_trace[-1];selected=next((c for c in event['candidates']
                    if c['rank']==event.get('selected_rank')),None)
                from .task_contact_score import observed_quality
                p=self.policy;intr={k:getattr(p.intrinsic,k) for k in ('fx','fy','cx','cy','width','height')}
                measured=observed_quality(np.asarray(reference['contact_points']),np.asarray(reference['contact_normals']),
                    p.camera_frames,p.depth_frames,intr,tolerance=.004)
                event['observation_action_pair']=dict(reference_track_id=reference['track_id'],
                    selected_track_id=selected.get('track_id') if selected else None,
                    reference_executed=bool(selected and selected.get('track_id')==reference['track_id']),
                    predicted_contact_quality=reference['predicted_contact_quality'],measured_contact_quality=measured.tolist(),
                    predicted_stop_s=reference['predicted_stop_s'],
                    full_action_checked_at_actual_stop=True,forced_wait=False,quality_or_part_gates_changed=False)
            if getattr(self.policy,'view_action_feedback',False) and self.validation_trace:
                from .action_view import remember_action_feedback
                remember_action_feedback(self.policy,self.validation_trace[-1])
            return result
        if not getattr(self,'author_planning_feedback',False):return super().select_author_candidate()
        candidates=self.eligible_candidates()[:self.author_candidate_limit]
        event=dict(frame=len(self.policy.views),execution_profile='author_prepared',
            candidates=[],result='no_executable_candidate',full_action_preflight=True,
            collision_policy='author local hull pregrasp; cleared Cartesian map')
        self.validation_trace.append(event)
        self.phase_callback('grasp_validation');started=time.monotonic()
        for rank,candidate in enumerate(candidates):
            if time.monotonic()-self.search_start>=self.search_wall_limit:break
            tick=time.monotonic()
            result=execute_author_grasp(self,candidate['grasp'],prepare_only=True)
            ready=isinstance(result,dict)
            event['candidates'].append(dict(rank=rank,quality=candidate['quality'],
                voxel=list(candidate['voxel_index']),pose=candidate['grasp'].pose.as_matrix().tolist(),
                result='ready' if ready else result,wall_s=time.monotonic()-tick,
                executor=copy.deepcopy(self.executor_log),attempts=[],
                feedback='execute' if ready else 'try_other_candidate_then_resume_observation'))
            if ready:
                self.policy.best_grasp=candidate['grasp']
                event.update(result='ready',selected_rank=rank,wall_s=time.monotonic()-started)
                return dict(result,execution_profile='author_prepared',grasp=candidate['grasp'])
            self.blocked_until[self.candidate_key(candidate)]=len(self.policy.views)+12
        event['wall_s']=time.monotonic()-started
        return None

    def init_camera_stream(self):
        self.cv_bridge=cv_bridge.CvBridge();self.sensor_bundle=None
        self.depth_sub=message_filters.Subscriber(self.depth_topic,Image)
        self.parts_sub=message_filters.Subscriber('/camera/visible_parts',Image)
        self.pose_sub=message_filters.Subscriber('/camera/exposure_pose',PoseStamped)
        self.synchronizer=message_filters.TimeSynchronizer([self.depth_sub,self.parts_sub,self.pose_sub],20)
        self.synchronizer.registerCallback(self.part_sensor_cb)

    def part_sensor_cb(self,depth,parts,pose):
        self.sensor_bundle=(depth,parts,pose)
        self.latest_depth_msg=depth

    def get_state(self):
        if self.sensor_bundle is None:raise RuntimeError('No synchronized annotated camera frame')
        msg,parts,pose=self.sensor_bundle
        self.latest_depth_msg=msg
        self.policy.pending_labels=self.cv_bridge.imgmsg_to_cv2(parts).astype(np.uint16)
        img=self.cv_bridge.imgmsg_to_cv2(msg).astype(np.float32)*.001
        q,_=self.arm.get_state()
        return img,from_pose_msg(pose.pose),q
