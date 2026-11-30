"""Optional point-cloud backend inside the existing active-observation loop."""
import json,os,time
from pathlib import Path
import numpy as np
from robot_helpers.spatial import Transform
from vgn.grasp import ParallelJawGrasp
from .part_policy import PartTaskPolicy
from .graspgen_client import GraspGenClient
from .graspgen_geometry import CandidateMemory,contact_evidence,to_vgn_pose,author_postprocessed_pose,stable_near_best
from .task_contact_score import contact_utilities,combine_information
from .contact_imagination import hypothesize_contacts
from .finger_contact_geometry import FingerContactGeometry
from .support_grasp_cost import SupportGraspCost,estimate_support
from .known_environment import parse_known_table


class GraspGenPartPolicy(PartTaskPolicy):
    backend='vgn'
    information_mode='region'
    worker=None

    def configure_backend(self,backend='vgn',information='region',seed=17000):
        if backend not in ('vgn','diffusion','part_obb'):raise ValueError(backend)
        if information not in ('geometry','region','contacts','verify','focused'):raise ValueError(information)
        self.backend=backend;self.information_mode=information;self.backend_seed=seed
        if backend!='vgn' and self.worker is None:self.worker=GraspGenClient()

    def activate(self,bbox,view_sphere):
        self.backend_trace=[];self.last_allowed_count=0
        self.evidence_ready_ids=set()
        self.speculative_poses=np.empty((0,4,4));self.speculative_scores=np.empty(0)
        self.support_height=None;self.support_info=None;self.support_cost_cache={}
        self.observed_sweep_cache={}
        # Supplied table calibration replaces depth estimation. Additional
        # scoring/proposal experiments have independent, default-off switches.
        if getattr(self,'known_table_prior',None) is not None:
            table=parse_known_table(self.known_table_prior,self.base_frame)
            self.support_height=table['height_m']
            self.support_info=dict(source='supplied_known_table',height_m=self.support_height,
                known_table=table,estimator_used=False,unknown_space_marked_free=False)
        surface_preference=getattr(self,'support_surface_preference',False)
        if surface_preference and not getattr(self,'known_table_prior',None):
            raise ValueError('Surface preference requires a supplied known support plane')
        self.support_model=(SupportGraspCost(palm_tolerance=0.,finger_tolerance=0.) if surface_preference
            else SupportGraspCost()) if getattr(self,'support_cost_weight',0)>0 else None
        self.memory=CandidateMemory(window=self.T,threshold=.8,capacity=64,
            accelerated=getattr(self,'fast_contacts',False),
            direction_reserve=8 if getattr(self,'direction_diversity',False) else 0,
            priority_fn=self.candidate_priority if self.support_model is not None else None)
        self.focused_context=None
        self.view_rejected_tracks=set();self.view_terminal_cache={}
        self.finger_geometry=(FingerContactGeometry() if getattr(self,'finger_contact_guard',False)
                              and self.backend!='vgn' else None)
        super().activate(bbox,view_sphere)

    def integrate(self,img,x,q):
        if self.support_model is not None and self.support_info is None:
            intr={k:getattr(self.intrinsic,k) for k in ('fx','fy','cx','cy')}
            self.support_height,self.support_info=estimate_support(img,self.pending_labels,x.as_matrix(),
                intr,self.bbox.min,self.bbox.max)
        super().integrate(img,x,q)

    def candidate_priority(self,pose,score):
        key=pose.tobytes()
        if key not in self.support_cost_cache:
            self.support_cost_cache[key]=self.support_model.evaluate(pose,self.support_height)
        return float(score-self.support_cost_weight*self.support_cost_cache[key][0]
            -getattr(self,'observed_sweep_weight',0.)*self.observed_sweep_cache.get(key,(0.,0))[0])

    def should_generate(self, frame, allowed_count):
        if getattr(self, 'force_generate_next', False):
            if allowed_count > self.recovery_start_allowed_count or self.recovery_arrival:
                self.force_generate_next = False
            return True
        return frame == 1 or (frame-1) % 4 == 0 or (allowed_count >= 12 and self.last_allowed_count < 12)

    def filter_grasps(self,out,q):
        if self.backend=='vgn':return super().filter_grasps(out,q)
        start=time.perf_counter();self.latest_prediction=out
        self.region_mask=np.ones_like(out.qual,dtype=bool) # VGN is a shadow audit only.
        points,labels=self.part_map.points,self.part_map.labels
        frame=len(self.views);allowed_count=int(np.isin(labels,self.region_task.allowed_parts).sum())
        event=dict(frame=frame,backend=self.backend,visible_target_points=len(points),
                   observed_allowed_points=allowed_count,vgn_is_shadow_only=True)
        if len(points)>=32:
            generate=self.should_generate(frame, allowed_count)
            old=np.array([r['pose'] for r in self.memory.records]).reshape(-1,4,4)
            extra={}
            if getattr(self,'table_refinement',False) or getattr(self,'contact_refinement',False):
                # Fixed robot geometry, expressed in GraspGen's hand frame.
                from scipy.spatial.transform import Rotation
                rotate=Rotation.from_euler('z',-90,degrees=True).as_matrix()
                extra=dict(table_refinement=getattr(self,'table_refinement',False),
                    contact_refinement=getattr(self,'contact_refinement',False),table_height=self.support_height,
                    palm_vertices=self.support_model.palm@rotate.T,
                    finger_vertices=self.support_model.fingers@rotate.T)
            result=self.worker.predict(points=points,labels=labels,allowed=self.region_task.allowed_parts,
                old_poses=old,mode=self.backend,generate=generate,seed=self.backend_seed+frame,**extra)
            event['table_refinement_candidates']=sum(s.startswith('table_') for s in result.get('sources',[]))
            event['contact_refinement_candidates']=sum(s=='observed_contact_refined' for s in result.get('sources',[]))
            evidence_fn=contact_evidence
            if getattr(self,'fast_contacts',False):
                from .fast_contact import fast_contact_evidence
                evidence_fn=fast_contact_evidence
            evidence_start=time.perf_counter()
            old_evidence=evidence_fn(points,labels,old,self.region_task.allowed_parts)
            new_evidence=evidence_fn(points,labels,result['poses'],self.region_task.allowed_parts)
            event['pad_evidence_s']=time.perf_counter()-evidence_start
            guard_start=time.perf_counter()
            if self.finger_geometry is not None:
                veto=self.finger_geometry.veto_known_forbidden
                if getattr(self,'fast_contacts',False):
                    from .fast_contact import fast_finger_veto
                    veto=lambda *args:fast_finger_veto(self.finger_geometry,*args)
                old_rejected=veto(points,labels,old,old_evidence,self.region_task.allowed_parts)
                new_rejected=veto(points,labels,result['poses'],new_evidence,self.region_task.allowed_parts)
                event.update(old_known_forbidden_finger_contacts=old_rejected,
                             new_known_forbidden_finger_contacts=new_rejected)
            event['finger_guard_s']=time.perf_counter()-guard_start
            if getattr(self,'observed_sweep_weight',0.)>0:
                tick=time.perf_counter()
                if self.support_height is None:
                    raise ValueError('Observed sweep score requires a table height')
                cloud=np.asarray(self.world_tsdf.get_scene_cloud().points)+self.world_origin
                cloud=cloud[cloud[:,2]>self.support_height+.005]
                relevant=np.asarray([e['compatible'] and s>=.4
                    for e,s in zip(new_evidence,result['scores'])],dtype=bool)
                poses=np.concatenate([old,result['poses'][relevant]])
                costs,counts=self.observed_sweep_model.evaluate(cloud,poses)
                self.observed_sweep_cache={pose.tobytes():(float(cost),int(n))
                    for pose,cost,n in zip(poses,costs,counts)}
                event['observed_sweep']=dict(points=len(cloud),poses=len(poses),
                    weight=self.observed_sweep_weight,wall_s=time.perf_counter()-tick,
                    previous_fused_frame=frame-1,no_hard_rejection=True,
                    poses_with_observed_interference=int(np.count_nonzero(counts)))
            pool_start=time.perf_counter()
            self.memory.update(result['old_scores'],old_evidence,result['poses'],result['scores'],new_evidence)
            sources={pose.tobytes():source for pose,source in zip(result['poses'],result.get('sources',[]))}
            for record in self.memory.records:
                record.setdefault('source',sources.get(record['pose'].tobytes(),'unrecorded'))
            event['candidate_pool_s']=time.perf_counter()-pool_start
            if self.information_mode=='verify' and generate:
                # These poses never enter the execution pool without the same
                # real bilateral evidence and 12-frame history as other arms.
                order=np.argsort(-result['scores'],kind='stable')[:384]
                self.speculative_poses=result['poses'][order].copy()
                self.speculative_scores=result['scores'][order].copy()
            event.update(generated=len(result['poses']),new_compatible=sum(e['compatible'] for e in new_evidence),
                inference_s=result['elapsed_s'],generate=generate,
                max_new_score=float(result['scores'].max()) if len(result['scores']) else None)
        self.last_allowed_count=allowed_count
        candidates=[]
        best_stopping=getattr(self,'support_best_stable',False)
        ordered=sorted(self.memory.records,key=(
            (lambda r:(-r['priority'],not self.memory.stable(r))) if best_stopping
            else (lambda r:(not self.memory.stable(r),-r['priority']))))
        if getattr(self,'direction_diversity',False):
            from .direction_diversity import diverse_order
            order=diverse_order([r['pose'] for r in ordered],[r['priority'] for r in ordered])
            ordered=[ordered[i] for i in order]
        considered=0;self.evidence_ready_ids=set();readiness=[]
        voi = getattr(self, 'voi_mode', False)
        considered_limit, pool_limit = (24, 12) if voi else (16, 8)
        for row in ordered:
            if row['score']<.8 or not row['evidence']['compatible']:continue
            pose=Transform.from_matrix(to_vgn_pose(row['pose']))
            tip=pose.apply([0,0,.05])
            angle=np.rad2deg(np.arccos(np.clip(-pose.rotation.as_matrix()[2,2],-1,1)))
            if not self.bbox.is_inside(tip) or not self.compatible(angle):continue
            considered+=1
            # Match BOTH author operations, including its camera-forward flip.
            processed=Transform.from_matrix(author_postprocessed_pose(pose.as_matrix()))
            if (self.solve_ee_ik(q,processed*self.T_grasp_ee) is None or
                self.solve_ee_ik(q,processed*Transform.t_[0,0,-.06]*self.T_grasp_ee) is None):
                if considered>=considered_limit:break
                continue
            grasp=ParallelJawGrasp(pose,row['evidence']['width'])
            early_ready=False;endpoint_blocked=False
            contact_ready = getattr(self, 'contact_readiness_enabled', False)
            if contact_ready or getattr(self, 'voi_early_stop', False) or getattr(self, 'voi_mode', False):
                from .candidate_readiness import observed_readiness,nominal_table_conflict
                endpoint_blocked=nominal_table_conflict(row['pose'],self.support_model,self.known_table_prior)
                if endpoint_blocked:
                    readiness.append(dict(track_id=int(row['id']),ready=False,
                        history_frames=len(row['history']),reason='known_hand_goal_below_table'))
                elif contact_ready and not self.memory.stable(row) and not getattr(self, 'voi_early_stop', False):
                    check=observed_readiness(points,labels,row,self.region_task.allowed_parts,self.finger_geometry)
                    readiness.append(dict(track_id=int(row['id']),**check))
                    early_ready=check['ready']
                    if early_ready:self.evidence_ready_ids.add(row['id'])
            key=tuple(np.rint(self.T_task_base.apply(pose.translation)/self.tsdf.voxel_size).astype(int))
            candidates.append(dict(grasp=grasp,quality=row['score'],voxel_index=key,
                                   priority=row['priority'],track_id=row['id'],history_stable=self.memory.stable(row),
                                   evidence_ready=early_ready,known_endpoint_blocked=endpoint_blocked))
            if len(candidates)>=pool_limit or (voi and considered>=considered_limit):break
        if getattr(self, 'voi_early_stop', False):
            from .voi_recovery import voi_readiness
            records = {row['id']: row for row in ordered}
            unstable = sorted((c for c in candidates if not c['history_stable'] and c['quality'] >= .84),
                              key=lambda c: -c['priority'])
            for candidate in unstable[:3]:
                track = candidate['track_id']
                check = voi_readiness(self, records[track], candidate['known_endpoint_blocked'])
                candidate['voi_ready'] = candidate['evidence_ready'] = check['ready']
                readiness.append(dict(track_id=track, **check))
                if check['ready']:
                    self.evidence_ready_ids.add(track)
        self.candidates=candidates;self.candidate_count=len(candidates)
        compatible_scores=[r['score'] for r in self.memory.records if r['evidence']['compatible']]
        metadata=dict(hypotheses=len(self.memory.records),compatible=len(compatible_scores),
            max_compatible_quality=max(compatible_scores,default=None),
            compatible_above_author_threshold=None,backend_quality_threshold=.8,
            stable_pose_tracks=sum(self.memory.stable(r) for r in self.memory.records))
        event.update(metadata,wall_s=time.perf_counter()-start,ik_considered=considered,
            contact_readiness=readiness,
            support_estimate=self.support_info,support_cost_weight=getattr(self,'support_cost_weight',0),
            near_best_stable_gap=.02 if best_stopping else None,
            best_ik_candidate_priority=max((c['priority'] for c in candidates),default=None),
            tracks=[dict(id=r['id'],source=r.get('source','unrecorded'),score=r['score'],history=r['history'],
                         priority=r['priority'],support_geometry=self.support_cost_cache.get(r['pose'].tobytes(),(0,None))[1],
                         observed_sweep_points=self.observed_sweep_cache.get(r['pose'].tobytes(),(0.,0))[1],
                         stable=self.memory.stable(r),compatible=r['evidence']['compatible'],
                         pose=r['pose'].tolist(),labels=r['evidence']['labels']) for r in self.memory.records])
        self.backend_trace.append(event)
        self.pool_trace.append(dict(frame=frame,task=self.task,retained_candidates=len(candidates),
            part_filter=metadata,candidate_qualities=[c['quality'] for c in candidates]))
        self.semantic_trace[-1].update(metadata)
        return [c['grasp'] for c in candidates],[c['priority'] for c in candidates]

    def stable_candidates(self):
        if self.backend=='vgn':return super().stable_candidates()
        voi = getattr(self, 'voi_early_stop', False)
        allow_ready = voi or getattr(self, 'contact_readiness_enabled', False)
        gap = .02 if getattr(self, 'support_best_stable', False) else None
        late_voi = getattr(self, 'voi_mode', False) and len(self.views) >= 22
        pool = self.candidates
        if getattr(self, 'voi_mode', False) and not late_voi:
            pool = [c for c in pool if not c.get('known_endpoint_blocked', False)]
        return stable_near_best(pool, gap, allow_evidence_ready=allow_ready,
                                allow_blocked_history=late_voi)

    def gains(self,views,tracks=None,shadow_weights=None):
        geometry,regional,field=super().gains(views, shadow_weights)
        self.weighted=self.information_mode!='geometry'
        self.focused_context=None
        if self.information_mode=='focused' and self.backend!='vgn':
            return self.focused_gains(views,geometry,regional,field,tracks)
        if self.information_mode=='verify' and self.backend!='vgn':
            return self.verification_gains(views,geometry,regional,field)
        if self.information_mode!='contacts' or self.backend=='vgn':return geometry,regional,field
        tracks=sorted([r for r in self.memory.records if r['evidence']['compatible']],key=lambda r:-r['score'])[:24]
        if not tracks:
            field['contact_fallback']='no_observed_contact_hypothesis'
            return geometry,regional,field
        points=np.concatenate([r['evidence']['points'] for r in tracks])
        # Extremum order is negative/positive closing axis; normals point out.
        normals=np.concatenate([np.stack([-r['pose'][:3,0],r['pose'][:3,0]]) for r in tracks])
        weights=np.repeat([r['score'] for r in tracks],2);weights/=weights.sum()
        hypothesis=dict(points=points,normals=normals,weights=weights,grasp_count=len(tracks),raw_compatible_count=len(tracks))
        cloud=self.world_tsdf.get_scene_cloud().voxel_down_sample(.01)
        cloud=np.asarray(cloud.points)+self.world_origin
        intr={k:getattr(self.intrinsic,k) for k in ('fx','fy','cx','cy','width','height')}
        gain,metadata=contact_utilities(hypothesis,[v.as_matrix() for v in views],cloud,
                                      self.camera_frames,self.depth_frames,intr)
        # Maintain 20% geometry; split the task share between region and
        # actual candidate contact improvement. Zero contact gain falls back.
        if gain.sum()>1e-9:
            rg=np.asarray(field['region_gains']);task=.5*rg/max(rg.sum(),1e-12)+.5*gain/gain.sum()
            combined=combine_information(geometry,task,.8)
        else:combined=regional
        field.update(method='observed_region_and_candidate_contacts',contact_gains=gain.tolist(),
                     contact_field=metadata,contact_fraction_of_task=.5,
                     combined_scores=combined.tolist(),no_imagined_geometry=True)
        return geometry,combined,field

    def focused_gains(self,views,geometry,regional,field,tracks=None):
        from .focused_contact import focused_utilities,combine_focused
        if tracks is None:
            tracks = [r for r in self.memory.records if r['evidence']['compatible']]
        tracks = sorted(tracks, key=lambda r:-r['priority'])
        if getattr(self,'view_action_feedback',False):
            from .action_view import sensing_tracks
            tracks,field['action_reference_filter']=sensing_tracks(self,tracks)
        tracks=tracks[:12]
        if not tracks:
            field['contact_fallback']='no_observed_contact_hypothesis'
            return geometry,regional,field
        cloud=np.asarray(self.world_tsdf.get_scene_cloud().voxel_down_sample(.01).points)+self.world_origin
        intr={k:getattr(self.intrinsic,k) for k in ('fx','fy','cx','cy','width','height')}
        gain,metadata,self.focused_context=focused_utilities(tracks,[v.as_matrix() for v in views],
            cloud,self.part_map.points,self.camera_frames,self.depth_frames,intr,
            reuse_view_evidence=getattr(self,'reuse_view_evidence',False))
        combined=combine_focused(geometry,field['region_gains'],gain)
        field.update(method='observed_scale_and_weak_contact_evidence',contact_gains=gain.tolist(),
            contact_field=metadata,contact_fraction_of_task=.5,combined_scores=combined.tolist(),
            no_imagined_geometry=True)
        return geometry,combined,field

    def verification_gains(self,views,geometry,regional,field):
        intr={k:getattr(self.intrinsic,k) for k in ('fx','fy','cx','cy','width','height')}
        hypothesis,metadata=hypothesize_contacts(self.part_map.points,self.part_map.labels,
            self.speculative_poses,self.speculative_scores,self.region_task.allowed_parts,
            self.camera_frames,self.depth_frames,intr)
        cloud=self.world_tsdf.get_scene_cloud().voxel_down_sample(.01)
        cloud=np.asarray(cloud.points)+self.world_origin
        gain,visibility=contact_utilities(hypothesis,[v.as_matrix() for v in views],cloud,
            self.camera_frames,self.depth_frames,intr)
        if gain.sum()>1e-9:
            rg=np.asarray(field['region_gains'])
            task=.5*rg/max(rg.sum(),1e-12)+.5*gain/gain.sum()
            combined=combine_information(geometry,task,.8)
        else:combined=regional
        field.update(method='speculative_contact_verification',imagination=metadata,
            verification=visibility,verification_gains=gain.tolist(),
            combined_scores=combined.tolist(),predictions_added_to_map=False,
            speculative_points_can_authorize_execution=False,
            fallback='part_region_when_no_unknown_contact_hypothesis' if gain.sum()<=1e-9 else None)
        return geometry,combined,field

    def deactivate(self):
        super().deactivate()
        out=Path(os.environ['BASELINE_OUTPUT']);previous=out/'trial_records.json'
        trial=1+(len(json.loads(previous.read_text())) if previous.exists() else 0)
        (out/f'backend_trace_{trial:02d}.json').write_text(json.dumps(self.backend_trace,indent=2)+'\n')
