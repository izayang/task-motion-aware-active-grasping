"""Pair a measured grasp hypothesis with an informative prefix of a view path.

Predictions rank observation actions; they never approve a grasp or delay an
already eligible better grasp. The actual stopped state is checked by the
unchanged full-action executor. No scene truth or future depth is consulted.
"""
import time
from pathlib import Path
from xml.etree import ElementTree as ET
import numpy as np
from .action_view import continuation_seconds
from .focused_contact import contact_quality,deficit_gain,observed_view_matches
from .task_contact_score import observed_quality
from .graspgen_geometry import to_vgn_pose,author_postprocessed_pose
from .motion_cost import rank_motion_views
from .path_information import bounded_rear_indices


def projected_history_delay(row,window,threshold,frame_seconds):
    """Predict stability assuming the CURRENT score persists; not a new gate."""
    history=list(row['history'])[-window:]
    for n in range(window+1):
        if len(history)==window and min(history)>0 and np.mean(history)>threshold:
            return n*frame_seconds
        history=(history+[row['score']])[-window:]
    return None


def prefix_samples(path,horizon):
    """Existing timed waypoints near half and all of the predicted stop time."""
    points=path['points'];times=np.asarray([s['t'] for s in points])
    stop=min(float(horizon),times[-1])
    indices=sorted({min(int(np.searchsorted(times,t)),len(times)-1) for t in (stop/2,stop)})
    return [points[i] for i in indices]


def prefer_reference(candidates,reference,gap=.02):
    """Tie preference only inside the currently eligible, near-best set."""
    if not candidates or reference is None:return candidates
    best=max(c.get('priority',c['quality']) for c in candidates)
    found=next((c for c in candidates if c.get('track_id')==reference['track_id']
                and c.get('priority',c['quality'])>=best-gap),None)
    if found is None:return candidates
    return [found]+[c for c in candidates if c is not found]


def preview_observation_actions(controller,gains,paths,geometry,field,budget_s=.25):
    """Three existing paths × three fixed grasp tracks × two prefix samples.

    Each pair has its own predicted stop state and continuation cost. Unlike
    endpoint lookahead, evidence and continuation refer to the same grasp.
    Unresolved IK/insufficient gain retains the baseline, rather than proving
    a grasp impossible. Full camera paths still undergo normal safety checks.
    """
    from robot_helpers.spatial import Transform
    start=time.monotonic();deadline=start+budget_s;p=controller.policy;c=p.focused_context
    baseline,chosen,_=rank_motion_views(gains,paths,controller.motion_objective)
    order=[int(i) for i in np.argsort(-baseline,kind='stable') if np.isfinite(baseline[i])][:3]
    meta=dict(mode='paired_observation_prefix_and_grasp',budget_s=budget_s,baseline_choice=chosen,
              views=order,pairs=[],probes=[],geometry=np.asarray(geometry).tolist(),
              region=field.get('region_gains',[]),prefix_fields={},
              changes_quality_or_part_gates=False,predicts_success_probability=False,
              observation_execution='unchanged continuous sensing; no forced waiting or forced closure')
    def finish():
        meta.update(wall_s=time.monotonic()-start,budget_exhausted=time.monotonic()>=deadline)
        return meta
    if c is None or not order or 'contact_field' not in field:
        meta['fallback']='no_observed_contact_reference';return finish()
    byid={r['id']:r for r in p.memory.records}
    # Forecast the SAME near-best IK-feasible pool that can actually stop the
    # loop, rather than choosing a promising but much later sensing reference.
    candidates=[x for x in p.candidates if x['track_id'] in byid and
        len(p.views)>=controller.blocked_until.get(controller.candidate_key(x),0)]
    best=max((x['priority'] for x in candidates),default=np.inf)
    tracks=[byid[x['track_id']] for x in candidates if x['priority']>=best-.02
            and byid[x['track_id']]['evidence']['compatible']]
    frame_seconds=max(1./controller.policy_rate,float(np.median([b['wall_s'] for b in p.backend_trace[-5:]])))
    delays={r['id']:projected_history_delay(r,p.memory.window,p.memory.threshold,frame_seconds) for r in tracks}
    tracks=[r for r in tracks if delays[r['id']] is not None]
    first=min((delays[r['id']] for r in tracks),default=None)
    if first is None:meta['fallback']='no_current_near_best_stop_forecast';return finish()
    tracks=[r for r in tracks if delays[r['id']]<=first+1e-9]
    if getattr(p,'view_action_feedback',False):
        from .action_view import sensing_tracks
        tracks,meta['reference_filter']=sensing_tracks(p,tracks)
    if not tracks:meta['fallback']='earliest_stop_references_filtered';return finish()
    from .direction_diversity import diverse_order
    selected=diverse_order([r['pose'] for r in tracks],[r['priority'] for r in tracks])[:3]
    tracks=[tracks[i] for i in selected]
    horizon=max(first,frame_seconds*max(1,controller.validation_after-len(p.views)))
    waits_for_endpoint=bool(controller.recovery and controller.validation_trace and
                            getattr(controller,'candidate_recovery_deadline',None) is None)
    meta.update(estimated_frame_s=frame_seconds,earliest_near_best_delay_s=first,
        predicted_stop_horizon_s=horizon,waits_for_recovery_endpoint=waits_for_endpoint)
    if not hasattr(controller,'_view_joint_velocities'):
        tree=ET.parse(Path(__file__).resolve().parents[2]/'assets/franka/panda_arm_hand.urdf').getroot()
        controller._view_joint_velocities=np.array([float(tree.find(f"joint[@name='panda_joint{i}']/limit").get('velocity')) for i in range(1,8)])
    cloud=np.asarray(p.world_tsdf.get_scene_cloud().voxel_down_sample(.01).points)+p.world_origin
    cloud=cloud[cloud[:,2]>p.support_height+.005]
    samples={};quality={};poses={}
    # Only six contact points need ray tests, not a new dense reconstruction.
    points=np.concatenate([r['evidence']['points'] for r in tracks])
    normals=np.concatenate([np.stack([-r['pose'][:3,0],r['pose'][:3,0]]) for r in tracks])
    prior=observed_quality(points,normals,p.camera_frames,p.depth_frames,c['intrinsic'],tolerance=.004)
    from scipy.spatial import cKDTree
    allowed=p.part_map.allowed_points(p.region_task);tree=cKDTree(allowed) if len(allowed) else None
    grid=-1+2*p.tsdf.get_grid()
    for v in order:
        if time.monotonic()>=deadline:break
        stop=max(horizon,paths[v]['duration_s']) if waits_for_endpoint else horizon
        if stop>paths[v]['duration_s']+frame_seconds:continue
        samples[v]=prefix_samples(paths[v],stop);quality[v]=[];poses[v]=[]
        for s in samples[v]:
            transforms=p.self_mask.transforms(s['q'])
            pose=np.linalg.inv(transforms[p.base_frame])@transforms[p.cam_frame]
            poses[v].append(pose)
            q=contact_quality(pose,points,normals,c['scene'],c['target'],c['intrinsic'])
            if getattr(p,'reuse_view_evidence',False) and observed_view_matches([pose],p.camera_frames)[0]:
                q=np.minimum(q,prior)
            quality[v].append(q)
        # All information terms refer to the SAME prefix endpoint. Do not
        # credit geometry or task-region information from the unexecuted suffix.
        ids=bounded_rear_indices(p,Transform.from_matrix(poses[v][-1]),grid)
        xyz=p.T_base_task.apply(ids*p.tsdf.voxel_size)
        region=float(np.exp(-.5*(tree.query(xyz)[0]/field['region_sigma_m'])**2).sum()) if tree is not None and len(xyz) else 0.
        meta['prefix_fields'][v]=dict(geometry=len(ids),region=region)
    for j,r in enumerate(tracks):
        target=Transform.from_matrix(author_postprocessed_pose(to_vgn_pose(r['pose'])))*p.T_grasp_ee
        pre=target*Transform.t_[0,0,-.06]
        delay=delays[r['id']]
        for v in order:
            if deadline-time.monotonic()<.015 or v not in quality:break
            after=np.maximum(prior[2*j:2*j+2],np.asarray(quality[v])[:,2*j:2*j+2].max(axis=0))
            gain=deficit_gain(after,prior[2*j:2*j+2],np.ones(1))
            stop=dict(index=len(samples[v])-1,gain=gain,predicted_contact_quality=after.tolist())
            probe=dict(view=v,track_id=int(r['id']),history_delay_s=delay)
            meta['probes'].append(probe)
            s=samples[v][stop['index']];q=np.asarray(s['q'])
            qpre=p.solve_ee_ik(q,pre);qgoal=None if qpre is None else p.solve_ee_ik(qpre,target)
            if qgoal is None:probe['result']='continuation_ik_unresolved';continue
            qpre,qgoal=np.asarray(qpre),np.asarray(qgoal);arm=table=0
            # Cheap route/state risk proxy; it is not a replacement for planning.
            for state in ((q+qpre)/2,qpre,(qpre+qgoal)/2,qgoal):
                n,depths=controller.action_feasibility_model.state(cloud,state,p.known_table_prior)
                arm=max(arm,n);table=max(table,max((d/(.012 if 'finger' in name else .008) for name,d in depths.items()),default=0.))
            continuation=continuation_seconds(q,qpre,qgoal,controller._view_joint_velocities)
            risk=2.*min(1.,max(arm/8.,max(0.,table-.25)))
            pair=dict(view=v,track_id=int(r['id']),grasp_pose=r['pose'].tolist(),
                contact_points=points[2*j:2*j+2].tolist(),contact_normals=normals[2*j:2*j+2].tolist(),
                prior_contact_quality=prior[2*j:2*j+2].tolist(),predicted_stop_q=q.tolist(),
                predicted_stop_pose=poses[v][stop['index']].tolist(),predicted_stop_s=float(max(s['t'],horizon)),
                full_camera_path_s=float(paths[v]['duration_s']),history_delay_s=delay,
                continuation_lower_bound_s=continuation,soft_interference_s=risk,
                total_cost_s=float(max(s['t'],horizon)+continuation+risk),
                utility=float(max(r['priority'],0.)**2*(1.+stop['gain'])),**stop)
            meta['pairs'].append(pair);probe['result']='estimated'
    return finish()


def rank_observation_actions(scores,paths,cost_weight=.25):
    """Joint ranking on the compared shortlist; keep unresolved baseline intact."""
    scores=np.asarray(scores).copy()
    original=int(np.argmax(scores)) if np.isfinite(scores).any() else None
    meta=next((p.get('observation_action') for p in paths if 'observation_action' in p),None)
    log=dict(applied=False,baseline_choice=original)
    if original is None or not meta:return scores,original,log
    pairs=[p for p in meta['pairs'] if np.isfinite(scores[p['view']])]
    indices=sorted({p['view'] for p in pairs})
    if original not in indices or len(indices)<2:
        log['reason']='insufficient_comparable_pairs';return scores,original,log
    geom=np.array(meta['geometry']);region=np.array(meta['region'])
    for i,values in meta.get('prefix_fields',{}).items():
        geom[int(i)]=values['geometry'];region[int(i)]=values['region']
    noncontact=.2*geom/max(geom[indices].sum(),1e-12)+.4*region/max(region[indices].sum(),1e-12)
    gain_norm=sum(max(p['utility'] for p in pairs if p['view']==i) for i in indices)
    cost_norm=max(sum(min(p['total_cost_s'] for p in pairs if p['view']==i) for i in indices),1e-12)
    ranked=np.full_like(scores,-np.inf);chosen_pairs={}
    for pair in pairs:
        i=pair['view'];value=noncontact[i]+.4*pair['utility']/max(gain_norm,1e-12)-cost_weight*pair['total_cost_s']/cost_norm
        if value>ranked[i]:ranked[i]=value;chosen_pairs[i]=pair
    chosen=int(np.argmax(ranked));log.update(applied=True,chosen=chosen,changed=chosen!=original,
        selected_pair=chosen_pairs[chosen],cost_weight=cost_weight,
        paired_utility_normalizer=gain_norm,paired_cost_normalizer=cost_norm,
        paired_scores={i:float(ranked[i]) for i in indices})
    return ranked,chosen,log
