"""Connect sensing hypotheses to known action failures and next-action cost.

Only recorded observations, calibrated support and known robot geometry enter
these checks. They change view ranking, never grant permission to execute a
grasp. The normal grasp quality, part, history and action checks still apply.
"""
import time
import numpy as np
from .graspgen_geometry import to_vgn_pose,author_postprocessed_pose
from .candidate_readiness import nominal_table_conflict
from .direction_diversity import diverse_order
from .motion_cost import rank_motion_views


def sensing_tracks(policy, tracks):
    """Do not acquire extra evidence for a known impossible fixed hand pose.

    A planner timeout or one failed arm branch is not a geometric impossibility.
    Only the supplied finite table at the fixed hand goal, or a previous full
    action check identifying that same terminal conflict, excludes a reference.
    """
    rejected=getattr(policy,'view_rejected_tracks',set())
    cache=policy.view_terminal_cache
    result=[];reasons={}
    for row in tracks:
        key=row['pose'].tobytes()
        if key not in cache:
            cache[key]=nominal_table_conflict(row['pose'],policy.support_model,
                                             getattr(policy,'known_table_prior',None))
        reason=('known_fixed_hand_table_conflict' if cache[key] else
                'previous_fixed_hand_table_conflict' if row['id'] in rejected else None)
        if reason:reasons[int(row['id'])]=reason
        else:result.append(row)
    return result,dict(input_tracks=len(tracks),retained_tracks=len(result),excluded=reasons,
                       execution_pool_unchanged=True,unknown_space_blocked=False)


def remember_action_feedback(policy,event):
    """Cache terminal hand conflicts, not failures of a particular arm path."""
    known=[]
    for check in event.get('candidates',[]):
        if check.get('result')!='known_geometry_blocked' or 'track_id' not in check:continue
        track=next((r for r in policy.memory.records if r['id']==check['track_id']),None)
        if track is not None and nominal_table_conflict(track['pose'],policy.support_model,
                                                        getattr(policy,'known_table_prior',None)):
            policy.view_rejected_tracks.add(track['id']);known.append(int(track['id']))
    event['view_feedback']=dict(excluded_fixed_hand_tracks=known,
        path_specific_failures_not_globally_excluded=True)


def continuation_seconds(qview,qpre,qgoal,velocity_limits):
    """Velocity-only lower-bound proxy, not a planned path or measured time.

    Matches the executor's pregrasp 20% and approach 10% velocity scales.
    It ignores acceleration and detours; comparisons use the same proxy.
    """
    velocity=np.asarray(velocity_limits)
    return float(np.max(abs(np.asarray(qpre)-qview)/(.2*velocity))+
                 np.max(abs(np.asarray(qgoal)-qpre)/(.1*velocity)))


def preview_continuations(controller,gains,paths,limit=3,grasp_limit=2,budget_s=.30):
    """Bounded lookahead from actual planned view-end joint configurations.

    Two nearby IK solutions and three coarse states assess continuation to each
    provisional grasp. Their evidence is not added to the execution candidate
    pool. Missed quick IK stays unresolved, not hard infeasible. No MoveIt scene
    or start-state mutation is performed here.
    """
    from robot_helpers.spatial import Transform
    start=time.monotonic();deadline=start+budget_s;p=controller.policy
    baseline,chosen,_=rank_motion_views(gains,paths,controller.motion_objective)
    order=[int(i) for i in np.argsort(-baseline,kind='stable') if np.isfinite(baseline[i])][:limit]
    tracks=sorted([r for r in p.memory.records if r['evidence']['compatible']],key=lambda r:-r['priority'])
    tracks,filtered=sensing_tracks(p,tracks)
    order_tracks=diverse_order([r['pose'] for r in tracks],[r['priority'] for r in tracks])
    tracks=[tracks[i] for i in order_tracks[:grasp_limit]]
    log=dict(enabled=True,budget_s=budget_s,view_limit=limit,grasp_limit=grasp_limit,
        baseline_choice=chosen,shortlist=order,filter=filtered,views=[],
        source='observed_cloud_and_known_robot_and_table',
        certifies_action=False,changes_grasp_execution=False)
    if not tracks or not order:
        log.update(fallback='no_observed_action_reference',wall_s=time.monotonic()-start)
        return log
    cloud=np.asarray(p.world_tsdf.get_scene_cloud().voxel_down_sample(.01).points)+p.world_origin
    cloud=cloud[cloud[:,2]>p.support_height+.005]
    from xml.etree import ElementTree as ET
    from pathlib import Path
    if not hasattr(controller,'_view_joint_velocities'):
        urdf=ET.parse(Path(__file__).resolve().parents[2]/'assets/franka/panda_arm_hand.urdf').getroot()
        controller._view_joint_velocities=np.array([float(urdf.find(f"joint[@name='panda_joint{i}']/limit").get('velocity')) for i in range(1,8)])
    reports={i:dict(view=i,probes=[],best_cost_s=None) for i in order}
    # Breadth first: no single view consumes the whole shared budget.
    for row in tracks:
        target=Transform.from_matrix(author_postprocessed_pose(to_vgn_pose(row['pose'])))*p.T_grasp_ee
        pre=target*Transform.t_[0,0,-.06]
        for i in order:
            if deadline-time.monotonic()<.02:break
            qview=np.asarray(paths[i]['points'][-1]['q']);entry=dict(track_id=int(row['id']))
            reports[i]['probes'].append(entry)
            qpre=p.solve_ee_ik(qview,pre)
            qgoal=None if qpre is None else p.solve_ee_ik(qpre,target)
            if qgoal is None:
                entry['result']='quick_ik_unresolved';continue
            qpre,qgoal=np.asarray(qpre),np.asarray(qgoal)
            counts=[];table=0.
            for q in (qpre,(qpre+qgoal)/2,qgoal):
                arm,depths=controller.action_feasibility_model.state(cloud,q,p.known_table_prior)
                counts.append(arm)
                table=max(table,max((depth/(.012 if 'finger' in name else .008)
                                     for name,depth in depths.items()),default=0.))
            move=continuation_seconds(qview,qpre,qgoal,controller._view_joint_velocities)
            # One bounded surcharge for coarse interference. This never vetoes
            # an action or declares the unknown scene occupied.
            interference=min(1.,max(max(counts)/8.,max(0.,table-.25)))
            cost=move+2.*interference
            entry.update(result='estimated',motion_lower_bound_s=move,soft_interference_s=2.*interference,
                         cost_s=cost,table_severity=table,deep_arm_points=max(counts),
                         pregrasp_q=qpre.tolist(),goal_q=qgoal.tolist())
            old=reports[i]['best_cost_s']
            if old is None or cost<old:reports[i]['best_cost_s']=cost;reports[i]['best_track_id']=int(row['id'])
        if deadline-time.monotonic()<.02:break
    log['views']=[reports[i] for i in order]
    log.update(wall_s=time.monotonic()-start,budget_exhausted=time.monotonic()>=deadline)
    return log


def rank_with_continuations(scores,paths,weight=.25):
    """Re-rank only the fully compared shortlist; unknowns preserve baseline.

    Relative action difficulty is scaled by the same full feasible-set motion
    normalization, preventing an arbitrary extra cost for unqueried views.
    The original best remains available. If its preview is unresolved, do not
    assert that another view has a better continuation from missing evidence.
    """
    scores=np.asarray(scores).copy()
    if not np.isfinite(scores).any():return scores,None,dict(applied=False)
    original=int(np.argmax(scores));meta=next((p.get('action_preview') for p in paths if 'action_preview' in p),None)
    if not meta:return scores,original,dict(applied=False)
    estimates={v['view']:v['best_cost_s'] for v in meta['views'] if v['best_cost_s'] is not None and np.isfinite(scores[v['view']])}
    if original not in estimates or len(estimates)<2:
        return scores,original,dict(applied=False,reason='insufficient_common_continuation_evidence',baseline_choice=original)
    eligible=list(estimates);costs=np.asarray([estimates[i] for i in eligible]);minimum=float(costs.min())
    denominator=max(sum(float(p.get('duration_s') or 0) for i,p in enumerate(paths) if np.isfinite(scores[i])),1.)
    adjusted={i:float(scores[i]-weight*(estimates[i]-minimum)/denominator) for i in eligible}
    chosen=max(eligible,key=lambda i:adjusted[i])
    # Retain original score array for alternatives outside the compared set in
    # metadata, but only choose among explicitly compared endpoints this round.
    ranked=np.full_like(scores,-np.inf)
    for i,value in adjusted.items():ranked[i]=value
    return ranked,int(chosen),dict(applied=True,baseline_choice=original,chosen=int(chosen),
        changed=chosen!=original,continuation_cost_s=estimates,normalizer_s=denominator,
        cost_weight=weight,shortlist_size=len(eligible),cost_is_proxy=True)
