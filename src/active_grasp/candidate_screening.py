"""Reconsider stable observed grasps before spending full planning slots.

The inexpensive check ranks endpoint/intermediate arm configurations only.
It is neither a collision certificate nor a reason to request another view.
All work is performed after the existing observation stopping decision.
"""
import time
import numpy as np
from robot_helpers.spatial import Transform
from vgn.grasp import ParallelJawGrasp
from .graspgen_geometry import to_vgn_pose, author_postprocessed_pose
from .direction_diversity import diverse_order


def stable_memory_candidates(controller, existing):
    """Rescue stable, task-compatible proposals truncated before motion checks."""
    p=controller.policy
    voi = getattr(controller, 'observation_protocol', None) == 'voi_g4'
    blocked_tracks = getattr(controller, 'voi_blocked_tracks', ()) if voi else ()
    candidates={c['track_id']:c for c in existing}
    for row in p.memory.records:
        if row['id'] in candidates or row['id'] in blocked_tracks or row['score']<.8:
            continue
        ready=(getattr(p,'contact_readiness_enabled',False) and row['id'] in getattr(p,'evidence_ready_ids',set()))
        if not row['evidence']['compatible'] or not (p.memory.stable(row) or ready):
            continue
        if voi or getattr(p,'contact_readiness_enabled',False):
            from .candidate_readiness import nominal_table_conflict
            if nominal_table_conflict(row['pose'],p.support_model,p.known_table_prior):continue
        pose=Transform.from_matrix(to_vgn_pose(row['pose']))
        angle=np.rad2deg(np.arccos(np.clip(-pose.rotation.as_matrix()[2,2],-1,1)))
        if not p.bbox.is_inside(pose.apply([0,0,.05])) or not p.compatible(angle):
            continue
        key=tuple(np.rint(p.T_task_base.apply(pose.translation)/p.tsdf.voxel_size).astype(int))
        candidate=dict(grasp=ParallelJawGrasp(pose,row['evidence']['width']),
                       quality=row['score'],priority=row['priority'],track_id=row['id'],
                       voxel_index=key,history_stable=p.memory.stable(row),evidence_ready=ready)
        if len(p.views)>=controller.blocked_until.get(controller.candidate_key(candidate),0):
            candidates[row['id']]=candidate
    candidates=list(candidates.values())
    order=diverse_order([c['grasp'].pose.as_matrix() for c in candidates],
                        [c.get('priority',c['quality']) for c in candidates])
    return [candidates[i] for i in order]


def screen_candidates(controller, existing, cloud, deadline):
    """Use at most 0.25 s and 16 probes from the SAME overall check budget.

    Missing quick IK or coarse intersection does not veto a grasp. The full
    planner may find another branch. Unscreened original candidates remain as
    fallbacks; rescoring never changes the stable-candidate stopping rule.
    """
    started=time.monotonic();deadline=min(deadline,started+.25)
    p=controller.policy;original_ids={c['track_id'] for c in existing}
    pool=stable_memory_candidates(controller,existing)
    event=dict(pool_size=len(pool),original_pool_size=len(existing),probes=[],
               max_probes=16,budget_s=.25,scope='pregrasp_midpoint_goal_only',
               changes_observation_stop=False,hard_geometry_rejection=False)
    q0=controller.moveit.move_group.get_current_joint_values()
    transit=getattr(controller,'author_grasp_map',None)=='observed_obstacles'
    if transit:
        from .observed_obstacles import obstacle_map
        obstacles=obstacle_map(controller).surfaces(p)
    scored=[];seen=set()
    for candidate in pool[:16]:
        if deadline-time.monotonic()<.015:
            break
        pose=candidate['grasp'].pose
        target=Transform.from_matrix(author_postprocessed_pose(pose.as_matrix()))*p.T_grasp_ee
        qpre=p.solve_ee_ik(q0,target*Transform.t_[0,0,-.06])
        qgoal=None if qpre is None else p.solve_ee_ik(qpre,target)
        entry=dict(track_id=int(candidate['track_id']),quality=float(candidate['quality']),
                   priority=float(candidate.get('priority',candidate['quality'])),
                   rescued_from_memory=candidate['track_id'] not in original_ids,
                   pose=pose.as_matrix().tolist())
        event['probes'].append(entry)
        if qgoal is None:
            entry['result']='quick_ik_unavailable'
            continue
        qpre,qgoal=np.asarray(qpre),np.asarray(qgoal)
        maximum=0;hand_maximum=0;table=0.
        for stage,q in enumerate((qpre,(qpre+qgoal)/2,qgoal)):
            if getattr(controller,'pregrasp_hand_check',False) or getattr(controller,'continuation_hand_cost',False):
                count,hand,depths=controller.action_feasibility_model.state_components(cloud,q,p.known_table_prior)
                if stage==0:
                    hand_maximum=hand
                    if not getattr(controller,'continuation_hand_cost',False):count+=hand
            else:
                count,depths=controller.action_feasibility_model.state(cloud,q,p.known_table_prior)
            maximum=max(maximum,count)
            table=max(table,max((d/(.012 if 'finger' in name else .008)
                                  for name,d in depths.items()),default=0.))
        from .observed_motion_selection import hand_interference_cost
        hand_cost=hand_interference_cost(hand_maximum) if getattr(controller,'continuation_hand_cost',False) else 0.
        score=entry['priority']-.15*table-.015*maximum-hand_cost
        if transit:
            from .observed_obstacles import check_transit
            endpoint=check_transit(controller,[qpre])
            # Local gripper contact alone does not prove the action fails.
            # Prefer lower exposure without deleting all usable alternatives.
            score-=.3*endpoint.get('soft_contact_cost',0.)
            entry.update(transit_endpoint_check=endpoint,
                         fixed_pregrasp_hand_blocked=False)
        entry.update(result='ranked_only',deep_arm_points=maximum,table_severity=float(table),
                     pregrasp_hand_points=hand_maximum,pregrasp_hand_soft_cost=hand_cost,
                     score=float(score),pregrasp_q=qpre.tolist(),goal_q=qgoal.tolist())
        scored.append((score,candidate));seen.add(candidate['track_id'])
    ordered=[c for _,c in sorted(scored,key=lambda x:-x[0])]
    # A short screening deadline or quick-IK miss must not silently delete
    # rescued stable candidates. Full planning retains its original budget.
    fallbacks=pool if getattr(controller,'bounded_candidate_recovery_enabled',True) else existing
    ordered.extend(c for c in fallbacks if c['track_id'] not in seen)
    event.update(wall_s=time.monotonic()-started,
                 ordered_track_ids=[int(c['track_id']) for c in ordered])
    return ordered,event


def primary_plan_quota(candidate_count,plan_limit):
    """Reserve breadth before using remaining slots to repair one arm branch."""
    return min(candidate_count,max(1,plan_limit-1))


def transit_recovery_candidates(controller,candidates):
    """Keep stable alternatives; full validation ranks gripper exposure.

    A collision at one hypothetical open-hand endpoint is insufficient to
    blacklist that grasp for the rest of the episode or force another view.
    Existing route cooldowns are already applied by stable_memory_candidates.
    """
    return candidates
