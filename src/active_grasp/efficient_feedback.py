"""Optional efficiency ablations; no relaxation of grasp or collision checks.

Lazy view planning defers lower-value queries, not collision checks on the
executed path. At motion_weight=0 the first feasible view in stable descending
gain order is the exhaustive argmax for a fixed feasibility oracle. OMPL is
randomized, so this does not claim identical real-world trajectories.

Event-driven recovery may cancel a camera motion on new grasp/evidence, then
checks the entire grasp action again from the actual stopped joint state.
"""
import time
import numpy as np
from .feedback_controller import FeedbackGraspController
from .corridor_observation import seen_free
from .view_objective import joint_path_length


def gain_order(gains):
    values=np.asarray(gains,float)
    if values.ndim!=1 or not np.isfinite(values).all() or (values<0).any():
        raise ValueError('Expected finite nonnegative information gains')
    return np.argsort(-values,kind='stable').tolist()


def materially_new_pose(pose,tested,translation=.02,angle_degrees=20.):
    """A voxel/quantization change alone is not a new action hypothesis.

    Closing-axis sign is symmetric for a parallel-jaw gripper. These thresholds
    only schedule a recheck; they neither approve grasps nor change collision
    distances. Every candidate can still be reconsidered at recovery arrival.
    """
    matrix=np.asarray(pose);cosine=np.cos(np.deg2rad(angle_degrees))
    for old in tested:
        old=np.asarray(old)
        if (np.linalg.norm(matrix[:3,3]-old[:3,3])<=translation
                and np.dot(matrix[:3,2],old[:3,2])>=cosine
                and abs(np.dot(matrix[:3,1],old[:3,1]))>=cosine):
            return False
    return True


class EfficientFeedbackController(FeedbackGraspController):
    lazy_views=False
    event_recovery=False

    def run(self):
        self.efficiency_events=[]
        self.tested_candidate_keys=set()
        self.tested_candidate_poses=[]
        self.recovery_free_mask=np.zeros(0,bool)
        self.recovery_reference=None
        return super().run()

    def validate_candidates(self):
        prepared=super().validate_candidates()
        event=self.validation_trace[-1]
        for item in event['candidates']:
            # Use the same discretization as rejection caching, without
            # retaining mutable grasp objects across new VGN predictions.
            rot=np.asarray(item['pose'])[:3,:3]
            key=tuple(item['voxel'])+tuple(np.rint(rot[:,2]/.15).astype(int))+tuple(np.rint(abs(rot[:,1])/.15).astype(int))
            self.tested_candidate_keys.add(key)
            self.tested_candidate_poses.append(np.asarray(item['pose']))
        self.recovery_free_mask=np.zeros(len(self.unknown_points),bool)
        self.recovery_reference=event.get('best_free_fraction')
        return prepared

    def recovery_evidence_event(self):
        if not self.event_recovery:return False
        p=self.policy
        if len(p.views)<self.validation_after:return False
        candidates=self.eligible_candidates()
        if not candidates:return False
        novel=any(self.candidate_key(c) not in self.tested_candidate_keys and
                  materially_new_pose(c['grasp'].pose.as_matrix(),self.tested_candidate_poses)
                  for c in candidates)
        covered=False
        if len(self.unknown_points) and self.recovery_reference is not None:
            intr={k:getattr(p.intrinsic,k) for k in ('fx','fy','cx','cy','width','height')}
            # Query all new frames since the last query: quality stability may
            # only become true several frames after useful evidence arrived.
            free=seen_free(self.unknown_points,p.camera_frames,p.depth_frames,intr,
                far_clip=getattr(p,'depth_far_clip_free',None))
            self.recovery_free_mask |= free
            coverage=self.recovery_reference+(1-self.recovery_reference)*self.recovery_free_mask.mean()
            covered=coverage>=self.minimum_corridor_free
        if novel or covered:
            self.efficiency_events.append(dict(frame=len(p.views),event='interrupt_recovery_for_full_recheck',
                novel_candidate=novel,previous_corridor_now_sufficient=bool(covered)))
            return True
        return False

    def plan_ranked_views(self,views,q,gains):
        if not self.lazy_views:return super().plan_ranked_views(views,q,gains)
        if self.motion_weight!=0.:raise ValueError('Lazy gain order requires zero motion-cost weight')
        group=self.moveit.move_group
        state=self.moveit.robot.get_current_state()
        group.set_start_state(state)
        group.set_planning_time(self.view_planning_time)
        trajectories=[None]*len(views)
        logs=[dict(feasible=False,checked=False,status='not_queried',planning_s=0.,
                   joint_path_rad=None,duration_s=None,points=[]) for _ in views]
        order=gain_order(gains)
        try:
            for index in order:
                start=time.monotonic()
                target_q=self.policy.solve_cam_ik(q,views[index])
                ok,trajectory=(False,None)
                if target_q is not None:ok,trajectory=self.moveit.plan(list(target_q),.15,.15)
                points=trajectory.joint_trajectory.points if trajectory is not None else []
                ok=bool(ok and points)
                logs[index]=dict(feasible=ok,checked=True,status='feasible' if ok else 'failed',
                    planning_s=time.monotonic()-start,
                    joint_path_rad=joint_path_length([p.positions for p in points]) if ok else None,
                    duration_s=points[-1].time_from_start.to_sec() if ok else None,
                    points=[dict(t=p.time_from_start.to_sec(),q=list(p.positions)) for p in points])
                if ok:
                    trajectories[index]=trajectory
                    break
        finally:group.set_start_state_to_current_state()
        self.efficiency_events.append(dict(frame=len(self.policy.views),event='lazy_view_planning',
            candidates=len(views),queries=sum(p['checked'] for p in logs),gain_order=order))
        return trajectories,logs
