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
