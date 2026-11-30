"""Teammate v3.3 view scores on the pinned current controller, process-local.

Keep current candidate generation, stability, camera path planning/safety,
stopping, recovery budget and grasp execution. A read-only facade translates
current feedback into the inputs required by the released VOI score.
"""
from pathlib import Path
import copy,json,os,runpy,sys,time
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(Path(__file__).resolve().parent))
from lizi_score_on_current_20261129 import voi_view_selector as V
from lizi_score_on_current_20261129.policy_gains import regional_gains,focused_gains
from lizi_score_on_current_20261129.fast_raycast import warmup_fast_raycast

class PolicyInputs:
    def __init__(self,policy):
        self._policy=policy
        self.focused_context=None
    def __getattr__(self,key):return getattr(self._policy,key)
    def gains(self,views,tracks=None,shadow_weights=None):
        geometry,regional,field=regional_gains(self,views,shadow_weights)
        self.weighted=True
        self.focused_context=None
        result=focused_gains(self,views,geometry,regional,field,tracks)
        self.last_gain_result=result
        return result

class ControllerInputs:
    def __init__(self,controller):
        self._controller=controller
        self.policy=PolicyInputs(controller.policy)
        # Use only failures already declared by CURRENT execution. No new
        # candidate checker, rejection, history mutation or recovery budget.
        self.voi_recovery_cycles=int(getattr(controller,'candidate_recovery_deadline',None) is not None)
        self.voi_blocked_tracks=set()
        self.voi_blocked_approaches=[]
        p=self.policy
        for row in p.memory.records:
            raw=V.to_vgn_pose(row['pose'])
            voxel=np.rint(p.T_task_base.apply(raw[:3,3])/p.tsdf.voxel_size).astype(int)
            if controller.blocked_until.get(V.pose_key(voxel,raw[:3,:3]),0)>len(p.views):
                self.voi_blocked_tracks.add(row['id'])
                self.voi_blocked_approaches.append(raw[:3,2].tolist())
        # Also retain the direction of a blocked pose that has left memory.
        for event in controller.validation_trace:
            for item in event.get('candidates',[]):
                if 'pose' not in item or 'voxel' not in item:continue
                raw=np.asarray(item['pose'])
                if controller.blocked_until.get(V.pose_key(item['voxel'],raw[:3,:3]),0)>len(p.views):
                    axis=raw[:3,2].tolist()
                    if axis not in self.voi_blocked_approaches:self.voi_blocked_approaches.append(axis)
    def __getattr__(self,key):return getattr(self._controller,key)

def score(controller,views):
    start=time.perf_counter()
    p=controller.policy
    inputs=ControllerInputs(controller)
    order,objective=V.voi_view_order(inputs,views,p._voi_score_q)
    geometry,task,field=inputs.policy.last_gain_result
    objective.update(method='teammate_voi_v33_on_current',score_version='0084d3b',
        execution_backend='3bc7cfc',score_order=order,
        feedback_mapping='current blocked_until and bounded-candidate-recovery state; read only',
        current_camera_planning_and_safety_unchanged=True,
        current_stopping_and_execution_unchanged=True)
    objective['scoring_wall_s']=time.perf_counter()-start
    controller._ported_view_objective=objective
    field=copy.deepcopy(field);field['ported_view_scoring']=objective
    return geometry,np.asarray(objective['scores']),field

def rank_scores(controller,gains,paths):
    # Signed VOI utilities must not be normalized by their possibly negative
    # sum, or have the current score's motion penalty applied a second time.
    scores=np.asarray(controller._ported_view_objective['scores'],float).copy()
    assert len(scores)==len(paths) and np.isfinite(scores).all()
    scores[~np.asarray([p['feasible'] for p in paths],bool)]=-np.inf
    chosen=int(np.argmax(scores)) if np.isfinite(scores).any() else None
    return scores,chosen,copy.deepcopy(controller._ported_view_objective)

def install():
    from active_grasp.part_controller import PartGraspController
    from active_grasp.motion_feedback import MotionCostFeedbackController
    from active_grasp.graspgen_policy import GraspGenPartPolicy
    old_init=PartGraspController.__init__
    old_compile=GraspGenPartPolicy.compile
    old_plan=MotionCostFeedbackController.plan_ranked_views
    def compile_policy(p):
        old_compile(p);warmup_fast_raycast()
    def init(c,*args,**kwargs):
        old_init(c,*args,**kwargs)
        p=c.policy;original_generate=p.generate_views;original_ik=p.solve_cam_ik
        p._voi_collect_iks=False;p._voi_plan_iks=None
        def ik(q,view):
            result=original_ik(q,view)
            if p._voi_collect_iks and result is not None and len(result):
                p.last_view_iks[view.as_matrix().tobytes()]=np.asarray(result).copy()
            if p._voi_plan_iks is not None:p._voi_plan_iks.append(result is not None)
            return result
        def generate(q):
            p._voi_score_q=np.asarray(q).copy();p.last_view_iks={};p._voi_collect_iks=True
            try:return original_generate(q)
            finally:p._voi_collect_iks=False
        p.solve_cam_ik=ik;p.generate_views=generate
        p.gains=lambda views:score(c,views)
        # FeedbackGraspController still computes its existing corridor field;
        # final ranking uses the teammate score, which already has its own B
        # corridor term. All paths still use the CURRENT exhaustive planner.
        c.information_for_paths=lambda *args:(np.asarray(c._ported_view_objective['scores']),
            dict(mode='teammate_voi_endpoint_and_midpoint_score',additional_scoring_s=0.))
    PartGraspController.__init__=init
    GraspGenPartPolicy.compile=compile_policy
    def plan(c,views,q,gains):
        c.policy._voi_plan_iks=[]
        try:
            trajectories,paths=old_plan(c,views,q,gains)
            assert len(c.policy._voi_plan_iks)==len(paths)
            for path,called in zip(paths,c.policy._voi_plan_iks):
                path.update(ik_solved=called,moveit_called=called)
            return trajectories,paths
        finally:c.policy._voi_plan_iks=None
    MotionCostFeedbackController.plan_ranked_views=plan
    # Patch the ranking layer BELOW PartGraspController. Its exact four-check
    # camera safety loop and remaining-path checks stay in force.
    MotionCostFeedbackController.rank_planned_views=rank_scores

def main():
    plan=json.loads((Path(os.environ['BASELINE_OUTPUT'])/'experiment_plan.json').read_text())
    for row in plan['trials']:
        assert row['view_scoring']=='teammate_voi_v33_on_current'
        assert row['method']==row['information']=='focused'
        assert not row.get('coupled_observation_action',False)
        assert not row.get('voi_early_stop',False) and not row.get('view_action_feedback',False)
        assert row['author_grasp_map']=='observed_obstacles' and row['arm_configurations'] and row['balanced_search']
    install()
    runpy.run_path(str(ROOT/'scripts/part_grasp/run_trials.py'),run_name='__main__')

if __name__=='__main__':main()
