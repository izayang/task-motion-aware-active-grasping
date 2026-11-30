"""CPU-only interface gates, automatically run after the preceding 1600."""
from pathlib import Path
import copy,hashlib,json,sys
from types import SimpleNamespace as NS
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'outputs'))
import lizi_score_current_adapter_20261129 as A
from active_grasp.part_controller import PartGraspController
from active_grasp.graspgen_policy import GraspGenPartPolicy
from active_grasp.feedback_controller import FeedbackGraspController
from active_grasp.planned_camera import PlannedCameraController

def main():
    checks=[]
    team=ROOT.parent/'active_grasp_lizi_voi_v3_repro_20261129'
    for name in ['voi_view_selector.py','focused_contact.py','fast_raycast.py']:
        assert (A.ROOT/'outputs/lizi_score_on_current_20261129'/name).read_bytes()==(team/'src/active_grasp'/name).read_bytes()
    checks.append('exact_released_scoring_modules')
    for name in ['author_postprocessed_pose','to_vgn_pose']:
        import ast
        defs=[]
        for root in [ROOT,team]:
            tree=ast.parse((root/'src/active_grasp/graspgen_geometry.py').read_text())
            defs.append(ast.dump(next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name==name)))
        assert defs[0]==defs[1]
    checks.append('grasp_pose_conventions_identical')
    policy=NS(weighted=False,focused_context='unchanged')
    facade=A.PolicyInputs(policy);facade.weighted=True;facade.focused_context='local'
    assert policy.weighted is False and policy.focused_context=='unchanged'
    checks.append('scoring_facade_does_not_mutate_backend_policy')
    pose=np.eye(4);pose[:3,3]=[.3,0.,.3]
    p=NS(memory=NS(records=[dict(id=7,pose=pose,evidence=dict(compatible=True))]),
        T_task_base=NS(apply=lambda x:x),tsdf=NS(voxel_size=.0075),views=[1,2])
    raw=A.V.to_vgn_pose(pose);key=A.V.pose_key(np.rint(raw[:3,3]/.0075).astype(int),raw[:3,:3])
    backend=NS(policy=p,blocked_until={key:4},candidate_recovery_deadline=123.,validation_trace=[])
    original=copy.deepcopy(backend.blocked_until);f=A.ControllerInputs(backend)
    assert f.voi_blocked_tracks=={7} and f.voi_recovery_cycles==1 and backend.blocked_until==original
    assert A.V.unblocked_tracks(f)==[]
    checks.append('current_rejections_translate_without_backend_mutation')
    c=NS(_ported_view_objective=dict(scores=[-.8,-.1,-.1]))
    scores,chosen,_=A.rank_scores(c,None,[dict(feasible=True)]*3)
    assert chosen==1 and np.allclose(scores,[-.8,-.1,-.1])
    assert A.rank_scores(c,None,[dict(feasible=False)]*3)[1] is None
    assert A.rank_scores(c,None,[dict(feasible=True),dict(feasible=False),dict(feasible=True)])[1]==2
    checks.extend(['negative_utilities_keep_order','stable_ties','infeasible_views_excluded','no_feasible_view_returns_none'])
    protected=[(PartGraspController,n) for n in ['rank_planned_views','select_author_candidate','execute_observation_path','observe','run','check_observation_remainder','eligible_candidates']]
    protected += [(GraspGenPartPolicy,n) for n in ['filter_grasps','stable_candidates','integrate','activate']]
    protected += [(FeedbackGraspController,n) for n in ['begin_candidate_recovery','candidate_recovery_stop']]
    protected += [(PlannedCameraController,'plan_candidates')]
    originals={(cls,n):getattr(cls,n) for cls,n in protected}
    A.install()
    assert all(getattr(cls,n) is value for (cls,n),value in originals.items())
    checks.append('execution_generation_stop_recovery_and_camera_checks_untouched')
    # Exercise the ORIGINAL upper camera safety loop with signed VOI scores.
    c=object.__new__(PartGraspController);c._ported_view_objective=dict(scores=[3.,2.,1.])
    c.policy=NS();c.camera_safety_enabled=True;c.view_action_lookahead=False;c.coupled_observation_action=False
    outcomes=iter([dict(blocked=True),dict(blocked=False)])
    c.camera_safety=lambda:NS(surfaces=lambda p:[],check=lambda points,path:next(outcomes))
    paths=[dict(feasible=True,points=[dict(q=[0.]*7)]) for _ in range(3)]
    scores,chosen,meta=c.rank_planned_views(np.ones(3),paths)
    assert chosen==1 and len(meta['camera_safety_checks'])==2 and not paths[0]['feasible']
    checks.append('existing_camera_safety_can_reject_highest_score')
    c._ported_view_objective=dict(scores=list(range(6,0,-1)))
    c.camera_safety=lambda:NS(surfaces=lambda p:[],check=lambda points,path:dict(blocked=True))
    paths=[dict(feasible=True,points=[dict(q=[0.]*7)]) for _ in range(6)]
    assert c.rank_planned_views(np.ones(6),paths)[1] is None
    checks.append('existing_four_check_safety_budget_preserved')
    A.warmup_fast_raycast()
    checks.append('pure_scoring_numba_warmup')
    # Check the installed source is the user's runtime, not the teammate tree.
    import active_grasp.part_controller as pc
    assert Path(pc.__file__).resolve().is_relative_to(ROOT)
    assert (ROOT/'cfg/contact_regions/evaluation.json').read_bytes()==(team/'cfg/contact_regions/evaluation.json').read_bytes()
    checks.extend(['runtime_imports_current_backend','common_offline_part_metric'])
    out=ROOT/'outputs/lizi_score_current400_20261129/preflight_validation.json'
    out.write_text(json.dumps(dict(passed=True,checks=checks,simulations_started=0),indent=2)+'\n')
    print(json.dumps(dict(passed=True,checks=checks)),flush=True)
if __name__=='__main__':main()
