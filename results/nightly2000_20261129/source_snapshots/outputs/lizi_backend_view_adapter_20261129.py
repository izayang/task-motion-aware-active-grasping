"""Change only the view-order callback in the pinned VOI-TAMP v3.3 runtime.
All controllers retain observation_protocol=voi_g4 and information=focused:
these flags also govern execution, early stopping and recovery. Only inside
this callback, use the branch's retained geometry / region / focused gain.
The shared lazy planner, camera safety, stay-confirm and execution code stay intact.
"""
from pathlib import Path
import os,runpy,time
import numpy as np
ROOT=Path('/home/ps/Documents/ChatGPT/467finalproj/active_grasp_lizi_voi_v3_repro_20261129')
STRATEGIES=('focused','geometry','region')

def information_order(controller,views,q,strategy):
    if strategy not in STRATEGIES:raise ValueError(strategy)
    start=time.perf_counter();policy=controller.policy
    before={name:getattr(policy,name) for name in ('information_mode','weighted','part_scoring')}
    try:
        policy.information_mode=strategy
        geometry,task,field=policy.gains(views)
    finally:
        for name,value in before.items():setattr(policy,name,value)
    scores=np.asarray(geometry if strategy=='geometry' else task,float)
    assert len(scores)==len(views) and np.isfinite(scores).all()
    order=np.argsort(-scores,kind='stable').tolist()
    return order,dict(method=strategy,shared_control_protocol='voi_g4',
        scores=scores.tolist(),geometry_gains=np.asarray(geometry).tolist(),
        task_gains=np.asarray(task).tolist(),field=field,
        order_wall_s=time.perf_counter()-start,
        ranking='Original retained information gain, descending; stable ties. Common v3.3 lazy planning and safety.',
        execution_parameters_unchanged=True)

def install(strategy):
    from active_grasp import voi_view_selector
    original=voi_view_selector.voi_view_order
    voi_view_selector.voi_view_order=lambda controller,views,q:information_order(controller,views,q,strategy)
    return original

if __name__=='__main__':
    import json
    strategy=os.environ['LIZI_VIEW_SCORING'];assert strategy in STRATEGIES
    plan=json.loads((Path(os.environ['BASELINE_OUTPUT'])/'experiment_plan.json').read_text())
    assert all(r['view_scoring']==strategy and r['observation_protocol']=='voi_g4'
        and r['information']=='focused' and r['voi_early_stop'] and r['approach_occluder_soft_rank'] for r in plan['trials'])
    install(strategy)
    runpy.run_path(str(ROOT/'scripts/part_grasp/run_trials.py'),run_name='__main__')
