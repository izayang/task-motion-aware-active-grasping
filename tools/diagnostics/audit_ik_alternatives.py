"""Offline measured-map diagnosis: same grasp, alternative redundant arm IK."""
import argparse
import json
from pathlib import Path
import numpy as np
from trac_ik_python.trac_ik import IK
from robot_helpers.spatial import Transform
from active_grasp.policy import solve_ik
from active_grasp.graspgen_geometry import author_postprocessed_pose
from active_grasp.observed_motion_selection import ObservedMotionCost
from active_grasp.expanded_map import RobotSelfMask
from audit_observed_sweep import reconstruct

ROOT=Path(__file__).resolve().parents[2]


def alternatives(solver, goal, current, cost, cloud):
    pre=goal*Transform.t_[0,0,-.06]
    seeds=[np.array(current),np.array([0.,-.79,0.,-2.356,0.,1.57,.79]),
           np.array([.5,.4,-.5,-1.8,.4,2.,.5]),
           np.array([-.5,.4,.5,-1.8,-.4,2.,.5])]
    for base in seeds[:2]:
        for d in (-1.,1.):
            q=base.copy();q[0]+=.7*d;q[2]-=.7*d;seeds.append(q)
    results=[];seen=[]
    for i,seed in enumerate(seeds):
        q=solve_ik(seed.tolist(),pre,solver)
        if q is None or any(np.linalg.norm(np.array(q)-o)<.05 for o in seen):continue
        seen.append(np.array(q));qs=[np.array(q)];counts=[cost.state_counts(cloud,q)]
        for offset in np.linspace(.05,0.,6):
            q=solve_ik(list(q),goal*Transform.t_[0,0,-offset],solver)
            if q is None:break
            qs.append(np.array(q));counts.append(cost.state_counts(cloud,q))
        if len(qs)!=7:continue
        counts=np.array(counts)
        results.append(dict(seed_index=i,pre_q=qs[0].tolist(),goal_q=qs[-1].tolist(),
            maximum_points=int(counts.sum(axis=1).max()),
            by_link={n:int(v) for n,v in zip(cost.names,counts.max(axis=0)) if v},
            joint_distance_from_start=float(np.linalg.norm(qs[0]-current))))
    return sorted(results,key=lambda r:(r['maximum_points'],r['joint_distance_from_start']))


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('batch',type=Path)
    ap.add_argument('--trials',nargs='+',type=int,required=True);args=ap.parse_args();b=args.batch
    urdf=(ROOT/'assets/franka/panda_arm_hand.urdf').read_text()
    solver=IK('panda_link0','panda_link8',urdf_string=urdf,timeout=.01,solve_type='Distance')
    params=json.loads((b/'effective_parameters.json').read_text())['grasp_controller']
    offset=Transform.from_list(params['ee_grasp_offset']).inv()
    rows={r['global_trial']:r for r in json.loads((b/'trial_records.json').read_text())}
    mask=RobotSelfMask(ROOT/'assets/franka/panda_arm_hand.urdf');model=ObservedMotionCost();model.warmup()
    records=[]
    for n in args.trials:
        r=rows[n];events=[v for v in r['validation_trace'] if v['result']=='ready']
        if not events:continue
        e=events[-1];c=e['candidates'][e.get('selected_rank',0)]
        goal=Transform.from_matrix(author_postprocessed_pose(c['pose']))*offset
        with np.load(b/f'observations_{n:02d}.npz') as o:
            cloud=reconstruct(r,o,e['frame'],mask);current=o['joints'][-1]
        result=dict(global_trial=n,alternatives=alternatives(solver,goal,current,model,cloud),
            limitation='Kinematic and observed-surface screening only; no MoveIt self-collision or full pregrasp-route validation; not an execution result.')
        records.append(result);print(json.dumps(result),flush=True)
    (b/'analysis/ik_alternatives.json').write_text(json.dumps(records,indent=2)+'\n')


if __name__=='__main__':main()
