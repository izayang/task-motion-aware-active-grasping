"""Shared stationary initialization; hand and full-arm interference ablation."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import zipfile

ROOT=Path(__file__).resolve().parents[2]


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',required=True,type=Path)
    parser.add_argument('--arms',nargs='+',choices=['restored','hand_sweep','full_motion'],
                        default=['restored','hand_sweep','full_motion'])
    args=parser.parse_args()
    out=args.output.resolve()
    subprocess.run([sys.executable,str(Path(__file__).with_name('prepare_github_table.py')),
        '--output',str(out),'--arms','known'],check=True)
    plan=json.loads((out/'experiment_plan.json').read_text())
    rows=[]
    for i,template in enumerate(plan['trials']):
        shift=i%len(args.arms)
        for arm in args.arms[shift:]+args.arms[:shift]:
            row=copy.deepcopy(template)
            row.update(global_trial=len(rows)+1,ablation_arm=arm,
                observed_sweep_weight=0. if arm=='restored' else .2,
                observed_motion_selection=arm=='full_motion',
                scene_initialization='all_task_objects_stationary_1s')
            rows.append(row)
    plan.update(trials=rows,planned_trials=len(rows),
        experiment='Stationary-scene controlled soft interference ablation',
        arm_definition=dict(restored='GitHub speedup + known table + shared stationary initialization',
            hand_sweep='Same system; observed open-hand approach occupancy soft priority, weight .2',
            full_motion='Same hand score; inspect sampled full-arm pregrasp/approach trajectories and compare up to four already-stable candidates'),
        controls='Same scenes, network seeds, tasks, GraspGen, part information, motion cost .25, quality .8, 12-frame history, four-candidate cap, planner, execution speed and physical contacts. All scene objects must be quiet for 1 simulated second before sensing and task timing. Empty grasp environment map remains; observed interference affects soft ranking only.',
        initialization_scope='Shared scene initialization fix, not an algorithm contribution. Geometry and velocities used for simulation setup and offline audit only. Initial AABB recomputed after settling.',
        limitations='Observed surfaces only; convex robot meshes; sampled path proxy, not continuous collision guarantee. No collision hard veto and no unknown-space penalty. One seed per condition; this is development evidence.',
        comparison_scope='Compare the three rows within this stationary cohort. Earlier unsteady-scene rows are diagnostic, not a clean causal algorithm baseline.')
    (out/'experiment_plan.json').write_text(json.dumps(plan,ensure_ascii=False,indent=2)+'\n')
    protocol=json.loads((out/'protocol.json').read_text())
    names=set(protocol['source_sha256'])
    names.update(str(p.relative_to(ROOT)) for p in (ROOT/'src/active_grasp').glob('*.py'))
    names.update(str(p.relative_to(ROOT)) for p in Path(__file__).parent.glob('*.py'))
    protocol['source_sha256']={n:hashlib.sha256((ROOT/n).read_bytes()).hexdigest() for n in sorted(names)}
    protocol['plan_sha256']=hashlib.sha256((out/'experiment_plan.json').read_bytes()).hexdigest()
    (out/'protocol.json').write_text(json.dumps(protocol,indent=2)+'\n')
    with zipfile.ZipFile(out/'registered_source.zip','w',zipfile.ZIP_DEFLATED) as archive:
        for name in sorted(names):archive.write(ROOT/name,name)
    print('Registered',len(rows),'stationary-scene trials',out)


if __name__=='__main__':main()
