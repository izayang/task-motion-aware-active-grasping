"""Paired experiment manifest; executable code remains in this Git repository.

Reuse scene definitions and the established simulator launch. Store hashes,
configuration and results in output, never another copy of development code.
"""
import argparse
import copy
import hashlib
import json
import subprocess
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parents[3]
SOURCE=ROOT/'outputs/motion_cost_20261117/paired_time_v1'
METHODS={'endpoint_motion':'Endpoint information + motion time',
         'path_motion':'Path information + matched motion time'}


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--repeats',type=int,default=1)
    parser.add_argument('--smoke',action='store_true')
    parser.add_argument('--seed',type=int,default=2026111703)
    args=parser.parse_args()
    out=args.output.resolve()
    if out.exists():raise FileExistsError(out)
    source=json.loads((SOURCE/'experiment_plan.json').read_text())
    scenes={r['scene_id']:r for r in source['trials']}
    if args.smoke:scenes={k:v for k,v in scenes.items() if k=='t2_layout04_medium'}
    rng=np.random.default_rng(args.seed)
    blocks=[(scene,task,rep) for scene in sorted(scenes) for task in ('top','side')
            for rep in range(1,args.repeats+1)]
    trials=[]
    for idx in rng.permutation(len(blocks)):
        scene,task,rep=blocks[idx]
        for method in rng.permutation(list(METHODS)):
            row=copy.deepcopy(scenes[scene])
            row.update(global_trial=len(trials)+1,task=task,repeat=rep,method=str(method),
                method_label=METHODS[method],information_mode='path' if method=='path_motion' else 'endpoint',
                path_samples=3,score_method='contact',view_library='wide',recovery=True,
                lazy_views=False,event_recovery=False,stability_window=12,
                motion_objective=dict(weight=.25,metric='trajectory_time',rule='normalized_difference',
                                      reference_cost=1.,exponent=2.))
            trials.append(row)
    plan=copy.deepcopy(source)
    plan.update(seed=args.seed,trials=trials,planned_trials=len(trials),split='smoke' if args.smoke else 'development',
        factors=METHODS,motion_objectives={m:trials[0]['motion_objective'] for m in METHODS},
        scope='Same four object/layout04 conditions as accepted run; now explicitly development, not held-out.',
        primary_comparisons=['Endpoint vs path information; same cost .25, candidates, planner, action checker and stopping.'],
        limitations=['Sparse path samples predict coverage from partial observed maps, not future ground truth.',
            'Full planned information/time can exceed the actually executed prefix; stopping is unchanged.',
            'OMPL scheduling and online frames vary; pair conditions, not bit-identical executions.',
            'These are previously inspected objects/layouts, not a generalization test.'],
        primary_metrics=['strict clean task success/all trials','success by 30/45/60/90/180 seconds',
            'paired completion time on jointly clean successes','frames and decisions',
            'additional information-scoring time','choice changes on identical planned paths','failure reasons'],
        storage='One development Git repository; outputs contain configuration, hashes, observations and results only.')
    out.mkdir(parents=True)
    (out/'experiment_plan.json').write_text(json.dumps(plan,ensure_ascii=False,indent=2)+'\n')
    # Launch references the shared planner configuration and frozen scene files.
    (out/'environment.launch').write_text((SOURCE/'environment.launch').read_text())
    old=json.loads((SOURCE/'protocol.json').read_text())
    files={ROOT/name for name in old['source_sha256']}
    files.update((ROOT/'active_grasp_project/src').rglob('*.py'))
    files.update((ROOT/'active_grasp_project/scripts/legacy').glob('*path_information*'))
    hashes={str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in sorted(files) if f.is_file()}
    commit=subprocess.check_output(['git','-C',str(ROOT/'active_grasp_project'),'rev-parse','HEAD'],text=True).strip()
    protocol=dict(runs=len(trials),development_repository=str(ROOT/'active_grasp_project'),git_commit=commit,
        plan_sha256=hashlib.sha256((out/'experiment_plan.json').read_bytes()).hexdigest(),source_sha256=hashes)
    (out/'protocol.json').write_text(json.dumps(protocol,indent=2)+'\n')
    print(f'{len(trials)} trials: {out}')


if __name__=='__main__':main()
