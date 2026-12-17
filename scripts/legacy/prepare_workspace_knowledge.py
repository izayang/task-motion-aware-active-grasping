"""Freeze a three-arm development experiment without copying source trees."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import subprocess
import numpy as np
import rospkg
import yaml

ROOT=Path(__file__).resolve().parents[3]
SOURCE=ROOT/'outputs/motion_cost_20261117/paired_time_v1'
METHODS={
    'depth_task':'Baseline with depth evidence and task score',
    'prior_geometry':'Shared workspace prior + geometry',
    'prior_task':'Shared workspace prior + task score',
}


def main():
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True)
    p.add_argument('--smoke',action='store_true');p.add_argument('--seed',type=int,default=2026111704)
    a=p.parse_args();out=a.output.resolve()
    if out.exists():raise FileExistsError(out)
    original=json.loads((SOURCE/'experiment_plan.json').read_text())
    prior=json.loads((ROOT/'active_grasp_project/cfg/workspace_prior.json').read_text())
    scenes={r['scene_id']:r for r in original['trials']}
    if a.smoke:scenes={k:v for k,v in scenes.items() if k=='t2_layout04_medium'}
    rng=np.random.default_rng(a.seed)
    blocks=[(s,t) for s in sorted(scenes) for t in ('top','side')]
    trials=[]
    for idx in rng.permutation(len(blocks)):
        scene,task=blocks[idx]
        for method in rng.permutation(list(METHODS)):
            row=copy.deepcopy(scenes[scene]);method=str(method)
            row.update(global_trial=len(trials)+1,scene_id=scene,task=task,repeat=1,method=method,
                method_label=METHODS[method],score_method='geometry' if method=='prior_geometry' else 'contact',
                view_library='wide',recovery=True,lazy_views=False,event_recovery=False,stability_window=12,
                information_mode='endpoint',workspace_prior=prior,use_known_free_prior=method!='depth_task',
                motion_objective=dict(weight=.25,metric='trajectory_time',rule='normalized_difference',reference_cost=1.,exponent=2.))
            trials.append(row)
    plan=copy.deepcopy(original)
    plan.update(seed=a.seed,trials=trials,planned_trials=len(trials),split='smoke' if a.smoke else 'development',
        factors=METHODS,workspace_prior=prior,
        primary_comparisons=[
            'depth_task vs prior_task: use of declared overhead free-space prior, same task score/backend; NOT an NBV-only gain.',
            'prior_geometry vs prior_task: same prior, task grasp filter, evidence gate and motion backend; only base view information score differs.'],
        unchanged=['VGN weights and online TSDF','candidate views and task filters','collision map and full-action preflight',
            '90% sampled-corridor threshold','12-frame stability and recovery arrival waits','motion time weight .25'],
        prior_scope='Fixed bounded overhead volume only. Neither hidden target shape nor object-specific obstacle positions provided online.',
        limitations=['Previously inspected four object/layout04 scenes; one repeat per condition, not generalization.',
            'The prior narrows the environmental assumptions. Do not call gains from extra prior knowledge pure algorithm improvement.',
            'No early recovery interruption, alternate grasp network, full-space reconstruction or hidden geometry added.'],
        primary_metrics=['strict clean task success/all attempts','success by 20/30/45/60 seconds',
            'paired total time on jointly clean successes','depth frames and camera actions','prior-only evidence used',
            'observation/grasp contacts and failure stage'],
        storage='One development repository; output contains settings, hashes and experiment data only.')
    out.mkdir(parents=True)
    (out/'experiment_plan.json').write_text(json.dumps(plan,ensure_ascii=False,indent=2)+'\n')
    (out/'environment.launch').write_text((SOURCE/'environment.launch').read_text())
    previous=json.loads((SOURCE/'protocol.json').read_text())
    files={ROOT/name for name in previous['source_sha256']}
    files.update((ROOT/'active_grasp_project/src').rglob('*.py'))
    for pattern in ('run_workspace*','prepare_workspace*'):
        files.update((ROOT/'active_grasp_project/scripts/legacy').glob(pattern))
    files.add(ROOT/'active_grasp_project/cfg/workspace_prior.json')
    # Bind the actual network and physical assets, not only their path strings.
    vgn=Path(rospkg.RosPack().get_path('vgn')).resolve()
    files.add(vgn/'assets/models/vgn_conv.pth')
    files.update((vgn/'src/vgn').glob('*.py'))
    files.update((ROOT/'active_grasp_original/assets/franka').rglob('*'))
    files.update((ROOT/'active_grasp_original/assets/plane').rglob('*'))
    for row in scenes.values():
        for obj in yaml.safe_load(Path(row['config']).read_text())['objects']:
            files.update(Path(obj['object_id']).rglob('*'))
    hashes={str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in sorted(files) if f.is_file()}
    protocol=dict(runs=len(trials),development_repository=str(ROOT/'active_grasp_project'),
        git_commit=subprocess.check_output(['git','-C',str(ROOT/'active_grasp_project'),'rev-parse','HEAD'],text=True).strip(),
        plan_sha256=hashlib.sha256((out/'experiment_plan.json').read_bytes()).hexdigest(),source_sha256=hashes)
    (out/'protocol.json').write_text(json.dumps(protocol,indent=2)+'\n')
    print(f'{len(trials)} trials: {out}')


if __name__=='__main__':main()
