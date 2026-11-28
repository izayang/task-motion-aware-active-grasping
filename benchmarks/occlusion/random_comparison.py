"""Register matched Random-NBV and G4 trials from the frozen headless controls."""
import argparse
import copy
import hashlib
import json
from pathlib import Path

import numpy as np
import yaml
from prepare import HERE, ROOT, check_assets, materialize

PREVIOUS = ROOT / 'outputs/view_comparison_20261127/formal'
DEST = ROOT / 'outputs/random_nbv_20261128'
DOC = ROOT / 'baseline/view_comparison/batch3'


def read(p):
    return json.loads(p.read_text())


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def templates(stage, source_root=ROOT):
    previous = source_root / 'outputs/view_comparison_20261127/formal'
    if stage != 'dev':
        return [r for r in read(previous/stage/'experiment_plan.json')['trials'] if r['ablation_arm']=='focused']
    mug = read(previous/'preflight/experiment_plan.json')['trials'][0]
    driver = read(previous/'external_dev/experiment_plan.json')['trials'][0]
    spoon = next(r for r in read(source_root/'outputs/proposal_paired_20261127/experiment_plan.json')['trials']
                 if r['case_id']==352 and r['method']=='focused' and r['cohort']=='paired'
                 and not r['check_final_approach'] and not r.get('reasoned_recovery')
                 and r['motion_objective']['weight']==.25)
    return [mug, driver, spoon]


def main():
    assets = check_assets()
    old_registration = read(ROOT/'baseline/view_comparison/registration.json')
    turns = {}
    reg = dict(process_seed=270295, order_seed=20261128, random_stream_prefix=20261128,
               scorer_sha256=sha(ROOT/'cfg/contact_regions/evaluation.json'),
               reference_results_sha256=sha(ROOT/'baseline/view_comparison/final_trials.json'),
               protocol_text_sha256=sha(ROOT/'baseline/view_comparison/random_nbv_plan.md'), stages={})
    for stage in ('dev','1','2'):
        source = templates(stage)
        if stage != 'dev':
            assert sha(PREVIOUS/stage/'protocol.json') == old_registration['stage_protocol_sha256'][stage]
            assert len(source)==len({r['case_id'] for r in source})==30
            if stage=='1':
                ids = sorted(r['case_id'] for r in source)
                first = set(np.random.default_rng(20261128).permutation(ids)[:15].tolist())
                turns = {i:i in first for i in ids}
        trials, scenes = [], {}
        for item in source:
            scene = yaml.safe_load(Path(item['config']).read_text())
            for i, obj in enumerate(scene['objects']):
                path = Path(obj['object_id'])
                obj['object_id'] = str(path.relative_to(ROOT)) if 'screens' in path.parts else 'data/contact_regions/simulation/'+item['object_id']
            scenes[item['scene_id']] = scene
            if stage=='dev':
                methods=['random_nbv']
            else:
                methods=['random_nbv','focused'] if turns[item['case_id']]==(stage=='1') else ['focused','random_nbv']
            for arm in methods:
                row=copy.deepcopy(item)
                row.update(config=item['scene_id']+'.yaml', global_trial=len(trials)+1,
                           ablation_arm=arm, observation_protocol=arm,method='focused',information='focused',
                           strict_audit=True, cohort='development' if stage=='dev' else 'formal',
                           run_seed=item['backend_seed'])
                row['motion_objective']['weight']=.25
                trials.append(row)
        out=DEST/stage
        materialize(dict(trials=trials,scenes=scenes,seed=270295,
                         reference_algorithm_commit=read(HERE/'multi400.json')['reference_algorithm_commit']),
                    assets,out,stage,trial_overrides=trials,gui=False)
        reg['stages'][stage]=dict(protocol_sha256=sha(out/'protocol.json'),
                                  plan_sha256=sha(out/'experiment_plan.json'),
                                  schedule=[[r['case_id'],r['run_seed'],r['ablation_arm']] for r in trials])
    (DOC/'registration.json').write_text(json.dumps(reg,indent=2)+'\n')


if __name__=='__main__':
    main()
