"""Materialize a frozen batch from the published strict G4 configurations."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import yaml
from prepare import ROOT, HERE, check_assets, materialize


def read(p):
    return json.loads(p.read_text())


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('stage', choices=['preflight','1','2','external','external_dev'])
    parser.add_argument('output',type=Path)
    args = parser.parse_args()
    schedule = read(ROOT/'baseline/observation_schedule.json')
    strict = ROOT/'results/strict_main_20261127/registration.json'
    assert hashlib.sha256(strict.read_bytes()).hexdigest()==schedule['source_registration_sha256']
    registration = read(strict)
    scenes = registration['scenes'].copy()
    dev = args.stage in ('preflight','external_dev')
    stages = ('1','2') if args.stage=='external' else (args.stage,)
    trials, overrides = [], []
    def add(template,method,sign,seed):
        row=copy.deepcopy(template)
        info = method if method in ('region','geometry') else 'focused'
        row.update(global_trial=len(trials)+1,ablation_arm=method,method=info,information=info,
                   observation_protocol=method,arc_sign=sign,run_seed=seed,backend_seed=seed,
                   check_final_approach=False,strict_audit=True,cohort='development' if dev else 'formal')
        if method == 'gcn':
            row['motion_objective']['weight'] = 0.
        row['config']=row['scene_id']+'.yaml'
        trials.append(row)
        overrides.append(row.copy())
    if dev:
        raw=read(ROOT/'outputs/proposal_paired_20261127/experiment_plan.json')
        if args.stage=='preflight':
            row=next(r for r in raw['trials'] if r['case_id']==203 and r['method']=='focused' and r['cohort']=='paired' and not r.get('reasoned_recovery') and not r['check_final_approach'] and r['motion_objective']['weight']==.25)
            scene=yaml.safe_load(Path(row['config']).read_text())
            for o in scene['objects']:
                path=Path(o['object_id'])
                o['object_id']=str(path.relative_to(ROOT)) if 'screens' in path.parts else 'data/contact_regions/simulation/'+row['object_id']
            scenes[row['scene_id']]=scene
            for method in ('stationary','fixed_early','fixed_full'): add(row, method,-1,270214)
        else:
            suite=read(HERE/'multi400.json')
            geom=next(r for r in suite['trials'] if r['case_id']==11 and r['part_task']=='handle')
            ref=next(r.copy() for r in read(ROOT/'outputs/strict_main_20261127/batch1/experiment_plan.json')['trials'] if r['ablation_arm']=='G4' and r['object_id']==geom['object_id'] and r['part_task']=='handle')
            ref.update(case_id=11,scene_id=geom['scene_id'],task='unconstrained')
            scenes[ref['scene_id']]=suite['scenes'][ref['scene_id']]
            add(ref,'gcn',1,270022)
    else:
        for stage in stages:
            rows=read(ROOT/f'outputs/strict_main_20261127/batch{stage}/experiment_plan.json')['trials']
            templates={r['case_id']:r for r in rows if r['ablation_arm']=='G4'}
            for block in schedule['batches'][stage]:
                row=templates[block['case']]
                assert block['seed']==row['run_seed']
                if args.stage=='external' and (row['object_id'],row['part_task'])!=('043_phillips_screwdriver','handle'):
                    continue
                for method in (['gcn'] if args.stage=='external' else block['methods']):
                    add(row,method,block['arc_sign'],block['seed'])
    materialize(dict(trials=trials,scenes=scenes,seed=trials[0]['run_seed'],
                     reference_algorithm_commit=read(HERE/'multi400.json')['reference_algorithm_commit']),
                check_assets(),args.output.resolve(),args.stage,trial_overrides=overrides,gui=False)

if __name__=='__main__':
    main()
