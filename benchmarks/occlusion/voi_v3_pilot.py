"""Materialize counterbalanced, paired v3 stages from frozen lazy_random_200 layouts."""
import argparse
from copy import deepcopy
import json
from pathlib import Path

import yaml
from prepare import ROOT, check_assets, materialize


def paired_fixture(source, mode, count):
    rows, scenes = [], {}
    seen = set()
    plans = sorted(source.glob('to_*/experiment_plan.json'))
    full = mode == 'paired_full'
    for plan in plans:
        fixture = json.loads(plan.read_text())
        for item in fixture['trials']:
            if item['ablation_arm'] != 'lazy_g4':
                continue
            key = (item['case_id'], item['backend_seed'])
            if key in seen:
                raise ValueError(f'Duplicate frozen layout and seed {key}')
            seen.add(key)
            name = Path(item['config']).name
            scene = yaml.safe_load((plan.parent/name).read_text())
            for index, obj in enumerate(scene['objects']):
                path = Path(obj['object_id'])
                if index == item['target_index']:
                    obj['object_id'] = 'data/contact_regions/simulation/' + item['object_id']
                else:
                    obj['object_id'] = str(Path('benchmarks/occlusion/screens') / path.name)
                if not (ROOT/obj['object_id']/'model.urdf').is_file():
                    raise ValueError(f'Missing layout asset {path}')
            scenes[item['scene_id']] = scene
            arms = ['voi_g4_full' if full else 'voi_g4', 'random_nbv']
            if len(seen) % 2 == 0:
                arms.reverse()
            for arm in arms:
                row = deepcopy(item)
                row.update(global_trial=len(rows)+1, config=name, ablation_arm=arm,
                           observation_protocol='random_nbv' if arm == 'random_nbv' else 'voi_g4',
                           voi_early_stop=full and arm != 'random_nbv',
                           approach_occluder_soft_rank=full and arm != 'random_nbv')
                rows.append(row)
            if len(seen) == count:
                return dict(trials=rows, scenes=scenes, seed=fixture['seed'],
                            reference_algorithm_commit=fixture['reference_algorithm_commit'])
    raise ValueError(f'Found {len(seen)} frozen pairs under {source}, requested {count}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=['paired_view','paired_full'])
    parser.add_argument('--source', type=Path, default=ROOT.parent/'task-motion-aware-active-grasping'/
                        'outputs/lazy_random_200_20261128')
    parser.add_argument('--pairs', type=int, choices=(30, 200), default=30)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    fixture = paired_fixture(args.source, args.mode, args.pairs)
    output = args.output or ROOT/'outputs/voi_v3'/args.mode
    materialize(fixture, check_assets(), output.resolve(), args.mode,
                trial_overrides=fixture['trials'], gui=False)


if __name__ == '__main__':
    main()
