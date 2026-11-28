"""Materialize matched v3 trials from official development or frozen paired layouts."""
import argparse
from copy import deepcopy
import json
from pathlib import Path

import yaml
from prepare import HERE, ROOT, check_assets, materialize
from random_comparison import templates


SOURCE_ROOT = ROOT.parent/'task-motion-aware-active-grasping'
ARMS = ('voi_g4_full', 'voi_g4', 'random_nbv')
# Each three successive orders put every arm in each position once.
ARM_ORDERS = tuple(order[i:] + order[:i] for order in (ARMS, ARMS[::-1]) for i in range(3))
MODES = ('paired_view', 'paired_full', 'dev3_smoke', 'paired_3arm', 'diag4_smoke')


def relocated_scene(item, config):
    scene = yaml.safe_load(config.read_text())
    for index, obj in enumerate(scene['objects']):
        original = Path(obj['object_id'])
        if index == item['target_index']:
            asset = Path('data/contact_regions/simulation') / item['object_id']
        else:
            asset = Path('benchmarks/occlusion/screens') / original.name
        if not (ROOT/asset/'model.urdf').is_file():
            raise ValueError(f'Missing layout asset {asset} for {original}')
        obj['object_id'] = str(asset)
    return scene


def append_trials(rows, item, config_name, arms):
    for arm in arms:
        row = deepcopy(item)
        row.update(global_trial=len(rows)+1, config=config_name, ablation_arm=arm,
                   observation_protocol='random_nbv' if arm == 'random_nbv' else 'voi_g4',
                   voi_early_stop=arm == 'voi_g4_full', approach_occluder_soft_rank=arm == 'voi_g4_full')
        rows.append(row)


def dev_fixture(source_root):
    rows, scenes = [], {}
    for index, item in enumerate(templates('dev', source_root)):
        scenes[item['scene_id']] = relocated_scene(item, Path(item['config']))
        item.update(method='focused', information='focused', strict_audit=True,
                    cohort='development', run_seed=item['backend_seed'])
        item['motion_objective']['weight'] = .25
        append_trials(rows, item, item['scene_id']+'.yaml', ARMS[index:]+ARMS[:index])
    reference = json.loads((HERE/'multi400.json').read_text())['reference_algorithm_commit']
    return dict(trials=rows, scenes=scenes, seed=270295, reference_algorithm_commit=reference)


def paired_fixture(source, mode, count, offset=0, reverse_order=False):
    rows, scenes = [], {}
    seen = set()
    for plan in sorted(source.glob('to_*/experiment_plan.json')):
        fixture = json.loads(plan.read_text())
        for item in fixture['trials']:
            if item['ablation_arm'] != 'lazy_g4':
                continue
            key = (item['case_id'], item['backend_seed'])
            if key in seen:
                raise ValueError(f'Duplicate frozen layout and seed {key}')
            index = len(seen)
            seen.add(key)
            if index < offset:
                continue
            if item.get('pair_number', index + 1) != index + 1:
                raise ValueError(f'Frozen pair numbering mismatch at {index + 1}')
            name = Path(item['config']).name
            scenes[item['scene_id']] = relocated_scene(item, plan.parent/name)
            if mode == 'paired_3arm':
                arms = ARM_ORDERS[index % len(ARM_ORDERS)]
            else:
                arms = ['voi_g4_full' if mode == 'paired_full' else 'voi_g4', 'random_nbv']
                if bool(index % 2) != reverse_order:
                    arms.reverse()
            append_trials(rows, item, name, arms)
            if len(seen) == offset + count:
                return dict(trials=rows, scenes=scenes, seed=fixture['seed'],
                            reference_algorithm_commit=fixture['reference_algorithm_commit'])
    raise ValueError(f'Found {len(seen)} frozen pairs under {source}, requested {count} after offset {offset}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument('stage', nargs='?', choices=MODES)
    group.add_argument('--mode', choices=MODES)
    parser.add_argument('--source', type=Path, help='Paired stages directory or development source checkout')
    parser.add_argument('--pairs', type=int, default=None)
    parser.add_argument('--pair-offset', type=int, default=None, help='Number of frozen layouts to skip')
    parser.add_argument('--start-pair', type=int)
    parser.add_argument('--end-pair', type=int)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    mode = args.mode or args.stage
    ranged = args.start_pair is not None or args.end_pair is not None
    if ranged:
        if (mode != 'paired_full' or args.pairs is not None or args.pair_offset is not None
                or args.start_pair is None or args.end_pair is None
                or not 1 <= args.start_pair <= args.end_pair):
            parser.error('Specify an inclusive positive pair range in paired_full mode')
        args.pair_offset = args.start_pair - 1
        args.pairs = args.end_pair - args.start_pair + 1
    if args.pairs is None:
        args.pairs = 30
    if args.pair_offset is None:
        args.pair_offset = 0
    if mode == 'dev3_smoke':
        fixture = dev_fixture(args.source or SOURCE_ROOT)
        default_output = ROOT/'outputs/voi_v3_dev_smoke'
    elif mode == 'diag4_smoke':
        source = args.source or SOURCE_ROOT/'outputs/lazy_random_200_20261128'
        fixture = paired_fixture(source, 'paired_full', 30)
        cases = {206, 247, 302, 360}
        rows = [r for r in fixture['trials'] if r['case_id'] in cases and r['ablation_arm'] == 'voi_g4_full']
        if len(rows) != 4 or {r['case_id'] for r in rows} != cases:
            raise ValueError('Expected four unique diagnostic cases among pairs 1..30')
        fixture['trials'] = [dict(row, global_trial=i) for i, row in enumerate(rows, 1)]
        default_output = ROOT/'outputs/voi_v3_2_diag4'
    else:
        if args.pairs < 1 or args.pair_offset < 0:
            parser.error('--pairs must be positive and --pair-offset nonnegative')
        fixture = paired_fixture(args.source or SOURCE_ROOT/'outputs/lazy_random_200_20261128', mode, args.pairs, args.pair_offset,
                                 reverse_order=ranged)
        default_output = (ROOT/f'outputs/voi_v3_3arm_{args.pairs}' if mode == 'paired_3arm'
                          else ROOT/'outputs/voi_v3'/mode)
    materialize(fixture, check_assets(), (args.output or default_output).resolve(), mode,
                trial_overrides=fixture['trials'], gui=False)


if __name__ == '__main__':
    main()
