"""Materialize the three development cases or a balanced four-arm pilot."""
import argparse
import copy
import json
from itertools import permutations
from pathlib import Path
import random

import yaml
from random_comparison import templates
from prepare import HERE, ROOT, check_assets, materialize


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('stage', choices=['dev', '1', '2'])
    args = parser.parse_args()
    dev = args.stage == 'dev'
    rows = templates(args.stage)
    rng = random.Random(271129)
    arms = ('focused', 'lazy', 'combined', 'random_nbv')
    # Complement the order at seed 2. Across both seeds each arm has the
    # same number of early and late positions within each paired layout.
    orders = list(permutations(arms))
    rng.shuffle(orders)
    scenes, trials = {}, []
    for i, item in enumerate(sorted(rows, key=lambda r: r['case_id'])):
        scene = yaml.safe_load(Path(item['config']).read_text())
        for obj in scene['objects']:
            path = Path(obj['object_id'])
            obj['object_id'] = str(path.relative_to(ROOT)) if 'screens' in path.parts else 'data/contact_regions/simulation/' + item['object_id']
        scenes[item['scene_id']] = scene
        order = ('combined',) if dev else orders[i % len(orders)]
        if args.stage == '2':
            order = order[::-1]
        for arm in order:
            row = copy.deepcopy(item)
            row.update(config=item['scene_id']+'.yaml', global_trial=len(trials)+1, ablation_arm=arm,
                       observation_protocol='lazy_g4' if arm in ('lazy','combined') else arm,
                       approach_backup=arm=='combined', method='focused', information='focused',
                       strict_audit=True, run_seed=item['backend_seed'], cohort='development' if dev else 'pilot')
            trials.append(row)
    fixture = json.loads((HERE/'multi400.json').read_text())
    materialize(dict(trials=trials, scenes=scenes, seed=270295, reference_algorithm_commit=fixture['reference_algorithm_commit']),
                check_assets(), ROOT/'outputs/g4_v2_20261128'/args.stage, args.stage, trial_overrides=trials, gui=False)


if __name__ == '__main__':
    main()
