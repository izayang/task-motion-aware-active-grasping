"""Register the paired cup-handle/spoon-bowl pilot without reading outcomes."""
import argparse
import copy
import json
import math
from pathlib import Path
import random

from prepare import HERE, ROOT, check_assets, materialize, sha


ARMS = {
    'original': ('original', 'geometry', 0.),
    'geometry_0': ('geometry', 'geometry', 0.),
    'geometry_025': ('geometry', 'geometry', .25),
    'focused_0': ('focused', 'focused', 0.),
    'focused_025': ('focused', 'focused', .25),
    'final_approach': ('focused', 'focused', .25),
    'reasoned_recovery': ('focused', 'focused', .25),
}


def register(out):
    assets = check_assets()
    for name in ('nbv', 'policy', 'controller'):
        path = Path('src/active_grasp') / (name + '.py')
        if sha(ROOT/path) != sha(ROOT/'baseline/active_grasp'/path):
            raise ValueError('Upstream baseline source mismatch: ' + str(path))
    seed = 20261127
    rng = random.Random(seed)
    source = json.loads((HERE/'multi400.json').read_text())
    fixtures = source['trials']
    scenes, trials, overrides = {}, [], []
    for object_id, part in [('025_mug','handle'), ('polyhaven_wooden_spoon','bowl')]:
        for index, band in enumerate(['light', 'moderate', 'heavy']):
            population = sorted((r for r in fixtures if r['object_id']==object_id and
                r['part_task']==part and r['band']==band and r['case_origin']=='new_seeded_layout'),
                key=lambda r: r['case_id'])
            parent = rng.choice(population)
            scene = copy.deepcopy(source['scenes'][parent['scene_id']])
            yaw = rng.choice([-1,1]) * rng.uniform(8.,20.)
            co, si = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
            dx, dy = rng.uniform(-.01,.01), rng.uniform(-.01,.01)
            for obj in scene['objects']:
                x, y, z = obj['xyz']
                obj['xyz'] = [co*x-si*y+dx, si*x+co*y+dy, z]
                obj['rpy'][2] += yaw
            scene_id = f"pilot_{parent['case_id']:03d}_{object_id}"
            scenes[scene_id] = scene
            conditions = [(arm, 'paired', part, 'unconstrained') for arm in ARMS]
            if index==0:
                conditions.extend((arm,'repeat',part,'unconstrained') for arm in
                                  ['focused_025','reasoned_recovery'])
                if object_id=='025_mug':
                    conditions.extend((arm,'instruction','body',direction) for arm in
                                      ['original','focused_025'] for direction in ['unconstrained','side','top'])
            rng.shuffle(conditions)
            for arm, cohort, task_part, direction in conditions:
                row = copy.deepcopy(parent)
                row.update(global_trial=len(trials)+1,scene_id=scene_id,config=scene_id+'.yaml',
                    case_id=parent['case_id'],source_case_id=parent['case_id'],case_origin='rotated_translated_layout',
                    parent_band=band,band='unmeasured',calibration_occlusion=None,calibration_part_occlusion=None,
                    task=direction,part_task=task_part,backend_seed=seed+parent['case_id'],
                    repeat=int(cohort=='repeat')+1,ablation_arm=arm,cohort=cohort)
                if task_part=='body':
                    row.update(allowed_parts=[2],part_task_name='Mug body')
                method, information, weight = ARMS[arm]
                overrides.append(dict(method=method, information=information,
                    motion_objective=dict(row['motion_objective'],weight=weight),
                    reasoned_recovery=arm=='reasoned_recovery',check_final_approach=arm=='final_approach'))
                trials.append(row)
    fixture = dict(schema_version=1,seed=seed,trials=trials,scenes=scenes,
        reference_algorithm_commit=source['reference_algorithm_commit'],
        primary='Stable pickup and v3 bilateral part audit and actual direction when constrained',
        secondary='Primary and no recorded robot–occluder, robot–table or nonfinger–target contact during task',
        design='Seven arms paired on six new transformations of known layouts, four repeat trials and six instruction trials; no outcome selection. Original uses upstream planner, grasp filter and stopping rule. All other arms use the released backend. Timings include all attempts, excluding reset.')
    materialize(fixture, assets, out, 'proposal-pilot', trial_overrides=overrides)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    register(parser.parse_args().output.resolve())
