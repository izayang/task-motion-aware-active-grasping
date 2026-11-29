"""Finish the four-arm schedule without repeating the first 15 conditions."""
import json
import sys
from pathlib import Path
import yaml

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'benchmarks/occlusion'))
from prepare import check_assets, materialize

base = ROOT / 'outputs/g4_v2_20261128'
def rows(name):
    return json.loads((base / name / 'experiment_plan.json').read_text())['trials']

short = rows('short60_balanced')
done_ids = {r['case_id'] for r in short}
remaining = [r for r in rows('1') if r['case_id'] not in done_ids]
order = {}
for r in short + remaining:
    order.setdefault(r['case_id'], []).append(r['ablation_arm'])
stage2 = rows('2')
stage2.sort(key=lambda r: (r['case_id'], -order[r['case_id']].index(r['ablation_arm'])))
all_rows = short + remaining + stage2
assert len(all_rows) == len({(r['case_id'], r['run_seed'], r['ablation_arm']) for r in all_rows}) == 240
fixture = json.loads((ROOT/'benchmarks/occlusion/multi400.json').read_text())
for name, group in [('short60_remainder', remaining), ('short120_seed2', stage2)]:
    scenes = {}
    for i, r in enumerate(group):
        scene = yaml.safe_load(Path(r['config']).read_text())
        for obj in scene['objects']:
            path = Path(obj['object_id'])
            obj['object_id'] = str(path.relative_to(ROOT)) if 'screens' in path.parts else 'data/contact_regions/simulation/'+r['object_id']
        scenes[r['scene_id']] = scene
        r.update(global_trial=i+1, config=r['scene_id']+'.yaml')
    materialize(dict(trials=group, scenes=scenes, seed=270295, reference_algorithm_commit=fixture['reference_algorithm_commit']),
                check_assets(), base/name, name, trial_overrides=group, gui=False)
