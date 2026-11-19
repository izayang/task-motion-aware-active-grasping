"""GitHub speedup baseline with only the table-height input varied.

The current five-object catalog supplies part tasks. The two arms share every
online module, scene, annotation, network seed, stopping rule and physical model.
"""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import zipfile

import yaml
from contact_success import default_protocol

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'src/active_grasp'))
from known_environment import parse_known_table

BASE = 'e1bd94aa1b09baca5f74eccd63a4cbaf76058fe6'
METHOD = 'gg_focus_support_best_fast_nomap'


def dump(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2)+'\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--arms', nargs='+', choices=['github_estimate', 'known'],
                        default=['github_estimate', 'known'])
    parser.add_argument('--repeats', type=int, default=1)
    args = parser.parse_args()
    assert args.repeats > 0
    out = args.output.resolve()
    assert not out.exists()
    objects = ['025_mug', '043_phillips_screwdriver', 'polyhaven_wooden_spoon',
               '006_mustard_bottle', '040_large_marker']
    catalog = json.loads((ROOT/'data/contact_regions/catalog.json').read_text())['objects']
    assert {o['object_id'] for o in catalog} == set(objects)
    tasks = list(dict.fromkeys(t['id'] for o in catalog for t in o['tasks']))
    subprocess.run([sys.executable, str(Path(__file__).with_name('prepare_graspgen.py')),
        '--output', str(out), '--objects', *objects, '--tasks', *tasks,
        '--yaw', '0', '90', '--occlusion', 'external', '--methods', METHOD,
        '--repeats', str(args.repeats), '--finger-contact-guard', '--table-source', 'github_estimate'], check=True)
    plan = json.loads((out/'experiment_plan.json').read_text())
    fixtures_path = ROOT/'cfg/contact_regions/github_speedup_fixtures.json'
    fixtures = json.loads(fixtures_path.read_text())
    for name in {Path(t['config']).name for t in plan['trials']}:
        scene = copy.deepcopy(fixtures['scenes'][name])
        for obj in scene['objects']:
            obj['object_id'] = str(out/'occluder' if obj['object_id']=='@occluder'
                                   else ROOT/obj['object_id'])
        (out/name).write_text(yaml.safe_dump(scene))
    (out/'occluder/model.urdf').write_text(fixtures['occluder_urdf'])
    table_path = ROOT/'cfg/contact_regions/known_table.json'
    table = parse_known_table(json.loads(table_path.read_text()))
    rows = []
    for index, template in enumerate(plan['trials']):
        shift = index % len(args.arms)
        for arm in args.arms[shift:]+args.arms[:shift]:
            row = copy.deepcopy(template)
            row.update(global_trial=len(rows)+1, table_source=arm,
                       known_table_prior=table if arm=='known' else None)
            rows.append(row)
    plan.update(trials=rows, planned_trials=len(rows), github_base_commit=BASE,
        experiment='GitHub speedup + explicit known table; five active objects, paired table-input control',
        arm_definition=dict(github_estimate='GitHub depth-based table estimate, no later repair',
                            known='Same system, supplied table z=0.2m for the existing soft cost'),
        controls='Same GraspGen, focused task NBV, camera motion weight .25, 12-frame stability, quality .8, four-candidate full-action preflight, empty grasp planning map, camera planning map, physics, initial state and visible labels. Only table-height input changes.',
        collision_interpretation='Physical contacts remain on. Occluder contact alone is not failure. Report unintended target displacement/rotation before closure separately from normal grasp closure/lift and initial settling.',
        label_scope='Approved two-part spoon labels retained; marker replaces retired spatula; hammer remains excluded.',
        outcome_scope='Fixed development fixtures, one seed per condition unless repeats>1; not the earlier 16-trial cohort and not an original-paper baseline.')
    dump(out/'experiment_plan.json', plan)
    dump(out/'evaluation_protocol.json', default_protocol())
    protocol = json.loads((out/'protocol.json').read_text())
    names = set(protocol['source_sha256'])
    names.update(str(p.relative_to(ROOT)) for p in (fixtures_path, table_path,
        ROOT/'cfg/contact_regions/evaluation.json', ROOT/'data/contact_regions/catalog.json'))
    protocol.update(source_sha256={n:hashlib.sha256((ROOT/n).read_bytes()).hexdigest() for n in sorted(names)},
        plan_sha256=hashlib.sha256((out/'experiment_plan.json').read_bytes()).hexdigest(),
        evaluation_protocol_sha256=hashlib.sha256((out/'evaluation_protocol.json').read_bytes()).hexdigest(),
        github_base_commit=BASE)
    dump(out/'protocol.json', protocol)
    with zipfile.ZipFile(out/'registered_source.zip', 'w', zipfile.ZIP_DEFLATED) as archive:
        for name in sorted(names):
            archive.write(ROOT/name, name)
    print('Registered', len(rows), 'paired trials', out)


if __name__ == '__main__':
    main()
