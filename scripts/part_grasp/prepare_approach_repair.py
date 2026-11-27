"""Register the current configuration without requiring old output directories."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import zipfile
import xml.etree.ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parents[2]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True, type=Path)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--demo', action='store_true', help='Register one mug-handle condition instead of all catalog tasks')
    mode.add_argument('--evaluation', action='store_true', help='Use the saved 100 occlusion scenes and seeds')
    args = parser.parse_args()
    out = args.output.resolve()
    preset_path = ROOT/'cfg/contact_regions/approach_repair.json'
    preset = json.loads(preset_path.read_text())
    subprocess.run([sys.executable, str(Path(__file__).with_name('prepare_table_candidates.py')),
                    '--output', str(out)], check=True)
    plan = json.loads((out/'experiment_plan.json').read_text())
    fixture_path = ROOT/'cfg/contact_regions/occlusion100.json'
    fixture = json.loads(fixture_path.read_text()) if args.evaluation else None
    rows = []
    for row in fixture['trials'] if fixture else plan['trials']:
        if not row['table_refinement']:
            continue
        if args.demo and any(row[key] != value for key, value in preset['demo'].items()):
            continue
        assert row['method'] == preset['method']
        row.update(preset['runtime_overrides'])
        if fixture:
            scene = fixture['scenes'][row['scene_id']]
            for obj in scene['objects']:
                obj['object_id'] = str(ROOT/obj['object_id'])
            row['config'] = str(out/(row['scene_id']+'.yaml'))
            Path(row['config']).write_text(yaml.safe_dump(scene))
        else:
            row['backend_seed'] += preset['seed_offset']
        row.update(global_trial=len(rows)+1, ablation_arm=preset['ablation_arm'])
        rows.append(row)
    catalog = json.loads((ROOT/'data/contact_regions/catalog.json').read_text())['objects']
    expected = sum(len(obj['tasks']) for obj in catalog) * 2
    assert len(rows) == (100 if fixture else 1 if args.demo else expected)
    if fixture:
        plan['seed'] = fixture['seed']
        launch = ET.parse(out/'environment.launch')
        launch.getroot().find("param[@name='/bt_sim/scene']").set('value', rows[0]['config'])
        launch.write(out/'environment.launch', encoding='utf-8', xml_declaration=True)
    plan.update(trials=rows, planned_trials=len(rows), experiment=preset['name'],
        arm_definition={preset['ablation_arm']: 'Focused task-region and missing-contact information with observed-view evidence reuse; registered observed-obstacle transit/lift backend, alternate arm configurations and balanced candidate search. Observation-action coupling and optional pregrasp hand/route repair are disabled.'},
        controls=('Saved 100 scene layouts and seeds with current task annotations; historical cup-wall tasks merged into body. Cup part occlusion must be remeasured before a new balanced benchmark; historical task success numbers do not apply.' if fixture else f'Current {expected} smoke-test conditions, two poses per catalog task; not the historical 100-scene evaluation.')+' Four full candidate plans, nominal 1.5 s action-check budget; coarse screening uses up to 16 probes / 0.25 s within that budget.',
        limitations=preset['limits'], preset=str(preset_path.relative_to(ROOT)))
    (out/'experiment_plan.json').write_text(json.dumps(plan, ensure_ascii=False, indent=2)+'\n')
    protocol = json.loads((out/'protocol.json').read_text())
    names = set(protocol['source_sha256']) | {str(preset_path.relative_to(ROOT)), str(Path(__file__).relative_to(ROOT))}
    if fixture:
        names.add(str(fixture_path.relative_to(ROOT)))
        names.update(str(p.relative_to(ROOT)) for p in (ROOT/'cfg/contact_regions/fixtures/occlusion100').rglob('*.urdf'))
        names.update(str(Path(r['config']).relative_to(ROOT)) for r in rows)
    protocol['source_sha256'] = {n: hashlib.sha256((ROOT/n).read_bytes()).hexdigest() for n in sorted(names)}
    protocol['plan_sha256'] = hashlib.sha256((out/'experiment_plan.json').read_bytes()).hexdigest()
    (out/'protocol.json').write_text(json.dumps(protocol, indent=2)+'\n')
    with zipfile.ZipFile(out/'registered_source.zip', 'w', zipfile.ZIP_DEFLATED) as archive:
        for name in sorted(names):
            archive.write(ROOT/name, name)
    print('Registered', len(rows), 'current trials:', out)


if __name__ == '__main__':
    main()
