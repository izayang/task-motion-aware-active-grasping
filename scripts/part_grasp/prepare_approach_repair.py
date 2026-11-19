"""Register the current configuration without requiring old output directories."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import zipfile

ROOT = Path(__file__).resolve().parents[2]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--demo', action='store_true', help='Register one mug-handle condition instead of all 22')
    args = parser.parse_args()
    out = args.output.resolve()
    preset_path = ROOT/'cfg/contact_regions/approach_repair.json'
    preset = json.loads(preset_path.read_text())
    subprocess.run([sys.executable, str(Path(__file__).with_name('prepare_table_candidates.py')),
                    '--output', str(out)], check=True)
    plan = json.loads((out/'experiment_plan.json').read_text())
    rows = []
    for row in plan['trials']:
        if not row['table_refinement']:
            continue
        if args.demo and any(row[key] != value for key, value in preset['demo'].items()):
            continue
        assert row['method'] == preset['method']
        row.update(preset['runtime_overrides'])
        row['backend_seed'] += preset['seed_offset']
        row.update(global_trial=len(rows)+1, ablation_arm=preset['ablation_arm'])
        rows.append(row)
    assert len(rows) == (1 if args.demo else 22)
    plan.update(trials=rows, planned_trials=len(rows), experiment=preset['name'],
        arm_definition={preset['ablation_arm']: 'Task NBV and motion costs, direction-diverse candidates, and contact-preserving orientation/depth refinement; same neural scoring and execution checks.'},
        controls='Current configuration on the existing 22 smoke-test fixtures, not the reported 100-scene evaluation. 64 candidate tracks, 16 IK attempts and 8 feasible candidates.',
        limitations=preset['limits'], preset=str(preset_path.relative_to(ROOT)))
    (out/'experiment_plan.json').write_text(json.dumps(plan, ensure_ascii=False, indent=2)+'\n')
    protocol = json.loads((out/'protocol.json').read_text())
    names = set(protocol['source_sha256']) | {str(preset_path.relative_to(ROOT)), str(Path(__file__).relative_to(ROOT))}
    protocol['source_sha256'] = {n: hashlib.sha256((ROOT/n).read_bytes()).hexdigest() for n in sorted(names)}
    protocol['plan_sha256'] = hashlib.sha256((out/'experiment_plan.json').read_bytes()).hexdigest()
    (out/'protocol.json').write_text(json.dumps(protocol, indent=2)+'\n')
    with zipfile.ZipFile(out/'registered_source.zip', 'w', zipfile.ZIP_DEFLATED) as archive:
        for name in sorted(names):
            archive.write(ROOT/name, name)
    print('Registered', len(rows), 'current trials:', out)


if __name__ == '__main__':
    main()
