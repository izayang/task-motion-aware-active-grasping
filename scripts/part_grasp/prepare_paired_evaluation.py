"""Register paired NBV experiments using the saved current-version fixtures."""

import argparse
import copy
import hashlib
import json
import random
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from zipfile import ZipFile

ROOT = Path(__file__).resolve().parents[2]
PILOT_CASES = (1, 7, 4, 2, 11, 8, 21, 23, 39, 40, 22, 24)
ARMS = {
    'original': ('geometry', 0.0),
    'G0': ('geometry', 0.0),
    'T0': ('focused', 0.0),
    'G1': ('geometry', 0.25),
    'T1': ('focused', 0.25),
}
AUTHOR_FILES = [
    'src/active_grasp/controller.py',
    'src/active_grasp/nbv.py',
    'src/active_grasp/policy.py',
    'src/active_grasp/simulation.py',
    'scripts/bt_sim_node.py',
]


def write_json(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2) + '\n')


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def recording_batches(run):
    batches = []
    seen = set()
    while True:
        if run in seen:
            raise ValueError(f'Repeated recording directory: {run}')
        seen.add(run)
        plan_path = run/'experiment_plan.json'
        saved_plan = json.loads(plan_path.read_text())
        protocol = json.loads((run/'protocol.json').read_text())
        if digest(plan_path) != protocol['plan_sha256']:
            raise ValueError(f'Experiment plan changed: {run}')
        batches.append((run, saved_plan))
        if 'previous_batch' not in saved_plan:
            return list(reversed(batches))
        run = Path(saved_plan['previous_batch']).resolve()
        if digest(run/'protocol.json') != saved_plan['previous_protocol_sha256']:
            raise ValueError(f'Previous protocol changed: {run}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--suite', choices=('pilot', 'full', 'compatibility'), required=True)
    parser.add_argument('--gui', action='store_true')
    parser.add_argument('--resume-from', type=Path)
    args = parser.parse_args()
    out = args.output.resolve()
    out.relative_to(ROOT)
    author = ROOT/'baseline/active_grasp'
    for name in AUTHOR_FILES:
        if digest(author/name) != digest(ROOT/name):
            raise RuntimeError(f'Original ActiveGrasp source mismatch: {name}')

    subprocess.run([
        sys.executable, str(ROOT/'scripts/part_grasp/prepare_approach_repair.py'),
        '--evaluation', '--output', str(out),
    ], cwd=ROOT, check=True)
    plan_path = out/'experiment_plan.json'
    plan = json.loads(plan_path.read_text())
    templates = {row['case_id']: row for row in plan['trials']}
    cases = tuple(sorted(templates)) if args.suite == 'full' else PILOT_CASES
    if args.suite == 'compatibility':
        cases = cases[:1]
    rng = random.Random(20261120)
    rows = []
    for case in cases:
        methods = list(ARMS)
        rng.shuffle(methods)
        for method in methods:
            row = copy.deepcopy(templates[case])
            information, weight = ARMS[method]
            row['motion_objective']['weight'] = weight
            row.update(
                global_trial=len(rows)+1, method=method, ablation_arm=method,
                information=information, comparison_suite=args.suite,
            )
            if method == 'original':
                row.update(backend='vgn', motion_feasibility=False, bounded_execution=False,
                           candidate_screening=False, grasp_execution_profile='original')
            rows.append(row)

    plan.update(
        experiment='Paired task information and camera motion cost comparison',
        suite=args.suite, live_gui=args.gui, case_ids=list(cases),
        trials=rows, planned_trials=len(rows),
        arm_definition={name: dict(information=mode, camera_motion_weight=weight)
                        for name, (mode, weight) in ARMS.items()},
        controls='Original author NBV/VGN/controller with the shared frozen scene and physics recorder. '
                 'The four extension arms differ only in view information and camera motion weight. '
                 'All methods use the same scene/init, target, recording and offline contact criterion.',
        order_seed=20261120,
    )
    if args.resume_from:
        previous = args.resume_from.resolve()
        count = 0
        keys = ('case_id', 'method', 'backend_seed', 'information', 'motion_objective')
        for batch_dir, saved_plan in recording_batches(previous):
            completed = json.loads((batch_dir/'trial_records.json').read_text())
            saved_rows = saved_plan['trials']
            if (args.suite != 'full' or saved_plan['suite'] != 'full'
                    or saved_plan['seed'] != plan['seed']
                    or saved_plan.get('previous_completed', 0) != count
                    or len(saved_rows) != len(rows) - count
                    or len(completed) > len(saved_rows)
                    or int((batch_dir/'completed_trials.txt').read_text()) != len(completed)):
                raise ValueError(f'Invalid continuation checkpoint: {batch_dir}')
            for old_rows in (saved_rows, completed):
                for local_trial, old in enumerate(old_rows, start=1):
                    new = rows[count + local_trial - 1]
                    if (old['global_trial'] != local_trial
                            or old.get('original_trial', local_trial) != new['global_trial']
                            or any(old[key] != new[key] for key in keys)):
                        raise ValueError(f'Scene, settings or trial identity changed: {batch_dir}, {local_trial}')
            count += len(completed)
        if not 0 < count < len(rows):
            raise ValueError('A continuation requires an incomplete full batch')
        total = len(rows)
        rows = rows[count:]
        for number, row in enumerate(rows, start=1):
            row.update(original_trial=row['global_trial'], global_trial=number)
        plan.update(trials=rows, planned_trials=len(rows), total_planned_trials=total,
                    previous_batch=str(previous), previous_completed=count,
                    previous_protocol_sha256=digest(previous/'protocol.json'),
                    continuation_change='Handle sparse and support-only local TSDF in the extended observed map.')
    write_json(plan_path, plan)
    launch = out/'environment.launch'
    tree = ET.parse(launch)
    tree.getroot().find("param[@name='/bt_sim/scene']").set('value', rows[0]['config'])
    if args.gui:
        node = next(item for item in tree.getroot().iter('node') if item.get('name') == 'bt_sim')
        ET.SubElement(node, 'param', {'name': 'gui', 'value': 'true', 'type': 'bool'})
    tree.write(launch, encoding='utf-8', xml_declaration=True)

    protocol_path = out/'protocol.json'
    protocol = json.loads(protocol_path.read_text())
    sources = set(protocol['source_sha256']) | {
        str(Path(__file__).resolve().relative_to(ROOT)), 'runtime/efficiency/run_trials.py',
        'runtime/efficiency/record_sim.py', 'runtime/baseline/observe_sim.py',
    }
    protocol['source_sha256'] = {name: digest(ROOT/name) for name in sorted(sources)}
    protocol['plan_sha256'] = digest(plan_path)
    protocol['repo_commit'] = subprocess.check_output(
        ['git', 'rev-parse', 'HEAD'], cwd=ROOT, text=True).strip()
    protocol['author_commit'] = subprocess.check_output(
        ['git', '-C', str(author), 'rev-parse', 'HEAD'], text=True).strip()
    write_json(protocol_path, protocol)
    with ZipFile(out/'registered_source.zip', 'w') as archive:
        for name in protocol['source_sha256']:
            archive.write(ROOT/name, name)
    print(f'Paired {args.suite}: {len(cases)} scenes, {len(rows)} trials in {out}', flush=True)


if __name__ == '__main__':
    main()
