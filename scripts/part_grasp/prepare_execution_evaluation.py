"""Register the four paired grasp-execution arms from the frozen camera-fix run."""
import argparse
import copy
import json
import random
import shutil
import xml.etree.ElementTree as ET
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

from prepare_paired_evaluation import ROOT, digest, write_json

SCREEN_CASES = (2, 4, 10, 16, 22, 23, 25, 30, 44, 45, 53, 57, 62, 63, 68, 76, 84, 86, 91, 98)
SMOKE_CASES = (2, 23, 53)
ARMS = tuple(f'{method}_{mode}' for method in ('G1', 'T1') for mode in ('legacy', 'observed'))
ORDER_SEED = 20261121
GOALS = dict(clean_part_success=50, part_success=84, max_execution_contacts=40, max_mean_task_s=26)


def register(source, out, suite):
    source, out = source.resolve(), out.resolve()
    out.relative_to(ROOT)
    protocol = json.loads((source/'protocol.json').read_text())
    archive_plan = source/'experiment_plan.json'
    if digest(archive_plan) != protocol['plan_sha256']:
        raise ValueError('Archived experiment plan checksum mismatch')
    prior = json.loads(archive_plan.read_text())
    templates = {(row['case_id'], row['method']): row for row in prior['trials']
                 if row['method'] in ('G1', 'T1')}
    if len(templates) != 200:
        raise ValueError('Requires the completed 100-scene G1/T1 registration')
    cases = tuple(sorted({case for case, _ in templates}))
    if suite == 'screening':
        cases = SCREEN_CASES
    elif suite == 'smoke':
        cases = SMOKE_CASES
    out.mkdir(parents=True, exist_ok=False)
    sources = {name for name in protocol['source_sha256'] if not name.startswith('outputs/')}
    rows = []
    for case in cases:
        case_arms = list(ARMS)
        random.Random(ORDER_SEED+case).shuffle(case_arms)
        config = Path(templates[case, 'G1']['config'])
        new_config = out/config.name
        if digest(config) != protocol['source_sha256'][str(config.relative_to(ROOT))]:
            raise ValueError(f'Archived fixture checksum mismatch: {config}')
        shutil.copyfile(config, new_config)
        sources.add(str(new_config.relative_to(ROOT)))
        for arm in case_arms:
            method, mode = arm.split('_')
            row = copy.deepcopy(templates[case, method])
            if Path(row['config']) != config:
                raise ValueError(f'Archived arm had a different scene file: {case} {method}')
            row.update(global_trial=len(rows)+1, config=str(new_config), ablation_arm=arm,
                       method=arm, execution_collision=mode, record_execution_trajectories=True,
                       comparison_suite=suite)
            rows.append(row)
    launch = ET.parse(source/'environment.launch')
    root = launch.getroot()
    root.find("param[@name='/bt_sim/scene']").set('value', rows[0]['config'])
    planner = out/'planner_alias.yaml'
    shutil.copyfile(source/planner.name, planner)
    for param in root.findall('rosparam'):
        if param.get('file', '').endswith('/planner_alias.yaml'):
            param.set('file', str(planner))
    launch.write(out/'environment.launch', encoding='utf-8', xml_declaration=True)
    metric = out/'evaluation_protocol.json'
    shutil.copyfile(source/metric.name, metric)
    if digest(metric) != protocol['evaluation_protocol_sha256']:
        raise ValueError('Archived contact metric checksum mismatch')
    plan = dict(experiment='Paired G1/T1 collision-checked grasp execution', seed=prior['seed'],
                suite=suite, order_seed=ORDER_SEED, case_ids=list(cases), screening_cases=list(SCREEN_CASES),
                live_gui=prior.get('live_gui', False),
                arm_definition={arm: dict(information=templates[cases[0], arm[:2]]['information'],
                    camera_motion_weight=.25, execution_collision=arm.split('_')[1],
                    target_collision_geometry='observed_surface_voxels' if arm.endswith('_observed')
                    else 'archived_empty_diagnostic',
                    fitted_support_geometry=arm.endswith('_observed')) for arm in ARMS},
                engineering_targets_for_100_scenes=GOALS, planned_trials=len(rows), trials=rows,
                parent_plan=str(archive_plan), parent_plan_sha256=digest(archive_plan))
    write_json(out/'experiment_plan.json', plan)
    sources.update({
        str(planner.relative_to(ROOT)), str((out/'environment.launch').relative_to(ROOT)),
        'src/active_grasp/observed_execution.py', 'scripts/part_grasp/prepare_execution_evaluation.py',
        'scripts/part_grasp/diagnose_paired_execution.py', 'scripts/part_grasp/analyze_execution_evaluation.py',
        'scripts/part_grasp/analyze_paired_evaluation.py',
    })
    protocol.update(plan_sha256=digest(out/'experiment_plan.json'),
                    source_sha256={name: digest(ROOT/name) for name in sorted(sources)})
    write_json(out/'protocol.json', protocol)
    with ZipFile(out/'registered_source.zip', 'w', ZIP_DEFLATED) as archive:
        for name in sorted(sources):
            archive.write(ROOT/name, name)
    print(f'{suite}: {len(cases)} scenes and {len(rows)} trials registered in {out}', flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--suite', choices=('smoke', 'screening', 'full'), required=True)
    args = parser.parse_args()
    register(args.source, args.output, args.suite)
