"""Register and analyze paired trials for tabletop replacement and obstacle offset."""
import argparse
import csv
import json
import random
import shutil
import statistics
import xml.etree.ElementTree as ET
from collections import Counter
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

import numpy as np

from analyze_execution_evaluation import evaluate_execution_row
from analyze_paired_evaluation import ContactSuccessEvaluator, FrozenAnnotations, measure_reset_spread
from diagnose_paired_execution import ROBOT_URDF
from prepare_execution_evaluation import SCREEN_CASES
from prepare_paired_evaluation import ROOT, digest, write_json

ARMS = ('G1_A', 'G1_B', 'T1_A', 'T1_B')
COMMON = dict(execution_support_top_padding_m=.001, execution_support_replacement='covered_median',
              author_candidate_limit=4, execution_collision='observed',
              arm_configurations=False, balanced_search=False)
METRICS = ('entered_execution', 'clean_part_success', 'part_success', 'execution_contact',
           'execution_table_contact', 'execution_obstacle_contact')
BOUNDARY_CASES = (23, 53, 86)


def load(path):
    return json.loads(path.read_text())


def write_shard(source, out, baseline, plan, templates, cases, arm_definition,
                suite='collision_ab', extra_sources=()):
    out.mkdir(exist_ok=False)
    copies = {}
    for case in cases:
        original = Path(templates[case, 'G1']['config'])
        expected = baseline['source_sha256'][str(original.relative_to(ROOT))]
        if digest(original) != expected:
            raise ValueError(f'Archived fixture changed: {original}')
        path = out/original.name
        shutil.copyfile(original, path)
        copies[case] = path

    rows = []
    for case in cases:
        arms = list(arm_definition)
        random.Random(20261122+case).shuffle(arms)
        for arm in arms:
            row = dict(templates[case, arm.split('_')[0]], **arm_definition[arm])
            row.update(global_trial=len(rows)+1, config=str(copies[case]), method=arm, ablation_arm=arm,
                       comparison_suite=suite)
            rows.append(row)
    launch = ET.parse(source/'environment.launch')
    launch.find("param[@name='/bt_sim/scene']").set('value', rows[0]['config'])
    planner = out/'planner_alias.yaml'
    shutil.copyfile(source/planner.name, planner)
    for param in launch.getroot().findall('rosparam'):
        if param.get('file', '').endswith('/planner_alias.yaml'):
            param.set('file', str(planner))
    launch_path = out/'environment.launch'
    launch.write(launch_path, encoding='utf-8', xml_declaration=True)
    metric = out/'evaluation_protocol.json'
    shutil.copyfile(source/metric.name, metric)
    if digest(metric) != baseline['evaluation_protocol_sha256']:
        raise ValueError('Archived contact criterion changed')
    write_json(out/'experiment_plan.json', dict(
        experiment='Observed execution comparison', suite=suite,
        seed=plan['seed'], case_ids=list(cases), arm_definition=arm_definition,
        planned_trials=len(rows), trials=rows, parent_plan=str(source/'experiment_plan.json')))
    registered = {name for name in baseline['source_sha256'] if not name.startswith('outputs/')}
    registered.update(str(path.relative_to(ROOT)) for path in (*copies.values(), planner, launch_path))
    registered.update(extra_sources)
    registered.update({
        'scripts/part_grasp/execution_collision_ab.py',
        'scripts/part_grasp/analyze_execution_evaluation.py',
        'scripts/part_grasp/diagnose_paired_execution.py',
        'scripts/part_grasp/prepare_execution_evaluation.py',
        'src/active_grasp/observed_execution.py',
        'src/active_grasp/observed_support.py',
        'src/active_grasp/observed_motion_selection.py',
        'src/active_grasp/checked_executor.py',
        'third_party/robot_helpers/robot_helpers/ros/moveit.py',
    })
    write_json(out/'protocol.json', dict(
        plan_sha256=digest(out/'experiment_plan.json'),
        evaluation_protocol_sha256=digest(metric),
        source_sha256={name: digest(ROOT/name) for name in sorted(registered)},
    ))
    with ZipFile(out/'registered_source.zip', 'w', ZIP_DEFLATED) as archive:
        for name in sorted(registered):
            archive.write(ROOT/name, name)


def register(source, out, shards):
    source, out = source.resolve(), out.resolve()
    baseline = load(source/'protocol.json')
    plan = load(source/'experiment_plan.json')
    if digest(source/'experiment_plan.json') != baseline['plan_sha256']:
        raise ValueError('Archived plan checksum mismatch')
    if tuple(plan['case_ids']) != SCREEN_CASES or not 1 <= shards <= len(SCREEN_CASES):
        raise ValueError('Requires the original 20-scene screening registration and a valid shard count')
    templates = {(row['case_id'], row['method'][:2]): row for row in plan['trials']
                 if row['execution_collision'] == 'observed'}
    arm_definition = {arm: dict(COMMON, execution_obstacle_margin_m=.001 if arm.endswith('_B') else 0.)
                      for arm in ARMS}
    out.mkdir(exist_ok=True)
    names = []
    for i in range(shards):
        name = f'shard-{i+1}'
        write_shard(source, out/name, baseline, plan, templates, SCREEN_CASES[i::shards], arm_definition)
        names.append(name)
    write_json(out/'experiment_group.json', dict(
        archive=str(source), shards=names, case_ids=list(SCREEN_CASES), planned_trials=4*len(SCREEN_CASES),
        arm_definition=arm_definition, attempt_cap=4, action_budget_s=1.5))


def audited_rows(run, robot, verify_plan=True):
    plan = load(run/'experiment_plan.json')
    protocol = load(run/'protocol.json')
    metric = run/'evaluation_protocol.json'
    if digest(metric) != protocol['evaluation_protocol_sha256']:
        raise ValueError(f'Contact metric changed in {run}')
    if digest(run/'experiment_plan.json') != protocol['plan_sha256']:
        raise ValueError(f'Registration changed in {run}')
    rows = load(run/'trial_records.json')
    if len(rows) != plan['planned_trials']:
        raise ValueError(f'{run} has {len(rows)} of {plan["planned_trials"]} records')
    recs = {r['trial']+1: r['physics_file'] for r in load(run/'state_recordings.json')}
    annotations = FrozenAnnotations(run)
    evaluator = ContactSuccessEvaluator(load(metric), label_loader=annotations.labels)
    for row, expected in zip(rows, plan['trials'], strict=True):
        fields = ('global_trial', 'case_id', 'method', 'backend_seed', 'config')
        if verify_plan:
            fields += tuple(COMMON) + ('execution_obstacle_margin_m',)
            if 'motion_check_budget_s' in expected:
                fields += ('motion_check_budget_s',)
        if any(row[k] != expected[k] for k in fields):
            raise ValueError(f'Unexpected trial assignment in {run} at {row["global_trial"]}')
        if not verify_plan and row['case_id'] not in BOUNDARY_CASES:
            continue
        with (run/recs[row['global_trial']]).open() as f:
            physics = list(map(json.loads, f))
        if not physics:
            raise ValueError(f'No physics frames in {run}, trial {row["global_trial"]}')
        item, _ = evaluate_execution_row(row, run, physics, annotations, evaluator, robot)
        if verify_plan and any(e.get('budget_s') != expected.get('motion_check_budget_s', 1.5)
                               or len(e['candidates']) > expected['author_candidate_limit']
                               for e in row['validation_trace']):
            raise ValueError(f'Budget drift in {run} at {row["global_trial"]}')
        item['shard'] = run.name
        yield row, item


def aggregate_metrics(rows):
    return dict(n=len(rows), **{m: sum(row[m] for row in rows) for m in METRICS},
                pre_execution_stop_triggers=dict(Counter(row['pre_execution_stop_trigger']
                                                         for row in rows if not row['entered_execution'])),
                support_replacement=dict(Counter(str(row['support_replaced']) for row in rows)),
                mean_task_s=statistics.mean(row['task_s'] for row in rows),
                action_check_s_median=statistics.median(row['action_check_s'] for row in rows
                                                        if row['action_check_s'] is not None))


def scene_bootstrap(base, new, by_case, metric):
    pairs = [(case, method) for case in by_case for method in ('G1', 'T1')]
    changes = {case: sum(int(by_case[case][method+'_'+new][metric])-int(by_case[case][method+'_'+base][metric])
                         for method in ('G1', 'T1')) for case in by_case}
    gains = [(c,m) for c,m in pairs if by_case[c][m+'_'+new][metric] and not by_case[c][m+'_'+base][metric]]
    losses = [(c,m) for c,m in pairs if by_case[c][m+'_'+base][metric] and not by_case[c][m+'_'+new][metric]]
    values = np.array(list(changes.values()))
    draws = np.random.default_rng(20261122).choice(values, size=(20000, len(values)))
    ci = np.quantile(draws.mean(axis=1)/2, [.025, .975])
    return dict(pairs=len(pairs), gained=gains, lost=losses, net_count=int(values.sum()),
                paired_difference=float(values.mean()/2), scene_bootstrap_ci95=ci.tolist())


def analyze(out):
    from active_grasp.expanded_map import RobotSelfMask

    group = load(out/'experiment_group.json')
    source = Path(group['archive'])
    robot = RobotSelfMask(ROBOT_URDF)
    by_case = {case: {} for case in group['case_ids']}
    entries, records = [], []
    for name in group['shards']:
        for row, item in audited_rows(out/name, robot):
            case, arm = item['case'], item['method']
            if arm in by_case[case]:
                raise ValueError(f'Duplicate arm {case}, {arm}')
            by_case[case][arm] = item
            entries.append(item)
            records.append(row)
    if any(set(rows) != set(ARMS) for rows in by_case.values()):
        raise ValueError('Incomplete A/B scene pairing')
    for item in load(source/'execution_analysis/trials.json'):
        by_case[item['case']][item['method']] = item
    for _, item in audited_rows(source, robot, verify_plan=False):
        by_case[item['case']][item['method']] = item
    summary = dict(
        completed=len(entries), planned=group['planned_trials'],
        initialization=measure_reset_spread(records, expected_arms=len(ARMS)),
        aggregate={v:aggregate_metrics([e for e in entries if e['method'].endswith('_'+v)]) for v in ('A','B')},
        by_arm={arm:aggregate_metrics([e for e in entries if e['method']==arm]) for arm in ARMS},
        boundary_cases=[{k:r.get(k) for k in ('case','method','entered_execution','clean_part_success',
                         'any_table_contact','execution_table_contact','pre_execution_stop_trigger')}
                        for c in BOUNDARY_CASES for r in by_case[c].values()],
        contrasts={f'{new}_vs_{base}': {
            m:scene_bootstrap(base,new,by_case,m) for m in ('entered_execution','clean_part_success','part_success')}
            for base,new in [('observed','A'),('legacy','A'),('A','B'),('legacy','B')]},
    )
    summary['contrasts']['B_vs_A'].update({
        m:scene_bootstrap('A','B',by_case,m)
        for m in ('execution_contact','execution_table_contact','execution_obstacle_contact')})
    write_json(out/'summary.json', summary)
    write_json(out/'trials.json', entries)
    with (out/'trials.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(entries[0]))
        writer.writeheader()
        writer.writerows(entries)
    print(f'Analyzed {len(entries)} paired trials in {out}', flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    actions = parser.add_subparsers(required=True, dest='action')
    setup = actions.add_parser('register')
    setup.add_argument('archive', type=Path)
    setup.add_argument('out', type=Path)
    setup.add_argument('--shards', type=int, default=4)
    report = actions.add_parser('analyze')
    report.add_argument('out', type=Path)
    args = parser.parse_args()
    if args.action == 'register':
        register(args.archive, args.out, args.shards)
    else:
        analyze(args.out)
