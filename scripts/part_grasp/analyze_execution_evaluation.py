"""Analyze the four paired execution arms with frozen part labels and scene-level CIs."""
import argparse
import csv
import json
import statistics
from collections import Counter
from pathlib import Path

import numpy as np

from analyze_paired_evaluation import (ContactSuccessEvaluator, FrozenAnnotations,
    evaluate, load, measure_reset_spread)
from diagnose_paired_execution import LINKS, ROBOT_URDF, robot_contact, selected_validation, stage_at
from diagnose_paired_execution import SURFACE_RADIUS_M, visibility
from prepare_execution_evaluation import ARMS, GOALS
from prepare_paired_evaluation import digest, write_json

ACTIVE_PHASES = {'observation', 'observation_motion', 'view_planning', 'grasp_validation', 'grasp_execution'}
CONTRASTS = (
    ('G1_legacy', 'G1_observed'), ('T1_legacy', 'T1_observed'),
    ('G1_legacy', 'T1_legacy'), ('G1_observed', 'T1_observed'),
)


def strict_contacts(row, frames, robot, contact_bodies=None):
    """Both arms allow target fingers only in the last centimeter and after closure."""
    log = row['executor']
    events = {e['stage']: e['epoch_s'] for e in log.get('execution_events', [])}
    terminal_start = events.get('closure_start')
    target = log.get('target_ee_xyz_m')
    approach_started = events.get('approach_start')
    first = None
    first_execution = None
    execution_contact = False
    for frame in frames:
        if frame['phase'] not in ACTIVE_PHASES:
            continue
        epoch = frame['epoch_s']
        if (frame['phase'] == 'grasp_execution' and target is not None
                and approach_started is not None and approach_started <= epoch
                and (terminal_start is None or epoch < terminal_start)
                and any(c['body_a'] == frame['target_uid'] or c['body_b'] == frame['target_uid']
                        for c in frame['contacts'])):
            pose = robot.transforms(frame['joints'][:7])[log['ee_link']]
            if np.linalg.norm(pose[:3, 3]-target) <= .01:
                terminal_start = epoch
        for body, link, point in robot_contact(frame, require_legal_phase=True, terminal_start=terminal_start):
            kind = ('table' if body == frame['support_uid'] else 'target'
                    if body == frame['target_uid'] else 'occluder')
            stage = stage_at(epoch, events) if frame['phase'] == 'grasp_execution' else frame['phase']
            evidence = dict(stage=stage, body=kind, bullet_body_id=body,
                            robot_link=LINKS[link] if 0 <= link < len(LINKS) else str(link),
                            xyz_m=point, physics_step=frame['step'])
            if first is None:
                first = evidence
            if contact_bodies is not None:
                contact_bodies.setdefault(frame['phase'], set()).add(kind)
            if frame['phase'] == 'grasp_execution':
                execution_contact = True
                if first_execution is None:
                    first_execution = evidence
    return first, first_execution, execution_contact


def evaluate_execution_row(row, run, physics, annotations, evaluator, robot):
    item = evaluate(row, run, physics, annotations, evaluator)
    bodies = {}
    first, first_execution, execution_contact = strict_contacts(row, physics, robot, bodies)
    event, _ = selected_validation(row)
    checks = row['validation_trace']
    validation = event or (checks[-1] if checks else {})
    attempts = validation.get('candidates', [])
    entered = any(e['phase'] == 'grasp_execution' for e in row['phase_events'])
    support = validation.get('map', {}).get('execution_support', {})
    item.update(
        clean_part_success=item['part_success'] and first is None,
        archived_clean_part_success=item['part_success'] and not any(
            item[k] for k in ('observation_contact', 'grasp_execution_contact')),
        execution_contact=execution_contact,
        execution_table_contact='table' in bodies.get('grasp_execution', ()),
        execution_obstacle_contact='occluder' in bodies.get('grasp_execution', ()),
        any_table_contact=any('table' in kinds for kinds in bodies.values()),
        entered_execution=entered,
        started_arm_motion=any(e['stage'] == 'pregrasp_start'
                               for e in row['executor'].get('execution_events', [])),
        first_contact=first, first_execution_contact=first_execution,
        first_candidate_result=validation.get('first_candidate_result'),
        first_candidate_planning_s=attempts[0].get('planning_wall_s') if attempts else None,
        selected_rank=validation.get('selected_rank'),
        action_check_s=validation.get('wall_s'),
        pre_execution_stop_trigger=(validation.get('stop_trigger') or row['stop_reason']) if not entered else None,
        planning_attempts=len(attempts),
        support_replaced=support.get('replaced_local_hull'),
        support_replacement_reason=support.get('reason'),
    )
    return item, attempts


def paired_interval(base, new, by_case, metric):
    gains = [case for case, rows in by_case.items() if rows[new][metric] and not rows[base][metric]]
    losses = [case for case, rows in by_case.items() if rows[base][metric] and not rows[new][metric]]
    n = len(by_case)
    counts = [len(losses), n-len(gains)-len(losses), len(gains)]
    sample_counts = np.random.default_rng(20261121).multinomial(n, np.asarray(counts)/n, 20000)
    limits = np.quantile((sample_counts[:, 2]-sample_counts[:, 0])/n, [.025, .975])
    return dict(n=n, gained_cases=gains, lost_cases=losses, old_fail_new_success=len(gains),
                old_success_new_fail=len(losses), difference=(len(gains)-len(losses))/n,
                paired_bootstrap_ci95=limits.tolist())


def summarize(by_case):
    methods = {}
    for arm in ARMS:
        rows = [scene[arm] for scene in by_case.values()]
        n = len(rows)
        executed = sum(row['entered_execution'] for row in rows)
        execution_contacts = sum(row['execution_contact'] for row in rows)
        mean = statistics.mean(row['task_s'] for row in rows)
        clean = sum(row['clean_part_success'] for row in rows)
        success = sum(row['part_success'] for row in rows)
        methods[arm] = dict(
            n=n, picked_up=sum(row['physical_success'] for row in rows),
            part_success=success, clean_part_success=clean,
            clean_part_success_archived_definition=sum(row['archived_clean_part_success'] for row in rows),
            entered_execution=executed, started_arm_motion=sum(row['started_arm_motion'] for row in rows),
            stopped_before_execution=n-executed,
            pre_execution_stop_reasons=dict(Counter(row['execution_result'] for row in rows
                                                   if not row['entered_execution'])),
            trials_with_execution_contact=execution_contacts,
            execution_contact_rate_among_entered=execution_contacts/executed if executed else None,
            task_s_mean_all=mean, task_s_median_all=statistics.median(row['task_s'] for row in rows),
            task_s_p90_all=float(np.quantile([row['task_s'] for row in rows], .9)),
            execution_results=dict(Counter(row['execution_result'] for row in rows)))
        if n == 100:
            methods[arm]['engineering_targets_met'] = dict(
                clean_part_success=clean >= GOALS['clean_part_success'],
                part_success=success >= GOALS['part_success'],
                execution_contacts=execution_contacts <= GOALS['max_execution_contacts'],
                mean_task_s=mean <= GOALS['max_mean_task_s'])
    return dict(methods=methods, contrasts={
        f'{new}_vs_{base}': {metric: paired_interval(base, new, by_case, metric)
                             for metric in ('clean_part_success', 'part_success')}
        for base, new in CONTRASTS})


def screen_contact(run, row, item, robot):
    contact = item['first_execution_contact']
    event, _ = selected_validation(row)
    if contact is None or not event:
        return None
    lo, hi = (np.asarray(row['audit'][k]) for k in ('bbox_min', 'bbox_max'))
    origin = np.r_[(lo[:2]+hi[:2])/2-.3, lo[2]-.05]
    point = np.asarray(contact['xyz_m'])
    cloud, support = visibility(run/f'observations_{row["global_trial"]:02d}.npz',
                                event['frame'], origin, robot, point, contact['body'],
                                row['known_table_prior']['height_m'])
    candidates = [float(np.linalg.norm(points-point, axis=1).min())
                  for points in (cloud, support) if len(points)]
    return min(candidates, default=None)


def analyze(run):
    from active_grasp.expanded_map import RobotSelfMask

    plan = load(run/'experiment_plan.json')
    protocol = load(run/'protocol.json')
    metric = run/'evaluation_protocol.json'
    if (digest(metric) != protocol['evaluation_protocol_sha256']
            or digest(run/'experiment_plan.json') != protocol['plan_sha256']):
        raise ValueError('Registered plan or contact criterion changed')
    annotations = FrozenAnnotations(run)
    evaluator = ContactSuccessEvaluator(load(metric), label_loader=annotations.labels)
    records = load(run/'trial_records.json')
    if len(records) != plan['planned_trials']:
        raise ValueError(f'Recorded {len(records)} of {plan["planned_trials"]} planned trials')
    robot = RobotSelfMask(ROBOT_URDF)
    metadata = {entry['trial'] + 1: entry for entry in load(run/'state_recordings.json')}
    by_case, trials, screen_candidates = {}, [], {}
    for row, expected in zip(records, plan['trials'], strict=True):
        keys = ('method', 'case_id', 'global_trial', 'backend_seed', 'config')
        if any(row[k] != expected[k] for k in keys):
            raise ValueError(f'Unexpected trial assignment for {row["global_trial"]}')
        with (run/metadata[row['global_trial']]['physics_file']).open() as stream:
            physics = [json.loads(line) for line in stream]
        if not physics:
            raise ValueError(f'No physics frames for trial {row["global_trial"]}')
        item, attempts = evaluate_execution_row(row, run, physics, annotations, evaluator, robot)
        if plan['suite'] == 'screening' and row['execution_collision'] == 'observed':
            distance = screen_contact(run, row, item, robot)
            item['nearest_observed_surface_at_contact_m'] = distance
            screen_candidates[row['global_trial']] = dict(
                first_contact=item['first_execution_contact'], nearest_surface_m=distance,
                planning_stages=row['executor'].get('planning_stages'),
                attempts=[{k: a.get(k) for k in ('rank', 'track_id', 'result', 'planning_wall_s')}
                          for a in attempts])
        by_case.setdefault(item['case'], {})[item['method']] = item
        trials.append(item)
    if set(by_case) != set(plan['case_ids']) or any(set(case) != set(ARMS) for case in by_case.values()):
        raise ValueError('Incomplete four-way pairing')
    result = dict(suite=plan['suite'], completed=len(trials), planned=plan['planned_trials'],
                  initialization=measure_reset_spread(records, expected_arms=len(ARMS)),
                  terminal_target_finger_allowance_m=.01, paired_interval='scene bootstrap percentile',
                  all_scenes=summarize(by_case))
    held_out = {case: rows for case, rows in by_case.items() if case not in plan['screening_cases']}
    if plan['suite'] == 'full':
        if len(held_out) != 80:
            raise ValueError('Formal evaluation must contain 80 scenes outside screening')
        result['outside_screening'] = summarize(held_out)
    if plan['suite'] == 'screening':
        archived_path = Path(plan['parent_plan']).parent/'paired_analysis/trials.csv'
        with archived_path.open() as stream:
            archived_clean = {(int(x['case']), x['method']) for x in csv.DictReader(stream)
                              if x['part_success'] == 'True' and x['observation_contact'] == 'False'
                              and x['grasp_execution_contact'] == 'False'}
        lost_clean = []
        seen_contacts = []
        for item in trials:
            method = item['method']
            if not method.endswith('_observed'):
                continue
            case = item['case']
            trial = item['trial']
            evidence = screen_candidates[trial]
            distance = evidence['nearest_surface_m']
            if (case, method[:2]) in archived_clean or by_case[case][method[:2]+'_legacy']['clean_part_success']:
                if not item['entered_execution']:
                    lost_clean.append(dict(case=case, method=method, trial=trial,
                                           stopped=item['execution_result'], attempts=evidence['attempts']))
            if distance is not None and distance <= SURFACE_RADIUS_M:
                seen_contacts.append(dict(case=case, method=method, trial=trial, **evidence))
        result['screening_flags'] = dict(known_clean_rejected_before_execution=lost_clean,
                                         observed_near_execution_contact=seen_contacts,
                                         observation_radius_m=SURFACE_RADIUS_M)
    out = run/'execution_analysis'
    out.mkdir(exist_ok=True)
    write_json(out/'summary.json', result)
    write_json(out/'trials.json', trials)
    with (out/'trials.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(dict.fromkeys(k for row in trials for k in row)))
        writer.writeheader()
        writer.writerows(trials)
    print(f'Analyzed {len(trials)} trials in {out}', flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    analyze(parser.parse_args().run)
