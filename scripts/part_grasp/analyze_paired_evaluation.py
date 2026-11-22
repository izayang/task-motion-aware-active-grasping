"""Evaluate recorded paired trials with the shared physical contact metric."""

import argparse
import csv
import hashlib
import json
import statistics
import sys
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT/'scripts/contact_smoke'), str(ROOT/'scripts/part_grasp')]
from analyze import audit_contacts
from contact_success import ContactSuccessEvaluator
from frozen_annotations import FrozenAnnotations
from prepare_paired_evaluation import recording_batches

ARM_ORDER = ('original', 'G0', 'T0', 'G1', 'T1')
PAIRS = (('original', 'T1'), ('G0', 'T0'), ('G1', 'T1'), ('G0', 'G1'), ('T0', 'T1'))


def load(path):
    return json.loads(path.read_text())


def unintended_contact(frame):
    robot = frame['robot_uid']
    for contact in frame['contacts']:
        if contact['body_a'] == robot:
            body, link = contact['body_b'], contact['link_a']
        elif contact['body_b'] == robot:
            body, link = contact['body_a'], contact['link_b']
        else:
            continue
        if body == frame['target_uid'] and link in (9, 10) and frame['phase'] == 'grasp_execution':
            continue
        if body == frame['support_uid'] or body in frame['object_uids']:
            return True
    return False


def evaluate(row, run, physics, annotations, evaluator):
    contact = audit_contacts(row, physics, annotation_provider=annotations)
    result = evaluator.audit(dict(row, contact_audit=contact))
    observation_contacts, execution_contacts = False, False
    camera_travel = 0.0
    last = None
    for frame in physics:
        phase = frame['phase']
        if phase in ('observation', 'observation_motion', 'view_planning'):
            observation_contacts |= unintended_contact(frame)
        elif phase == 'grasp_execution':
            execution_contacts |= unintended_contact(frame)
        if phase == 'observation_motion' and last is not None:
            camera_travel += np.linalg.norm(
                np.asarray(frame['camera_link_xyz']) - last['camera_link_xyz'])
        last = frame
    trace_path = run/f'part_trace_{row["global_trial"]:02d}.json'
    trace = load(trace_path) if trace_path.is_file() else []
    return {
        'trial': row.get('original_trial', row['global_trial']), 'case': row['case_id'], 'scene': row['scene_id'],
        'object': row['object_id'], 'part': row['part_task'], 'band': row['band'],
        'method': row['method'], 'physical_success': row['physical_success'],
        'part_success': result['success'], 'execution_result': row['official']['result'],
        'search_s': row['official'].get('search_time', 0.0),
        'task_s': row['official'].get('search_time', 0.0) + row['official'].get('grasp_time', 0.0),
        'vgn_observation_frames': row['vgn_calls'],
        'view_decisions': None if row['method'] == 'original' else len(row['path_decisions']),
        'observation_travel_m': float(camera_travel),
        'observation_contact': observation_contacts, 'grasp_execution_contact': execution_contacts,
        'max_visible_allowed_pixels': max(
            (item['visible_allowed_pixels'] for item in trace), default=None),
        'initial_target_visible_pixels': row['audit']['initial_visible_pixels'],
    }


def measure_reset_spread(records, expected_arms=5):
    by_case = defaultdict(list)
    for row in records:
        by_case[row['case_id']].append(row['audit'])
    joint_spread = 0.0
    object_spread = 0.0
    orientation_spread = 0.0
    for case in by_case.values():
        for index, left in enumerate(case):
            for right in case[index+1:]:
                joint_spread = max(joint_spread, float(np.max(np.abs(
                    np.asarray(left['initial_q']) - right['initial_q']))))
                for a, b in zip(left['initial_objects'], right['initial_objects'], strict=True):
                    p, q = a['pose']
                    pp, qq = b['pose']
                    object_spread = max(object_spread, float(np.linalg.norm(np.asarray(p) - pp)))
                    orientation_spread = max(orientation_spread, float(np.degrees(
                        2*np.arccos(np.clip(abs(np.dot(q, qq)), 0., 1.)))))
    return {
        ('scenes_with_all_five_arms' if expected_arms == 5 else 'complete_scenes'):
            sum(len(case) == expected_arms for case in by_case.values()),
        'max_initial_joint_spread_rad': joint_spread,
        'max_initial_object_spread_m': object_spread,
        'max_initial_object_angle_spread_deg': orientation_spread,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    args = parser.parse_args()
    run = args.run.resolve()
    batches = recording_batches(run)
    plan = batches[-1][1]
    group_rows = defaultdict(list)
    by_case = defaultdict(dict)
    records = []
    for source, source_plan in batches:
        if len(records) != source_plan.get('previous_completed', 0):
            raise ValueError(f'Recording count differs from the registered checkpoint: {source}')
        protocol = load(source/'protocol.json')
        metric_path = source/'evaluation_protocol.json'
        assert hashlib.sha256(metric_path.read_bytes()).hexdigest() == protocol['evaluation_protocol_sha256']
        assert metric_path.read_bytes() == (run/'evaluation_protocol.json').read_bytes()
        annotations = FrozenAnnotations(source)
        evaluator = ContactSuccessEvaluator(load(metric_path), label_loader=annotations.labels)
        batch = load(source/'trial_records.json')
        records.extend(batch)
        metadata = {entry['trial'] + 1: entry for entry in load(source/'state_recordings.json')}
        for row in batch:
            entry = metadata.get(row['global_trial'])
            if entry is None:
                continue
            physics = [json.loads(line) for line in (source/entry['physics_file']).read_text().splitlines()]
            if not physics:
                continue
            item = evaluate(row, source, physics, annotations, evaluator)
            if item['method'] in by_case[item['case']]:
                raise ValueError(f"Duplicate case and method: {item['case']}, {item['method']}")
            group_rows[item['method']].append(item)
            by_case[item['case']][item['method']] = item
    results = sorted((row for group in group_rows.values() for row in group), key=lambda row: row['trial'])
    if not results:
        return
    out = run/'paired_analysis'
    out.mkdir(exist_ok=True)
    summaries = {}
    for method in ARM_ORDER:
        group = group_rows[method]
        if not group:
            continue
        by_band = {
            band: {
                'n': sum(item['band'] == band for item in group),
                'correct_part': sum(item['band'] == band and item['part_success'] for item in group),
            }
            for band in ('light', 'moderate', 'heavy')
        }
        summaries[method] = {
            'n': len(group),
            'picked_up': sum(x['physical_success'] for x in group),
            'correct_part': sum(x['part_success'] for x in group),
            'mean_task_s_all_attempts': statistics.mean(x['task_s'] for x in group),
            'correct_part_within_45_s': sum(x['part_success'] and x['task_s'] <= 45 for x in group),
            'mean_observation_travel_m': statistics.mean(x['observation_travel_m'] for x in group),
            'mean_observation_frames': statistics.mean(x['vgn_observation_frames'] for x in group),
            'observation_contact_trials': sum(x['observation_contact'] for x in group),
            'grasp_execution_contact_trials': sum(x['grasp_execution_contact'] for x in group),
            'by_occlusion_band': by_band,
            'execution_results': dict(Counter(x['execution_result'] for x in group)),
        }
    contrasts = {}
    for base, new in PAIRS:
        pairs = [(case[base], case[new]) for case in by_case.values() if base in case and new in case]
        if not pairs:
            continue
        both = [(old, next_) for old, next_ in pairs if old['part_success'] and next_['part_success']]
        contrasts[f'{new}_vs_{base}'] = {
            'paired_n': len(pairs),
            'both_task_success': len(both),
            'only_new_task_success': sum(next_['part_success'] and not old['part_success'] for old, next_ in pairs),
            'only_base_task_success': sum(old['part_success'] and not next_['part_success'] for old, next_ in pairs),
            'mean_task_s_diff_joint_success': statistics.mean(
                next_['task_s'] - old['task_s'] for old, next_ in both) if both else None,
        }
    result = {
        'completed': len(results), 'planned': plan.get('total_planned_trials', plan['planned_trials']),
        'methods': summaries, 'paired_contrasts': contrasts, 'initialization': measure_reset_spread(records),
        'recording_batches': [str(source) for source, _ in batches],
    }
    with (out/'trials.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(results[0]))
        writer.writeheader()
        writer.writerows(results)
    (out/'summary.json').write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n')
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
