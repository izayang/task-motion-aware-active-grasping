"""Offline target disturbance audit; never exposes simulator truth online.

Old recordings have no gripper-command timestamp. Closure is inferred from a
sustained width decrease after the arm has stopped, and marked as inferred.
Motion is reported continuously. 10 mm / 15 deg are VIDEO REVIEW triggers, not
automatic task-success thresholds. Normal closure/lift is outside this audit.
"""
import argparse
from collections import Counter
import json
import math
from pathlib import Path


def distance(a, b):
    return math.sqrt(sum((x-y)**2 for x, y in zip(a, b)))


def angle_deg(a, b):
    dot = abs(sum(x*y for x, y in zip(a, b)))
    return math.degrees(2*math.acos(min(1., dot)))


def closure_index(frames):
    """Require stationary arm before and during an actual sustained closing."""
    for i in range(12, len(frames)-3):
        f = frames[i]
        if f['phase'] != 'grasp_execution':
            continue
        width = lambda k: sum(frames[k]['joints'][9:11])
        if not (width(i-1) > .078 and width(i+2) < width(i-1)-.002):
            continue
        q = f['joints'][:7]
        if max(distance(q, frames[k]['joints'][:7]) for k in (i-10, i-5, i+2)) > .003:
            continue
        return i
    return None


def audit(frames, target_index=0, execution_events=None):
    start = next((i for i, f in enumerate(frames) if f['phase'] != 'initialization'), None)
    if start is None:
        return dict(status='no_active_frames')
    commanded = next((e['epoch_s'] for e in (execution_events or []) if e['stage']=='closure_start'), None)
    close = (next((i for i,f in enumerate(frames) if f['epoch_s']>=commanded), len(frames)-1)
             if commanded is not None else None if execution_events else closure_index(frames))
    end = close if close is not None else len(frames)
    window = frames[start:end]
    reference = window[0]['objects'][target_index]
    maximum = dict(translation_m=0., horizontal_m=0., rotation_deg=0.)
    grasp_start = next((i for i,f in enumerate(window) if f['phase']=='grasp_execution'), None)
    grasp_reference = window[grasp_start]['objects'][target_index] if grasp_start is not None else None
    grasp_maximum = dict(translation_m=0., horizontal_m=0., rotation_deg=0.)
    contacts = Counter()
    events = []
    for f in window:
        pose = f['objects'][target_index]
        translation = distance(pose[0], reference[0])
        horizontal = distance(pose[0][:2], reference[0][:2])
        rotation = angle_deg(pose[1], reference[1])
        maximum['translation_m'] = max(maximum['translation_m'], translation)
        maximum['horizontal_m'] = max(maximum['horizontal_m'], horizontal)
        maximum['rotation_deg'] = max(maximum['rotation_deg'], rotation)
        if grasp_reference is not None and f['step'] >= window[grasp_start]['step']:
            grasp_maximum['translation_m'] = max(grasp_maximum['translation_m'], distance(pose[0], grasp_reference[0]))
            grasp_maximum['horizontal_m'] = max(grasp_maximum['horizontal_m'], distance(pose[0][:2], grasp_reference[0][:2]))
            grasp_maximum['rotation_deg'] = max(grasp_maximum['rotation_deg'], angle_deg(pose[1], grasp_reference[1]))
        kinds = set()
        robot, target, support = (f[k] for k in ('robot_uid', 'target_uid', 'support_uid'))
        for c in f['contacts']:
            a, b = c['body_a'], c['body_b']
            if robot in (a, b):
                other, link = (b, c['link_a']) if a == robot else (a, c['link_b'])
                if other == target:
                    kinds.add('robot_target_finger' if link in (9, 10) else 'robot_target_nonfinger')
                elif other != support and other != robot:
                    kinds.add('robot_occluder')
            elif target in (a, b) and support not in (a, b):
                kinds.add('target_occluder')
        for kind in kinds:
            contacts[(f['phase'], kind)] += 1
        if kinds and (not events or kinds != set(events[-1]['kinds'])):
            events.append(dict(step=f['step'], phase=f['phase'], epoch_s=f['epoch_s'],
                wall_elapsed_s=f['wall_elapsed_s'], kinds=sorted(kinds),
                translation_m=translation, rotation_deg=rotation))
    direct = any(kind.startswith('robot_target') for phase, kind in contacts)
    indirect = any(kind == 'target_occluder' for phase, kind in contacts)
    moved = maximum['translation_m'] > .01 or maximum['rotation_deg'] > 15.
    return dict(status='review_required' if moved else 'below_review_trigger',
        reference_step=window[0]['step'], reference_pose=reference,
        closure_step=frames[close]['step'] if close is not None else None,
        closure_epoch_s=frames[close]['epoch_s'] if close is not None else None,
        closure_source=('recorded_closure_command' if commanded is not None else
            'recorded_execution_without_closure_command' if execution_events else
            'inferred_stationary_arm_and_sustained_width_drop' if close is not None else 'not_detected'),
        preclosure_maximum=maximum, grasp_approach_maximum=grasp_maximum,
        grasp_reference_pose=grasp_reference, has_direct_target_contact=direct,
        has_target_occluder_contact=indirect,
        contact_frames=[dict(phase=p, kind=k, frames=n) for (p,k),n in contacts.items()],
        contact_events=events, automatic_failure=False,
        limitation='Review inferred closure when fingers are already displaced by collision; no causality is inferred from contact counts alone.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('batch', type=Path)
    args = parser.parse_args()
    batch = args.batch.resolve()
    rows = json.loads((batch/'trial_records.json').read_text())
    meta = {m['trial']+1:m for m in json.loads((batch/'state_recordings.json').read_text())}
    results = []
    for row in rows:
        n = row['global_trial']
        with (batch/meta[n]['physics_file']).open() as handle:
            frames = [json.loads(line) for line in handle]
        result = dict(global_trial=n, table_source=row.get('table_source'),
            scene_id=row['scene_id'], part_task=row['part_task'],
            ablation_arm=row.get('ablation_arm'),
            physical_success=row['physical_success'], **audit(frames, row['target_index'],
                row.get('executor',{}).get('execution_events')))
        results.append(result)
        m = result['preclosure_maximum']
        print(n, result['status'], 'translation_mm', round(m['translation_m']*1000, 2),
              'rotation_deg', round(m['rotation_deg'], 2), 'closure', result['closure_step'])
    out = batch/'analysis'
    out.mkdir(exist_ok=True)
    (out/'target_motion_audit.json').write_text(json.dumps(results, ensure_ascii=False, indent=2)+'\n')


if __name__ == '__main__':
    main()
