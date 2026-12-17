"""Paired configuration audit and stage diagnosis, using saved logs only."""
import argparse
import json
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


def diagnose(row):
    pools = row['pool_trace']
    high = max((x['task_local_maxima'] for x in pools), default=0)
    inside = max((x['inside_target_candidates'] for x in pools), default=0)
    reachable = max((x['retained_candidates'] for x in pools), default=0)
    stable = max((x.get('stable_candidates', 0) for x in pools), default=0)
    if row['task_success']:
        return 'Pickup with allowed bilateral contact'
    if row['physical_success']:
        samples = row['contact_audit']['samples']
        forbidden = {s['part'] for s in samples if s['part'] and s['part'] not in row['allowed_parts']}
        if not forbidden and row['contact_audit']['unknown_contacts']:
            return 'Pickup with some contacts at a visual mesh distance >3mm, Part unresolved'
        return 'Pickup failed the part audit'
    if not high:
        return 'No VGN local peak above 0.9 after part filtering'
    if not inside:
        return 'Fingertips outside the target bounds'
    if not reachable:
        return 'Part candidates failed grasp IK'
    if not stable:
        return 'Reachable part candidates lacked temporal stability'
    if row['official']['result'] == 'no_motion_plan_found':
        return 'Stable grasp without a pregrasp path from the original planner'
    return 'Stable grasp followed by planning or execution failure'


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('run', type=Path)
    args = parser.parse_args()
    base = args.run.resolve()
    rows = json.loads((base / 'analysis/records.json').read_text())
    visibility = {r['trial']: r for r in json.loads((base / 'analysis/visibility.json').read_text())}
    grouped = defaultdict(dict)
    details = []
    for row in rows:
        grouped[(row['scene_id'], row['part_task'])][row['method']] = row
        trace = json.loads((base / f"part_trace_{row['global_trial']:02d}.json").read_text())
        observations = np.load(base / f"observations_{row['global_trial']:02d}.npz")
        physics = [json.loads(line) for line in Path(row['physics_file']).read_text().splitlines()]
        contact_phases = Counter()
        for frame in physics:
            others = set(frame['object_uids']) - {frame['target_uid']}
            robot = frame['robot_uid']
            if any((c['body_a'] == robot and c['body_b'] in others) or
                   (c['body_b'] == robot and c['body_a'] in others) for c in frame['contacts']):
                contact_phases[frame['phase']] += 1
        interval = [f for f in physics if observations['epochs'][0] <= f['epoch_s'] <= observations['epochs'][-1]]
        positions = np.array([f['objects'][0][0] for f in interval])
        drift = float(np.linalg.norm(positions - positions[0], axis=1).max()) if len(positions) else None
        first = row['path_decisions'][0] if row['path_decisions'] else None
        details.append(dict(trial=row['global_trial'], reason=diagnose(row),
            max_compatible_quality=max((t.get('max_compatible_quality') or 0 for t in trace), default=0),
            visible_allowed_first=trace[0]['visible_allowed_pixels'],
            visible_allowed_max=max(t['visible_allowed_pixels'] for t in trace),
            max_candidates=row['max_candidates'], first_stable_frame=row['first_stable_frame'],
            view_decisions=len(row['path_decisions']), target_translation_during_sensing_m=drift,
            first_selected_camera=(first['poses'][first['chosen']] if first is not None and first['chosen'] is not None else None),
            support_contact_steps=row['audit']['robot_support_contact_steps'],
            other_object_contact_steps=row['audit']['robot_other_object_contact_steps'],
            other_object_contact_phases=dict(contact_phases),
            part_occlusion=visibility[row['global_trial']]['initial_external_occlusion_of_part']))
    pairs = []
    for (scene, task), methods in grouped.items():
        if len(methods) != 2:
            continue
        a, b = methods['part_geometry'], methods['part_nbv']
        pa, pb = (r['audit']['initial_objects'][0]['pose'] for r in (a, b))
        pairs.append(dict(scene=scene, task=task, trials=[a['global_trial'], b['global_trial']],
            initial_translation_difference_m=float(np.linalg.norm(np.subtract(pa[0], pb[0]))),
            initial_rotation_difference_deg=float(np.rad2deg((Rotation.from_quat(pa[1]) * Rotation.from_quat(pb[1]).inv()).magnitude())),
            geometry_success=a['task_success'], part_nbv_success=b['task_success'],
            geometry_frames=a['vgn_calls'], part_nbv_frames=b['vgn_calls'],
            geometry_time_s=a['total_task_s'], part_nbv_time_s=b['total_task_s']))
    (base / 'analysis/diagnosis.json').write_text(json.dumps(dict(details=details, pairs=pairs), ensure_ascii=False, indent=2) + '\n')
    lines = ['# Part-aware NBV and failures with a shared backend', '',
             'Both methods use bilateral part constraints, online VGN, continuous observation, a 12-frame stability check, an 80-frame cap, original execution and a motion weight of 0.25. Only the view score changes on these fixed scenes.', '',
             '| Part task | Geometry NBV | Part weighted NBV |', '|---|---:|---:|']
    for task in sorted(set((r['object_name'], r['part_task_name']) for r in rows)):
        values = []
        for method in ('part_geometry', 'part_nbv'):
            rs = [r for r in rows if (r['object_name'], r['part_task_name']) == task and r['method'] == method]
            values.append(f"{sum(r['task_success'] for r in rs)}/{len(rs)}")
        lines.append(f"| {' · '.join(task)} | {' | '.join(values)} |")
    lines += ['', '## Paired results', '',
              '| Scenes / Task | Geometry / Part success | Geometry / Region frames | Geometry / Region time |',
              '|---|---|---:|---:|']
    for pair in pairs:
        lines.append(f"| {pair['scene']} / {pair['task']} | {pair['geometry_success']} / {pair['part_nbv_success']} | "
                     f"{pair['geometry_frames']} / {pair['part_nbv_frames']} | {pair['geometry_time_s']:.1f} / {pair['part_nbv_time_s']:.1f}s |")
    lines += ['', '## Occlusion, observations and failure stage', '',
              'Pixel counts depend on range and projection. External occlusion uses an offline screen-free reference at the same camera and object state. The online policy never sees full geometry. Exposure timing is unknown, so moving screwdriver estimates are approximate. Use recorded first-frame pixels to identify complete occlusion. Peak quality includes only hypotheses with quality >0.2 and compatible contact estimates.', '',
              '| ID | First frame / Peak allowed pixels | Initial external occlusion | Best compatible quality | View decisions | Outcome |',
              '|---:|---:|---:|---:|---:|---|']
    for d in details:
        occlusion = 'No visible reference region' if d['part_occlusion'] is None else f"{100*d['part_occlusion']:.1f}%"
        quality = f"{d['max_compatible_quality']:.3f}" if d['max_compatible_quality'] else 'None >0.2 compatible'
        lines.append(f"| {d['trial']} | {d['visible_allowed_first']} / {d['visible_allowed_max']} | {occlusion} | "
                     f"{quality} | {d['view_decisions']} | {d['reason']} |")
    if pairs:
        lines += ['', '## Initial state audit', '',
                  f"Across {len(pairs)} matched scenes, maximum reset translation difference {max(p['initial_translation_difference_m'] for p in pairs)*1000:.4f} mm, "
                  f"maximum rotation difference {max(p['initial_rotation_difference_deg'] for p in pairs):.6f}°.Asynchronous frames and randomized paths may still differ.",
                  f"Peak target drift during observation {max(d['target_translation_during_sensing_m'] or 0 for d in details)*1000:.2f} mm."
                  'Current TSDF/part memory assumes a stationary target. Rolling objects can corrupt fusion independently of NBV.',
                  '', '## Interpretation', '',
                  '- Pickups and compliant grasps are reported separately. See records.json and the original physics logs for contacts.',
                  '- When no stable, high-quality grasp follows better visibility, inspect VGN coverage, reconstruction scale, the contact approximation and stability checks. This run does not isolate those causes.',
                  '- Changed camera motion alone cannot establish an improvement. Compare task success and elapsed time.',
                  '- Each task/Orientation/method combination ran once. Wall times vary with scheduling. No reliable speedup or significance can be inferred.', '']
    lines += ['## Summary and contacts', '',
              '| Method | Pickup | Strict part compliance | Mean fused frames | Mean total time |',
              '|---|---:|---:|---:|---:|']
    for method in ('part_geometry', 'part_nbv'):
        rs = [r for r in rows if r['method'] == method]
        if rs:
            lines.append(f"| {method} | {sum(r['physical_success'] for r in rs)}/{len(rs)} | "
                         f"{sum(r['task_success'] for r in rs)}/{len(rs)} | "
                         f"{np.mean([r['vgn_calls'] for r in rs]):.3f} | {np.mean([r['total_task_s'] for r in rs]):.2f}s |")
    lines += ['', 'Physics frames with other object contact (duration, not event count)', '']
    for d in details:
        if d['other_object_contact_phases']:
            lines.append(f"- Trial {d['trial']} · {d['other_object_contact_phases']}")
    lines += ['', f"Trials with table contact {[d['trial'] for d in details if d['support_contact_steps']]}.Physical collisions remain active and can occur.",
              '', 'Analyze each batch separately. Motion, sampling, planning and execution can vary even for the same scene.', '']
    (base / 'analysis/comparison.md').write_text('\n'.join(lines))
    print('Wrote comparison and diagnosis:', base / 'analysis')


if __name__ == '__main__':
    main()
