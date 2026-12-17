"""Audit the preregistered three-arm execution selection experiment offline."""
import argparse
from collections import Counter, defaultdict
import hashlib
import json
from pathlib import Path
import statistics as stats

ROOT = Path(__file__).resolve().parents[2]
ARMS = ('baseline', 'recovery', 'duration')
NAMES = dict(baseline='First feasible grasp',
             recovery='Stable alternatives and fewer retries',
             duration='Shortest predicted action in the same pool')


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def percentile(values, fraction):
    values = sorted(values)
    index = (len(values)-1)*fraction
    lower = int(index)
    upper = min(lower+1, len(values)-1)
    return values[lower]+(index-lower)*(values[upper]-values[lower])


def summarize(rows):
    times = [r['total_task_s'] for r in rows]
    return dict(n=len(rows), pickup=sum(r['physical_success'] for r in rows),
        task=sum(r['primary_part_success'] for r in rows),
        mean_s=stats.mean(times), median_s=stats.median(times), p90_s=percentile(times, .9),
        mean_search_s=stats.mean(r['official']['search_time'] for r in rows),
        mean_grasp_s=stats.mean(r['official'].get('grasp_time', 0) for r in rows),
        mean_frames=stats.mean(r['vgn_calls'] for r in rows),
        mean_view_decisions=stats.mean(r['view_decisions'] for r in rows),
        candidate_checks=sum(r['planning_checks']['attempts'] for r in rows),
        mean_candidate_check_s=stats.mean(r['planning_checks']['wall_s'] for r in rows),
        mean_validation_s=stats.mean(r['planning_checks']['validation_s'] for r in rows),
        check_results=dict(sum((Counter(r['planning_checks']['results']) for r in rows), Counter())),
        executed=sum(r['executed_grasp'] for r in rows),
        contacts={k:sum(r['collision_summary'][k] for r in rows) for k in rows[0]['collision_summary']},
        success_within_s={str(d):sum(r['primary_part_success'] and r['total_task_s']<=d
                                    for r in rows) for d in (20, 30, 45, 60)},
        failures=dict(Counter(r['official']['result'] for r in rows if not r['primary_part_success'])),
        duration_comparison_trials=sum(r['selection_diagnostics']['extra_calls']>0 for r in rows),
        duration_changed_choice=sum(r['selection_diagnostics']['changed_ready_choice'] for r in rows),
        extra_comparison_s=sum(r['selection_diagnostics']['extra_wall_s'] for r in rows),
        total_predicted_motion_saved_s=sum(r['selection_diagnostics']['predicted_motion_saved_s'] for r in rows))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('batch', type=Path)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    batch, out = args.batch.resolve(), args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    protocol = json.loads((batch/'protocol.json').read_text())
    plan = json.loads((batch/'experiment_plan.json').read_text())
    assert sha(batch/'experiment_plan.json') == protocol['plan_sha256']
    assert sha(batch/'evaluation_protocol.json') == protocol['evaluation_protocol_sha256']
    source_mismatches = [name for name, digest in protocol['source_sha256'].items()
                         if not (ROOT/name).exists() or sha(ROOT/name) != digest]
    rows = json.loads((batch/'analysis/records.json').read_text())
    assert len(rows) == plan['planned_trials'], 'Incomplete batch'
    assert len({r['global_trial'] for r in rows}) == len(rows)
    phases = {r['trial']:r for r in json.loads((batch/'analysis/phase_contact_audit.json').read_text())}
    for r in rows:
        contacts = [c for c in phases[r['global_trial']]['contacts_by_link_and_phase']
                    if c['phase'] in ('observation', 'observation_motion', 'view_planning',
                                      'grasp_validation', 'grasp_execution', 'finished')]
        r['collision_summary'] = dict(
            occluder_any=any(c['kind']=='non_target' for c in contacts),
            occluder_observation=any(c['kind']=='non_target' and c['phase'] in
                ('observation', 'observation_motion', 'view_planning') for c in contacts),
            occluder_grasp=any(c['kind']=='non_target' and c['phase']=='grasp_execution' for c in contacts),
            palm_arm_table=any(c['kind']=='table' and c['link'] not in (9, 10) for c in contacts),
            finger_table=any(c['kind']=='table' and c['link'] in (9, 10) for c in contacts),
            target_nonfinger=any(c['kind']=='target_nonfinger' for c in contacts))
        candidates = [c for v in r['validation_trace'] for c in v.get('candidates', [])]
        r['planning_checks'] = dict(attempts=len(candidates), results=dict(Counter(c['result'] for c in candidates)),
            wall_s=sum(c['wall_s'] for c in candidates),
            validation_s=sum(v.get('wall_s', 0) for v in r['validation_trace']))
        r['executed_grasp'] = 'pregrasp_start_ros_s' in r['executor']
        extra = []
        saved = 0.
        changed = False
        for event in r['validation_trace']:
            cs = event.get('candidates', [])
            first_ready = next((i for i, c in enumerate(cs) if c['result']=='ready'), None)
            if first_ready is not None:
                extra += cs[first_ready+1:]
                changed |= event.get('selected_rank', first_ready) != cs[first_ready]['rank']
            saved += event.get('first_ready_motion_s', 0)-event.get('selected_motion_s', 0)
        r['selection_diagnostics'] = dict(extra_calls=len(extra), extra_wall_s=sum(c['wall_s'] for c in extra),
            changed_ready_choice=changed, predicted_motion_saved_s=saved)
    methods = {arm:summarize([r for r in rows if r['selection_arm']==arm]) for arm in ARMS}
    objects = {oid:{arm:summarize([r for r in rows if r['object_id']==oid and r['selection_arm']==arm])
                    for arm in ARMS} for oid in dict.fromkeys(r['object_id'] for r in rows)}
    key = lambda r:(r['scene_id'], r['part_task'], r['repeat'])
    grouped = {arm:{key(r):r for r in rows if r['selection_arm']==arm} for arm in ARMS}
    shared = ['backend', 'backend_seed', 'information', 'allowed_parts', 'task', 'stability_window',
        'motion_objective', 'finger_contact_guard', 'support_cost_weight', 'support_best_stable',
        'fast_contacts', 'author_complete_approach', 'author_candidate_limit', 'contact_path_samples',
        'config', 'known_table_prior', 'collect_execution_environment', 'author_grasp_map',
        'execution_repair', 'collision_profile', 'author_planning_feedback']
    pairs, paired = {}, {}
    for arm in ARMS[1:]:
        old, new = grouped['baseline'], grouped[arm]
        assert old.keys() == new.keys()
        comparison = []
        for k in old:
            a, b = old[k], new[k]
            for field in shared:
                assert a[field] == b[field], (k, arm, field)
            assert len(a['audit']['initial_objects']) == len(b['audit']['initial_objects'])
            qdiff = max(abs(x-y) for x, y in zip(a['audit']['initial_q'], b['audit']['initial_q']))
            pose_diff = max(abs(x-y) for ao, bo in zip(a['audit']['initial_objects'], b['audit']['initial_objects'])
                for ap, bp in zip(ao['pose'], bo['pose']) for x, y in zip(ap, bp))
            comparison.append(dict(scene=k, old_trial=a['global_trial'], new_trial=b['global_trial'],
                old_success=a['primary_part_success'], new_success=b['primary_part_success'],
                old_s=a['total_task_s'], new_s=b['total_task_s'],
                initial_joint_max_error_rad=qdiff, initial_object_pose_max_abs_difference=pose_diff))
        joint = [p for p in comparison if p['old_success'] and p['new_success']]
        paired[arm] = dict(n=len(comparison), both_success=len(joint),
            new_only=sum(p['new_success'] and not p['old_success'] for p in comparison),
            old_only=sum(p['old_success'] and not p['new_success'] for p in comparison),
            both_failure=sum(not p['new_success'] and not p['old_success'] for p in comparison),
            mean_time_change_on_joint_success_s=stats.mean(p['new_s']-p['old_s'] for p in joint) if joint else None,
            median_time_change_on_joint_success_s=stats.median(p['new_s']-p['old_s'] for p in joint) if joint else None,
            initial_joint_max_error_rad=max(p['initial_joint_max_error_rad'] for p in comparison),
            initial_object_pose_max_abs_difference=max(p['initial_object_pose_max_abs_difference'] for p in comparison))
        pairs[arm] = comparison
    result = dict(batch=str(batch), source_mismatches=source_mismatches, methods=methods,
                  objects=objects, paired=paired, pairs=pairs)
    (out/'summary.json').write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n')
    fields = ['global_trial', 'selection_arm', 'scene_id', 'object_id', 'part_task', 'part_task_name',
        'physical_success', 'primary_part_success', 'total_task_s', 'vgn_calls', 'official', 'failure_reason',
        'collision_summary', 'executed_grasp', 'planning_checks', 'selection_diagnostics']
    (out/'trial_details.json').write_text(json.dumps([{k:r[k] for k in fields} for r in rows], ensure_ascii=False, indent=2)+'\n')
    lines = [f'# 2026-11-18 · Candidate selection across {len(rows)} paired trials', '',
        'All variants share the table prior, observed obstacle map, part tasks, network, view ranking, motion cost, speed and success criterion. Only development executors are compared here.', '',
        '| Method | Pickup | Requested part success | Mean total time | Median | 90% percentile | Mean candidate check time |',
        '|---|---:|---:|---:|---:|---:|---:|']
    for arm, s in methods.items():
        lines.append(f"| {NAMES[arm]} | {s['pickup']}/{s['n']} | {s['task']}/{s['n']} | {s['mean_s']:.2f}s | {s['median_s']:.2f}s | {s['p90_s']:.2f}s | {s['mean_candidate_check_s']:.2f}s |")
    lines += ['', 'Wall time includes failures and extra comparisons. Reset, model loading and warm-up are excluded. Several frames can share one viewpoint.', '',
        '| Method | 20 s deadline | 30 s deadline | 45 s deadline | 60 s deadline | Mean fused frames | Path checks |',
        '|---|---:|---:|---:|---:|---:|---:|']
    for arm, s in methods.items():
        d = s['success_within_s']
        lines.append(f"| {NAMES[arm]} | {d['20']} | {d['30']} | {d['45']} | {d['60']} | {s['mean_frames']:.1f} | {s['candidate_checks']} |")
    lines += ['', '## Paired results', '', '| Relative to baseline | Both passed | New only | Baseline only | Mean time change on shared successes |', '|---|---:|---:|---:|---:|']
    for arm, s in paired.items():
        lines.append(f"| {NAMES[arm]} | {s['both_success']} | {s['new_only']} | {s['old_only']} | {s['mean_time_change_on_joint_success_s']:+.2f}s |")
    lines += ['', '## Individual trials', '', '| ID | Scenes | Task | Group | Pickup/Part success | Total seconds | Path checks/Seconds | Outcome |', '|---:|---|---|---|---|---:|---|---|']
    for r in rows:
        c = r['planning_checks']
        lines.append(f"| {r['global_trial']} | {r['scene_id']} | {r['part_task_name']} | {r['selection_arm']} | {r['physical_success']}/{r['primary_part_success']} | {r['total_task_s']:.2f} | {c['attempts']} / {c['wall_s']:.2f} | {r['failure_reason']} |")
    lines += ['', '## Verification and scope', '',
        f"- Registered source mismatches {source_mismatches}.Plan and protocol SHA-256 verified.",
        '- Each scene/task pair uses one seed. The three arms alternate in a rotating order on development scenes. Generalization to novel objects remains untested.',
        '- Pairs share initial geometry, task and generator seed. Camera sampling, planning and execution vary. Small time differences can arise from scheduling.',
        '- The recovery policy combines stable alternatives, diversity and short retry memory. This study evaluates the package as a whole.',
        '- The timing variant checks another action only if the first feasible path exceeds 6 s, comparing at most two feasible actions. The budget is checked between calls. Wall time includes all overhead.',
        '- The collision map contains observed non-target obstacles. The known table imposes a soft cost. The policy has no prior on hidden target geometry or unobserved free space.',
        '- The frozen rule uses dominant force on both fingers with a fingertip-scale surface margin. The earlier 3 mm all-contact measure is separate.',
        '- Contacts are independent diagnostics. Complete meshes and true poses are used for simulation and offline evaluation.', '']
    (out/'detailed_results.md').write_text('\n'.join(lines))
    print(json.dumps(dict(methods=methods, paired=paired, source_mismatches=source_mismatches), ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
