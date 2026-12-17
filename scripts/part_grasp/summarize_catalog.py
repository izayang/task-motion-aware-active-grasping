"""Report the all-object paired experiment using the frozen shared evaluator."""
import json
from collections import Counter
from pathlib import Path

import summarize_focused as shared
from contact_success import describe

BASELINE = 'gg_contact_support_best_fast_nomap'
FOCUSED = 'gg_focus_support_best_fast_nomap'
shared.NAMES[BASELINE] = 'Earlier score + fast backend'
shared.NAMES[FOCUSED] = 'Focused score + fast backend'


def report(base, rows, summary):
    coverage = json.loads((base/'catalog_coverage.json').read_text())
    phases = {r['trial']:r for r in json.loads((base/'analysis/phase_contact_audit.json').read_text())}
    format_time = lambda x: '—' if x is None else f'{x:.2f}'
    lines = [f"# {len({t['object'] for t in coverage})} objects and all part tasks in paired trials", '',
        f"Total {len(rows)} trials, {len(coverage)} objects/part tasks at two orientations (0°, 90°), two repetitions per orientation and two view scores. A Poly Haven wooden spoon replaced the earlier spoon.", '',
        'Both policies share compiled scoring, GraspGen weights, part proposals, execution, 12-frame stability, 0.8 quality, 0.25 motion weight and table cost. Only part scale, weaker-side evidence and local visibility differ. Path scoring was off. Neither arm is upstream ActiveGrasp.', '',
        describe(summary['metric'])+' All objects and arms share a rule. Legacy strict results appear separately.', '',
        '| Method | Pickup | Primary part success | Legacy strict success | Mean over all attempts / s | 30 s task deadline |',
        '|---|---:|---:|---:|---:|---:|']
    for method, s in summary['methods'].items():
        lines.append(f"| {shared.NAMES[method]} | {s['pickups']}/{s['n']} | {s['primary_successes']}/{s['n']} | {s['legacy_strict_successes']}/{s['n']} | {s['mean_all_s']:.2f} | {s['deadlines']['30']}/{s['n']} |")
    lines += ['', '## Objects and parts', '',
        'Cells show part successes / attempts (pickups). Four runs per task and method support screening only.', '',
        '| Object | Requested part | Earlier score | Focused | Earlier mean / s | Focused mean / s |',
        '|---|---|---:|---:|---:|---:|']
    task_rows=[]
    for task in coverage:
        groups={m:[r for r in rows if r['method']==m and r['object_id']==task['object'] and r['part_task']==task['task']] for m in (BASELINE,FOCUSED)}
        scores={m:dict(n=len(rs),pickups=sum(r['physical_success'] for r in rs),
            part_successes=sum(r['primary_part_success'] for r in rs),mean_s=shared.mean([r['total_task_s'] for r in rs])) for m,rs in groups.items()}
        task_rows.append(dict(task,methods=scores))
        title=groups[BASELINE][0]['part_task_name']
        cells=[f"{scores[m]['part_successes']}/{scores[m]['n']} ({scores[m]['pickups']})" for m in (BASELINE,FOCUSED)]
        lines.append(f"| {task['name']} | {title} | {cells[0]} | {cells[1]} | {scores[BASELINE]['mean_s']:.2f} | {scores[FOCUSED]['mean_s']:.2f} |")
    lines += ['', '## Pairs and controls', '']
    for pair in summary['pairs']:
        lines += [f"- {pair['matched']} paired conditions. Both passed {pair['both_success']}, Earlier only {pair['left_only']}, Focused only {pair['right_only']}.",
            f"- Mean focused minus earlier time on shared successes {format_time(pair['mean_right_minus_left_s'])} s, Negative means faster.",
            f"- Largest initial joint difference {pair['max_initial_joint_difference']}, Largest initial pose component difference {pair['max_initial_object_component_difference']}."]
        if pair.get('interrupted_pairs'):
            lines.append(f"- Of these, {pair['interrupted_pairs']} pairs include interrupted trials. Excluding them, {pair['completed_pairs_checked']} complete pairs have earlier-only results of {pair['left_only_completed_pairs']}, Focused only {pair['right_only_completed_pairs']}, Both failed {pair['both_failed_completed_pairs']}.")
    lines += [f"- Verification {summary['registered_hashes_verified']} registered hashes. Settings matched.",
        f"- Initial revision`{summary.get('development_commit','see protocol.json')}`, Online code unchanged. Experiment seed `2026111819`.",
        '- Every scene has external occlusion of varying severity. Before registration, overlapping screens moved along negative X in 1 cm steps to reach at least 5 mm clearance. Both arms share the revised layouts. See scene_setup_audit.json.',
        '- Grasp planning uses a relaxed map with physical collisions enabled. Camera planning uses measured geometry. These data give no safety guarantee in unknown space.',
        '- Preannotated models provide visible labels only. Fusion retains past observations. This batch excludes segmentation and pose estimation error. The view score never uses the full mesh.',
        '- Fused frames accumulate during motion. Execution depends on candidate evidence and stability. Repeats at two fixed orientations add no new layouts.',
        '- An offline visualization export used one CPU thread during early trials. No other GPU inference ran concurrently. Wall times reflect the actual workload.',
        '- Object scale, contact geometry and part size vary. The shared 0.3 m TSDF can clip long tools.', '',
        '## Criterion sensitivity', '', '| Method | 3 mm All contacts | 5 mm All contacts | Legacy 5 mm / 50% | Primary criterion | Legacy 5 mm / 90% |', '|---|---:|---:|---:|---:|---:|']
    for m,s in summary['methods'].items():
        lines.append(f"| {shared.NAMES[m]} | {s['legacy_strict_successes']} | {s['strict_5mm_successes']} | {s['force_50_successes']} | {s['primary_successes']} | {s['force_90_successes']} |")
    lines += ['', '## Immediate failure under the primary criterion', '', '| ID | Object / Part | Method | Recorded evidence |', '|---:|---|---|---|']
    for r in rows:
        if r['primary_part_success']:continue
        if r['physical_success']:
            shares=r.get('target_force_fraction_for_criterion_by_finger',r['target_force_fraction_min_by_finger'])
            reason=f"Pickup with per-finger target fractions {shares['9']:.1%}/{shares['10']:.1%}, below the part requirement."
        elif not r['validation_trace']:
            reason=f"Full precheck never started. Maximum compatible quality {r['max_compatible_quality']:.3f}, Peak retained {r['max_candidates']} IK candidates. Stop reason {r['stop_reason']}."
        else:
            phase=phases[r['global_trial']]
            reason=phase['explanation']
            if phase['grasp_environment_contact'] and not phase['failed_motion_with_environment_contact']:
                kinds=sorted({x['kind'] for x in phase['contacts_by_link_and_phase'] if x['phase']=='grasp_execution' and x['kind'] in ('table','non_target')})
                reason+=', Execution also recorded'+(', '.join('Table' if x=='table' else 'Occluder' for x in kinds))+'contacts. Co-occurrence alone does not establish cause.'
        lines.append(f"| {r['global_trial']} | {r['object_name']} / {r['part_task_name']} | {shared.NAMES[r['method']]} | {reason} |")
    lines += ['', '## Individual trials', '', '| ID | Object / Part | Orientation | Repeat | Method | Pickup | Part success | s | Fused frames | View decisions |', '|---:|---|---|---:|---|---|---|---:|---:|---:|']
    for r in rows:
        lines.append(f"| {r['global_trial']} | {r['object_name']} / {r['part_task_name']} | {r['scene_id']} | {r['repeat']} | {shared.NAMES[r['method']]} | {r['physical_success']} | {r['primary_part_success']} | {r['total_task_s']:.2f} | {r['vgn_calls']} | {r['view_decisions']} |")
    (base/'analysis/catalog_report.md').write_text('\n'.join(lines)+'\n')
    (base/'analysis/catalog_task_summary.json').write_text(json.dumps(task_rows,ensure_ascii=False,indent=2)+'\n')


def plot(out, summary):
    # The shared plot has a historical four-arm title. Do not reuse that label.
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.font_manager import FontProperties
    font=FontProperties(family='DejaVu Sans')
    fig,ax=plt.subplots(figsize=(8,4.5))
    for m,v in summary['methods'].items():
        ax.plot([20,30,45,60],[v['deadlines'][str(t)]/v['n'] for t in (20,30,45,60)],marker='o',label=shared.NAMES[m])
    ax.set_ylim(0,1.05);ax.set_xlabel('Task deadline / s',fontproperties=font)
    ax.set_ylabel('Task completion fraction by deadline',fontproperties=font)
    ax.set_title('All part tasks with a shared backend',fontproperties=font)
    ax.grid(alpha=.2);ax.legend(prop=font);fig.tight_layout();fig.savefig(out/'catalog_deadlines.png',dpi=150);plt.close(fig)


if __name__=='__main__':
    shared.report=report
    shared.plot=plot
    shared.main()
