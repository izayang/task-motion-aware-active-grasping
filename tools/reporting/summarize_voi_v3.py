"""Summarize the 30-layout development or 50-layout held-out paired experiment."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path

import numpy as np


ARMS = ('voi_g4_full', 'voi_g4', 'random_nbv')
COMPARISONS = ((ARMS[0], ARMS[2]), (ARMS[1], ARMS[2]), (ARMS[0], ARMS[1]))
BINARY = ('task_success', 'clean_task_success', 'physical', 'part_success', 'drop')
METRICS = (*BINARY[:4], 'task_s', 'search_time', 'grasp_time', 'observation_cm',
           'moves', 'moveit_calls', 'order_s', 'view_frames', 'drop')
HISTORICAL = dict(task_success='task', clean_task_success='clean', task_s='task_s',
                  observation_cm='observation_cm', moves='moves', moveit_calls='moveit_calls',
                  order_s='order_s', view_frames='frames', drop='drop')
ROOT = Path(__file__).resolve().parents[2]
REFERENCE = (ROOT.parent / 'task-motion-aware-active-grasping/baseline/view_comparison'
             / 'lazy_random_200/trials.json')
SEED, REPLICATES = 271202, 40000


def read(path):
    return json.loads(path.read_text())


def drop_proxy(path, table_height):
    """Match the historical screen-drop proxy on all active physics frames."""
    with path.open() as stream:
        for line in stream:
            frame = json.loads(line)
            if frame['phase'] not in ('initialization', 'finished'):
                if any(pos[2] < table_height - .10 for pos, _ in frame['objects'][1:]):
                    return 1
    return 0


def failure_reason(audit):
    if audit['task_success']:
        return None
    if audit['part_success']:
        return 'direction_mismatch'
    if audit['physical']:
        return 'part_contact_mismatch'
    if audit['result'] == 'succeeded':
        return 'terminal_pickup_failed'
    return audit['result']


def consecutive_view_revisits(decisions):
    poses = [np.asarray(d['poses'][d['chosen']]) for d in decisions if d.get('chosen') is not None]
    exact = nearby = 0
    for previous, current in zip(poses, poses[1:]):
        exact += int(np.allclose(previous, current, atol=1e-7, rtol=0))
        displacement = np.linalg.norm(previous[:3, 3] - current[:3, 3])
        trace = np.trace(previous[:3, :3].T @ current[:3, :3])
        nearby += int(displacement <= .075 and np.arccos(np.clip((trace-1)/2, -1, 1)) <= np.deg2rad(22))
    return dict(repeated_destinations=exact, nearby_destinations=nearby)


def load_stage(run, stage):
    plan = read(run / 'experiment_plan.json')
    strict = read(run / 'strict_results.json')
    raw = read(run / 'trial_records.json')
    heldout = {r['ablation_arm'] for r in plan['trials']} == {'voi_g4_full', 'random_nbv'}
    arm_count, pair_count, start = (2, 25, 31) if heldout else (3, 15, 1)
    assert strict['reset_count'] == len(strict['rows']) == len(raw) == len(plan['trials']) == arm_count * pair_count
    rows = []
    for i, (r, a, planned) in enumerate(zip(raw, strict['rows'], plan['trials']), 1):
        assert i == r['global_trial'] == a['trial']
        assert all(r[k] == v for k, v in planned.items())
        assert (r['case_id'], r['ablation_arm']) == (a['case_id'], a['arm'])
        assert r['pair_number'] == start + pair_count*(stage-1) + (i-1)//arm_count
        paths, times = r['path_decisions'], r['official']
        obs = a['observation_m'] * 100
        values = {k: int(a[k]) for k in BINARY[:4]}
        values.update(task_s=a['task_s'], search_time=times['search_time'],
                      grasp_time=times.get('grasp_time', 0.), observation_cm=obs,
                      moves=sum('execution' in d for d in paths),
                      moveit_calls=sum(bool(p.get('ik_solved')) for d in paths for p in d['paths']),
                      order_s=sum(d['view_objective']['order_wall_s'] for d in paths),
                      view_frames=a['view_frames'],
                      drop=drop_proxy(run/a['physics_file'], r['known_table_prior']['height_m']))
        assert np.isclose(values['task_s'], values['search_time'] + values['grasp_time'])
        if heldout:
            values.update(consecutive_view_revisits(paths))
        rows.append(dict(stage=stage, trial=i, pair=r['pair_number'], case_id=a['case_id'],
                         seed=r['backend_seed'], arm=a['arm'], failure_reason=failure_reason(a), **values))
    if heldout:
        first = Counter(r['arm'] for r in rows[::2])
        expected_voi_first = 12 if stage == 1 else 13
        assert first == {'voi_g4_full': expected_voi_first, 'random_nbv': pair_count - expected_voi_first}
        for a, b in zip(rows[::2], rows[1::2]):
            assert {a['arm'], b['arm']} == {'voi_g4_full', 'random_nbv'}
    else:
        for position in range(3):
            assert Counter(r['arm'] for r in rows[position::3]) == dict.fromkeys(ARMS, 5)
    receipt = dict(algorithm_commit=plan['algorithm_commit'], trials=len(rows),
                   resets=strict['reset_count'], rejection_snapshots=len(strict['snapshots']),
                   plan_sha256=read(run/'protocol.json')['plan_sha256'])
    if heldout:
        receipt['outcomes'] = {}
        for arm in ('voi_g4_full', 'random_nbv'):
            group = [r for r in rows if r['arm'] == arm]
            receipt['outcomes'][arm] = {key: sum(r[key] for r in group)
                                        for key in ('task_success', 'clean_task_success')}
    return rows, receipt


def describe(rows, metrics):
    stats = {}
    for metric in metrics:
        values = [row[metric] for row in rows]
        assert np.isfinite(values).all()
        stats[metric] = dict(mean=float(np.mean(values)), median=float(np.median(values)))
        if metric in BINARY:
            stats[metric]['count'] = sum(values)
    return dict(n=len(rows), metrics=stats)


def heldout_behavior(rows):
    return dict(repeated_destination_transitions=sum(r['repeated_destinations'] for r in rows),
                nearby_destination_transitions=sum(r['nearby_destinations'] for r in rows),
                at_frame_limit=sum(r['view_frames'] >= 80 for r in rows),
                p90_task_s=float(np.percentile([r['task_s'] for r in rows], 90)),
                max_task_s=max(r['task_s'] for r in rows))


def paired(left, right, draws, metrics=METRICS):
    result = {}
    for metric in metrics:
        a = np.array([r[metric] for r in left])
        b = np.array([r[metric] for r in right])
        diff = a-b
        oriented = diff if metric in BINARY[:4] else -diff
        counts = dict(wins=int((oriented > 0).sum()), losses=int((oriented < 0).sum()),
                      ties=int((oriented == 0).sum()))
        ci = np.quantile(diff[draws].mean(axis=1), [.025, .975])
        result[metric] = dict(delta=float(diff.mean()), ci95=ci.tolist(), **counts)
        if metric == 'task_s':
            sampled = np.median(a[draws], axis=1) - np.median(b[draws], axis=1)
            result['median_task_s'] = dict(delta=float(np.median(a)-np.median(b)),
                                           ci95=np.quantile(sampled, [.025, .975]).tolist(), **counts)
    return result


def summarize(out, reference):
    rows, stages = [], {}
    for stage in (1, 2):
        stage_rows, stages[f'stage{stage}'] = load_stage(out/f'stage{stage}', stage)
        rows.extend(stage_rows)
    assert stages['stage1']['algorithm_commit'] == stages['stage2']['algorithm_commit']
    names = [arm for arm in ARMS if any(r['arm'] == arm for r in rows)]
    heldout = len(names) == 2
    arms = {arm: [r for r in rows if r['arm'] == arm] for arm in names}
    layouts = [(r['pair'], r['case_id'], r['seed']) for r in arms[ARMS[0]]]
    assert len(layouts) == len({case for _, case, _ in layouts}) == (50 if heldout else 30)
    assert all([(r['pair'], r['case_id'], r['seed']) for r in group] == layouts for group in arms.values())
    orders = Counter(tuple(r['arm'] for r in rows[i:i+len(names)])
                     for i in range(0, len(rows), len(names)))
    if heldout:
        assert orders == {tuple(names): 25, tuple(reversed(names)): 25}
    else:
        assert len(orders) == 6 and set(orders.values()) == {5}
    history = read(reference)
    historical = {}
    historical_rows = {}
    for arm in ('lazy_g4', 'random_nbv'):
        matched = [r for r in history if r['arm'] == arm and r['case'] in {c for _, c, _ in layouts}]
        matched.sort(key=lambda r: r['pair'])
        assert [(r['pair'], r['case'], r['seed']) for r in matched] == layouts
        normalized = [{k: r[v] for k, v in HISTORICAL.items()} for r in matched]
        historical_rows[arm] = normalized
        historical[arm] = describe(normalized, HISTORICAL)
    draws = np.random.default_rng(SEED).integers(0, len(layouts), size=(REPLICATES, len(layouts)))
    comparisons = {f'{a} minus {b}': paired(arms[a], arms[b], draws)
                   for a, b in COMPARISONS if a in arms and b in arms}
    if heldout:
        for arm, group in historical_rows.items():
            comparisons[f'voi_g4_full minus historical {arm}'] = paired(arms['voi_g4_full'], group, draws, HISTORICAL)
    joint = [(a['task_s'], b['task_s']) for a, b in zip(arms['voi_g4_full'], arms['random_nbv'])
             if a['task_success'] and b['task_success']]
    joint_times = dict(layouts=len(joint))
    if joint:
        joint_times.update(zip(('voi_g4_full', 'random_nbv'), np.mean(joint, axis=0).tolist()))
    behavior = {arm: heldout_behavior(group) for arm, group in arms.items()} if heldout else {}
    return dict(stages=stages, jointly_successful_mean_s=joint_times, behavior=behavior,
                orders={' then '.join(k): v for k, v in orders.items()},
                layouts=len(layouts), trials=len(rows), rows=rows,
                arms={k: dict(describe(v, METRICS),
                              failure_reasons=dict(Counter(r['failure_reason'] for r in v if r['failure_reason'])))
                      for k, v in arms.items()},
                historical=historical, reference=str(reference),
                reference_sha256=hashlib.sha256(reference.read_bytes()).hexdigest(),
                bootstrap=dict(seed=SEED, replicates=REPLICATES, unit='layout', interval='percentile 95%'),
                paired=comparisons)


def metric_label(key):
    labels = dict(task_success='Task success', clean_task_success='Clean task success',
                  physical='Physical pickup', part_success='Part success', task_s='Task time (s)',
                  median_task_s='Median task time (s)', search_time='Search time (s)',
                  grasp_time='Grasp time (s)', observation_cm='Observation travel (cm)',
                  moves='Observation moves', moveit_calls='View MoveIt calls',
                  order_s='View ordering (s)', view_frames='View frames', drop='Screen drop')
    return labels[key]


def render(data):
    arms = data['arms']
    groups = [*arms.values(), *data['historical'].values()]
    comparison = data['paired']['voi_g4_full minus random_nbv']
    task, clean, timing = (comparison[k] for k in ('task_success', 'clean_task_success', 'task_s'))
    task_low, task_high = (100*x for x in task['ci95'])
    clean_low, clean_high = (100*x for x in clean['ci95'])
    time_low, time_high = timing['ci95']
    uncertainty = (' The interval includes zero, leaving the direction of the strict-success difference uncertain.'
                   if task_low <= 0 <= task_high else '')
    full, random = (arms[k]['metrics'] for k in ('voi_g4_full', 'random_nbv'))
    n = data['layouts']
    design = ('Pairs 31–80 are the untouched held-out cohort. Stage 1 covered pairs 31–55 '
              '(12 VOI-first, 13 random-first). Stage 2 covered pairs 56–80 (13 VOI-first, '
              '12 random-first).' if n == 50 else
              'Pairs 1–30 are the development cohort for v3.2. Each stage contains 15 layouts. '
              'Each of the six arm orders occurred five times overall.')
    title = 'Untouched-HeldOut-50' if n == 50 else 'Dev-Iter1'
    lines = [f'# {title} grasp benchmark', '',
             f"**Full VOI succeeded on {full['task_success']['count']}/{n} layouts and random NBV on "
             f"{random['task_success']['count']}/{n}.** Full VOI alone succeeded on {task['wins']} layouts "
             f"and random NBV alone on {task['losses']}. The paired success difference was "
             f"{100*task['delta']:+.1f} percentage points (95% CI {task_low:+.1f} to {task_high:+.1f}).{uncertainty} "
             f"The clean-success difference was {100*clean['delta']:+.1f} points (95% CI {clean_low:+.1f} "
             f"to {clean_high:+.1f}), and the mean task-time "
             f"difference was {timing['delta']:+.2f} s (95% CI {time_low:+.2f} to {time_high:+.2f}).", '',
             f"All {data['trials']} attempts are included. {design}", '',
             f"Algorithm commit `{data['stages']['stage1']['algorithm_commit']}`.", '',
             '## All-attempt outcomes and timing', '',
             'Strict task success requires a terminal pickup, the required part contact, and the requested approach '
             'direction. Clean task success additionally requires zero recorded incidental contact in active phases. '
             f'Binary outcomes show count out of {n} and percentage. Other rows show means unless labeled median. '
             'The last two columns give historical observations matched on pair number, case ID, and backend seed. '
             'A dash marks a field absent from the historical trial export.', '',
             '| Metric | ' + ' | '.join([*arms, 'Historical lazy_g4', 'Historical random_nbv']) + ' |',
             '|---|' + '---:|' * len(groups)]
    keys = list(METRICS)
    keys.insert(keys.index('task_s')+1, 'median_task_s')
    for k in keys:
        cells = []
        for group in groups:
            metric = group['metrics'].get('task_s' if k == 'median_task_s' else k)
            if metric is None:
                cells.append('—')
            elif k in BINARY:
                cells.append(f"{metric['count']}/{n} ({metric['mean']:.1%})")
            else:
                cells.append(f"{metric['median' if k=='median_task_s' else 'mean']:.3f}")
        lines.append('| ' + ' | '.join([metric_label(k), *cells]) + ' |')
    lines += ['', 'Task time is search plus grasp execution. An attempt that never entered grasp execution '
              'contributes zero grasp seconds. Observation travel is the measured camera path. Moves count '
              'executed observation trajectories. View MoveIt calls count IK-solved view planning attempts. '
              'Screen drop counts layouts where any occluder center fell over 10 cm below the table during an active phase.',
              '', '## Task failures', '']
    for arm, group in arms.items():
        breakdown = ', '.join(f'{k} ({n})' for k, n in sorted(group['failure_reasons'].items())) or 'none'
        lines.append(f"- **{arm}** had {sum(group['failure_reasons'].values())} task failures ({breakdown}).")
    if data['behavior']:
        lines += ['', '## View revisits and long trials', '',
                  '| Arm | Repeated destinations | Destinations within tabu thresholds | Trials reaching 80 frames | 90th percentile task time (s) | Longest task (s) |',
                  '|---|---:|---:|---:|---:|---:|']
        for arm, b in data['behavior'].items():
            lines.append(f"| {arm} | {b['repeated_destination_transitions']} | {b['nearby_destination_transitions']} | "
                         f"{b['at_frame_limit']} | {b['p90_task_s']:.2f} | {b['max_task_s']:.2f} |")
        lines += ['', 'Revisit counts compare consecutive commanded destination poses in each trial. '
                  'The proximity thresholds are 7.5 cm and 22°. Task-time percentiles include all attempts.']
    lines += ['', '## Paired differences', '',
              'Each difference is the first arm minus the second. Intervals are pointwise percentile 95% intervals '
              f'from 40,000 resamples of the same {n} layout pairs with replacement (seed 271202). Binary differences '
              'are percentage points. Other differences use the original units. The median row subtracts the two '
              'arm medians in each resample. Wins, losses, and ties compare individual layouts, using higher success '
              'or lower time, travel, planning effort, frame count, and drop incidence.']
    for comparison, results in data['paired'].items():
        lines += ['', f'### {comparison}', '', '| Metric | Difference | Paired 95% CI | Wins / losses / ties |',
                  '|---|---:|---:|---:|']
        for k in keys:
            if k not in results:
                continue
            s = results[k]
            scale = 100 if k in BINARY else 1
            low, high = s['ci95']
            unit = ' (pp)' if k in BINARY else ''
            lines.append(f"| {metric_label(k)}{unit} | {scale*s['delta']:+.3f} | "
                         f"{scale*low:+.3f} to {scale*high:+.3f} | {s['wins']} / {s['losses']} / {s['ties']} |")
    joint = data['jointly_successful_mean_s']
    if joint['layouts']:
        lines += ['', f"On the {joint['layouts']} layouts where both current arms succeeded, mean task time "
                  f"was {joint['voi_g4_full']:.2f} s for full VOI and {joint['random_nbv']:.2f} s for random NBV. "
                  "This timing comparison is conditional on both arms succeeding."]
    lines += ['', '## Audit and sources', '']
    for name, s in data['stages'].items():
        lines.append(f"- [{name} strict results]({name}/strict_results.json) cover {s['trials']} trials, "
                     f"{s['resets']} reset checks, and {s['rejection_snapshots']} replayed rejection snapshots.")
        if 'outcomes' in s:
            for arm, counts in s['outcomes'].items():
                lines.append(f"  - {arm} achieved {counts['task_success']}/25 strict successes "
                             f"and {counts['clean_task_success']}/25 clean successes.")
    if n == 50:
        lines.append('- [Frozen layout and counterbalance check](registration_check.txt)')
        lines.append('- [Four development-case diagnostic results](../voi_v3_2_diag4/diagnostic_report.md)')
    lines.append(f"- [Historical trial export]({data['reference']})")
    return '\n'.join(lines) + '\n'


def cohort_note(dev, heldout):
    dev_ids = {r['case_id'] for r in dev['rows']}
    hold_ids = {r['case_id'] for r in heldout['rows']}
    assert len(dev_ids) == 30 and len(hold_ids) == 50 and dev_ids.isdisjoint(hold_ids)
    assert {r['pair'] for r in dev['rows']} == set(range(1, 31))
    assert {r['pair'] for r in heldout['rows']} == set(range(31, 81))
    lines = ['# ActiveGrasp results across 80 distinct layouts', '',
             'The first 30 layouts informed the v3.2 changes. Pairs 31–80 provide the held-out '
             'comparison of the frozen v3.2 policy with a contemporaneous random baseline. '
             'The cohorts used different VOI revisions, so each has its own paired estimate.']
    for title, data, reference in [('Dev-Iter1 · pairs 1–30', dev, '../voi_v3_formal_30/report.md'),
                                   ('Untouched-HeldOut-50 · pairs 31–80', heldout, 'report.md')]:
        n = data['layouts']
        commit = data['stages']['stage1']['algorithm_commit'][:7]
        lines += ['', f'## {title}', '',
                  f"Revision `{commit}` ran {data['trials']} trials over {n} layouts. "
                  f"[Full cohort report]({reference})", '',
                  '| Arm | Strict task success | Clean task success | Mean task time (s) | Median task time (s) |',
                  '|---|---:|---:|---:|---:|']
        for arm, group in data['arms'].items():
            m = group['metrics']
            lines.append(f"| {arm} | {m['task_success']['count']}/{n} | {m['clean_task_success']['count']}/{n} | "
                         f"{m['task_s']['mean']:.2f} | {m['task_s']['median']:.2f} |")
        delta = data['paired']['voi_g4_full minus random_nbv']['task_success']
        lo, hi = delta['ci95']
        lines += ['', f"Full VOI minus random NBV strict success was {100*delta['delta']:+.1f} percentage "
                  f"points (paired 95% CI {100*lo:+.1f} to {100*hi:+.1f})."]
    return '\n'.join(lines) + '\n'


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--reference', type=Path, default=REFERENCE)
    parser.add_argument('--dev-summary', type=Path, help='Iteration 1 summary for the 80-layout cohort note')
    args = parser.parse_args()
    summary = summarize(args.output, args.reference)
    (args.output/'report.md').write_text(render(summary))
    (args.output/'summary.json').write_text(json.dumps(summary, allow_nan=False, indent=2) + '\n')
    if args.dev_summary:
        (args.output/'combined_80.md').write_text(cohort_note(read(args.dev_summary), summary))
