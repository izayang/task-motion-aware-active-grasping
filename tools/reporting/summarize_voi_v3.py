"""Summarize two strictly audited 15-layout stages and the matched historical trials."""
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


def load_stage(run, stage):
    plan = read(run / 'experiment_plan.json')
    strict = read(run / 'strict_results.json')
    raw = read(run / 'trial_records.json')
    assert strict['reset_count'] == len(strict['rows']) == len(raw) == len(plan['trials']) == 45
    rows = []
    for i, (r, a, planned) in enumerate(zip(raw, strict['rows'], plan['trials']), 1):
        assert i == r['global_trial'] == a['trial']
        assert all(r[k] == v for k, v in planned.items())
        assert (r['case_id'], r['ablation_arm']) == (a['case_id'], a['arm'])
        assert r['pair_number'] == 15*(stage-1) + (i-1)//3 + 1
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
        rows.append(dict(stage=stage, trial=i, pair=r['pair_number'], case_id=a['case_id'],
                         seed=r['backend_seed'], arm=a['arm'], failure_reason=failure_reason(a), **values))
    for position in range(3):
        assert Counter(r['arm'] for r in rows[position::3]) == dict.fromkeys(ARMS, 5)
    receipt = dict(algorithm_commit=plan['algorithm_commit'], trials=len(rows),
                   resets=strict['reset_count'], rejection_snapshots=len(strict['snapshots']),
                   plan_sha256=read(run/'protocol.json')['plan_sha256'])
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


def paired(left, right, draws):
    result = {}
    for metric in METRICS:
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
    arms = {arm: [r for r in rows if r['arm'] == arm] for arm in ARMS}
    layouts = [(r['pair'], r['case_id'], r['seed']) for r in arms[ARMS[0]]]
    assert len(layouts) == len({case for _, case, _ in layouts}) == 30
    assert all([(r['pair'], r['case_id'], r['seed']) for r in group] == layouts for group in arms.values())
    orders = Counter(tuple(r['arm'] for r in rows[i:i+3]) for i in range(0, 90, 3))
    assert len(orders) == 6 and set(orders.values()) == {5}
    history = read(reference)
    historical = {}
    for arm in ('lazy_g4', 'random_nbv'):
        matched = [r for r in history if r['arm'] == arm and r['case'] in {c for _, c, _ in layouts}]
        assert sorted((r['pair'], r['case'], r['seed']) for r in matched) == layouts
        normalized = [{k: r[v] for k, v in HISTORICAL.items()} for r in matched]
        historical[arm] = describe(normalized, HISTORICAL)
    draws = np.random.default_rng(SEED).integers(0, len(layouts), size=(REPLICATES, len(layouts)))
    return dict(stages=stages, layouts=len(layouts), trials=len(rows), rows=rows,
                arms={k: dict(describe(v, METRICS),
                              failure_reasons=dict(Counter(r['failure_reason'] for r in v if r['failure_reason'])))
                      for k, v in arms.items()},
                historical=historical, reference=str(reference),
                reference_sha256=hashlib.sha256(reference.read_bytes()).hexdigest(),
                bootstrap=dict(seed=SEED, replicates=REPLICATES, unit='layout', interval='percentile 95%'),
                paired={f'{a} minus {b}': paired(arms[a], arms[b], draws) for a, b in COMPARISONS})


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
    time_low, time_high = timing['ci95']
    full, random = (arms[k]['metrics'] for k in ('voi_g4_full', 'random_nbv'))
    lines = ['# VOI grasp benchmark on 30 frozen layouts', '',
             f"**Full VOI succeeded on {full['task_success']['count']}/30 layouts and random NBV on "
             f"{random['task_success']['count']}/30.** Full VOI alone succeeded on {task['wins']} layouts "
             f"and random NBV alone on {task['losses']}. The paired success difference was "
             f"{100*task['delta']:+.1f} percentage points (95% CI {task_low:+.1f} to {task_high:+.1f}). "
             f"The clean-success difference was {100*clean['delta']:+.1f} points, and the mean task-time "
             f"difference was {timing['delta']:+.2f} s (95% CI {time_low:+.2f} to {time_high:+.2f}).", '',
             'All 90 attempts are included. Each stage contains 15 layouts and 45 trials. '
             'Each arm occupied each trial position five times per stage. Across both stages, '
             'each of the six arm orders occurred five times.', '',
             f"Algorithm commit `{data['stages']['stage1']['algorithm_commit']}`.", '',
             '## All-attempt outcomes and timing', '',
             'Binary outcomes show count out of 30 and percentage. Other rows show means unless labeled median. '
             'The last two columns give historical observations matched on pair number, case ID, and backend seed. '
             'A dash marks a field absent from the historical trial export.', '',
             '| Metric | voi_g4_full | voi_g4 | random_nbv | Historical lazy_g4 | Historical random_nbv |',
             '|---|---:|---:|---:|---:|---:|']
    keys = list(METRICS)
    keys.insert(keys.index('task_s')+1, 'median_task_s')
    for k in keys:
        cells = []
        for group in groups:
            metric = group['metrics'].get('task_s' if k == 'median_task_s' else k)
            if metric is None:
                cells.append('—')
            elif k in BINARY:
                cells.append(f"{metric['count']}/30 ({metric['mean']:.1%})")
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
    lines += ['', '## Paired differences', '',
              'Each difference is the first arm minus the second. Intervals are pointwise percentile 95% intervals '
              'from 40,000 resamples of the same 30 layout pairs with replacement (seed 271202). Binary differences '
              'are percentage points. Other differences use the original units. The median row subtracts the two '
              'arm medians in each resample. Wins, losses, and ties compare individual layouts, using higher success '
              'or lower time, travel, planning effort, frame count, and drop incidence.']
    for comparison, results in data['paired'].items():
        lines += ['', f'### {comparison}', '', '| Metric | Difference | Paired 95% CI | Wins / losses / ties |',
                  '|---|---:|---:|---:|']
        for k in keys:
            s = results[k]
            scale = 100 if k in BINARY else 1
            low, high = s['ci95']
            unit = ' (pp)' if k in BINARY else ''
            lines.append(f"| {metric_label(k)}{unit} | {scale*s['delta']:+.3f} | "
                         f"{scale*low:+.3f} to {scale*high:+.3f} | {s['wins']} / {s['losses']} / {s['ties']} |")
    lines += ['', '## Audit and sources', '']
    for name, s in data['stages'].items():
        lines.append(f"- [{name} strict results]({name}/strict_results.json) cover {s['trials']} trials, "
                     f"{s['resets']} reset checks, and {s['rejection_snapshots']} replayed rejection snapshots.")
    lines.append(f"- [Historical trial export]({data['reference']})")
    return '\n'.join(lines) + '\n'


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--reference', type=Path, default=REFERENCE)
    args = parser.parse_args()
    summary = summarize(args.output, args.reference)
    (args.output/'report.md').write_text(render(summary))
    (args.output/'summary.json').write_text(json.dumps(summary, allow_nan=False, indent=2) + '\n')
