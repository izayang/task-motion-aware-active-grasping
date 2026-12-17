"""Compare exactly the scenes with two audited outcomes from completed checkpoints."""
import argparse
from collections import Counter
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from export_registered400 import table
from summarize_voi_v3 import BINARY, METRICS, failure_reason, metric_label

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'benchmarks/occlusion'))
from register_voi_multi400 import RAW, REFERENCE, VOI, RANDOM, read, save, sha

HISTORY = ('geometry', 'region', 'coupled', 'focused')
NAMES = dict(geometry='Geometry NBV', region='Task region NBV', coupled='Original coupled policy',
             focused='Focused (default)', random_nbv='Same-batch Random-NBV',
             voi_g4_full='ActiveGrasp v3.2 (VOI-TAMP)')
GROUPS = dict(object_id='Object', part_label='Part task', band='Occlusion band', obstacle_count='Obstacle count')


def motion_and_drop(path, entry_time, table_height):
    # The teammate's observation window ends at the first actual executor event.
    camera, joints, before_entry = [], [], []
    drop = False
    with path.open() as stream:
        for line in stream:
            f = json.loads(line)
            camera.append(f['camera_link_xyz'])
            joints.append(f['joints'][:7])
            before_entry.append(entry_time is None or f['epoch_s'] < entry_time)
            if f['phase'] not in ('initialization', 'finished'):
                drop |= any(pos[2] < table_height - .10 for pos, _ in f['objects'][1:])
    observation_m = np.linalg.norm(np.diff(camera, axis=0), axis=1)[before_entry[1:]].sum()
    joint_rad = np.linalg.norm(np.diff(joints, axis=0), axis=1).sum()
    return float(observation_m), float(joint_rad), int(drop)


def extract(run, r, a):
    paths, times = r['path_decisions'], r['official']
    events = r['executor'].get('execution_events', [])
    entry = events[0]['epoch_s'] if events else None
    camera, joints, drop = motion_and_drop(run/a['physics_file'], entry, r['known_table_prior']['height_m'])
    row = {k: int(a[k]) for k in BINARY[:4]}
    row.update(case_id=r['case_id'], task_s=a['task_s'], search_time=times['search_time'],
               grasp_time=times.get('grasp_time', 0.), observation_cm=100*a['observation_m'],
               moves=sum('execution' in d for d in paths),
               moveit_calls=sum(bool(p.get('ik_solved')) for d in paths for p in d['paths']),
               order_s=sum(d['view_objective']['order_wall_s'] for d in paths),
               view_frames=a['view_frames'], drop=drop, failure=failure_reason(a),
               observation_m=camera, total_joint_rad=joints, entered=bool(events),
               object_id=r['object_id'], part_label=r['object_name']+'/'+r['part_task_name'],
               obstacle_count=r['obstacle_count'], band=r['band'])
    assert np.isclose(row['task_s'], row['search_time'] + row['grasp_time'])
    return row


def completed(out, reg, partial):
    arms = {VOI: [], RANDOM: []}
    stages = []
    for st in reg['stages']:
        base = out/st['name']
        ck = base/'checkpoint.json'
        if not ck.exists() or read(ck)['kept'] < st['n']:
            if partial:
                break
            raise ValueError(f'Incomplete stage {base.name}')
        state = read(ck)
        assert state['kept'] == st['n'] and sha(base/'experiment_plan.json') == st['plan_sha256']
        plan = read(base/'experiment_plan.json')['trials']
        offset = 0
        for part in state['parts']:
            n = part['n']
            if not n:
                continue
            run = out/part['directory']
            assert n % 2 == 0 and sha(run/part['audit']) == part['audit_sha256']
            assert sha(run/'protocol.json') == part['protocol_sha256']
            audit = read(run/part['audit'])
            records = read(run/'trial_records.json')[:n]
            assert n == audit['reset_count'] == len(audit['rows']) == len(records)
            for i, (r, a) in enumerate(zip(records, audit['rows']), 1):
                expected = plan[offset]
                assert r['global_trial'] == i == a['trial']
                assert all(r[k] == v for k, v in expected.items() if k not in ('global_trial', 'config'))
                assert (a['case_id'], a['arm']) == (r['case_id'], r['ablation_arm'])
                arms[a['arm']].append(extract(run, r, a))
                offset += 1
        assert offset == len(plan) == st['n']
        stages.append(base.name)
    ids = [r['case_id'] for r in arms[VOI]]
    if not ids:
        raise ValueError('No completed stage to report')
    assert len(ids) == len(set(ids)) and ids == [r['case_id'] for r in arms[RANDOM]]
    if not partial:
        assert len(ids) == 400
    return arms, stages


def match_history(arms, reference):
    for method in HISTORY:
        rows = reference[method]
        indexed = {r['case_id']: r for r in rows}
        assert len(indexed) == len(rows) == 400
        matched = []
        for current in arms[VOI]:
            r = indexed[current['case_id']]
            assert r['method'] == method and all(r[k] == current[k] for k in GROUPS)
            matched.append(dict(case_id=r['case_id'], physical=int(r['physical_success']),
                                task_s=r['search_time_s']+r['grasp_time_s'], entered=r['accepted'],
                                observation_m=r['observation_camera_m'], total_joint_rad=r['total_joint_rad'],
                                **{k: r[k] for k in GROUPS}))
        arms[method] = matched


def wilson(k, n):
    z = 1.959963984540054
    p = k/n
    center = p + z*z/(2*n)
    radius = z * np.sqrt((p*(1-p) + z*z/(4*n))/n)
    return [max(0., (center-radius)/(1+z*z/n)), min(1., (center+radius)/(1+z*z/n))]


def pickup_stats(rows):
    successes = [r for r in rows if r['physical']]
    k, n = len(successes), len(rows)
    times = [r['task_s'] for r in successes]
    return dict(n=n, pickups=k, rate=k/n, wilson95=wilson(k, n),
                entered=sum(r['entered'] for r in rows),
                post_entry_loss=sum(r['entered'] and not r['physical'] for r in rows),
                mean_s=float(np.mean(times)) if k else None,
                median_s=float(np.median(times)) if k else None,
                p90_s=float(np.percentile(times, 90)) if k else None,
                observation_m=float(np.mean([r['observation_m'] for r in successes])) if k else None,
                total_joint_rad=float(np.mean([r['total_joint_rad'] for r in successes])) if k else None)


def comparison(left, right, metrics, seed, reps):
    # Bound peak working memory even for the paired median at N=400.
    rng = np.random.default_rng(seed)
    result = {}
    n = len(left)
    if not n:
        return result
    assert [r['case_id'] for r in left] == [r['case_id'] for r in right]
    draws = rng.integers(n, size=(reps, n), dtype=np.int32)
    for key in metrics:
        a, b = (np.array([r[key] for r in group], dtype=float) for group in (left, right))
        diff = a-b
        oriented = diff if key in BINARY[:4] else -diff
        counts = dict(wins=int(sum(oriented > 0)), losses=int(sum(oriented < 0)), ties=int(sum(oriented == 0)))
        means, medians = [], []
        for start in range(0, reps, 1000):
            idx = draws[start:start+1000]
            means.extend(diff[idx].mean(axis=1))
            if key == 'task_s':
                medians.extend(np.median(a[idx], axis=1) - np.median(b[idx], axis=1))
        result[key] = dict(delta=float(diff.mean()), ci95=np.quantile(means, [.025,.975]).tolist(), **counts)
        if medians:
            result['median_task_s'] = dict(delta=float(np.median(a)-np.median(b)),
                                           ci95=np.quantile(medians, [.025,.975]).tolist(), **counts)
    return result


def joint_times(left, right, criterion, seed, reps):
    selected = [(a,b) for a,b in zip(left,right) if a[criterion] and b[criterion]]
    result = dict(n=len(selected), left=None, right=None, difference=None)
    if selected:
        a, b = zip(*selected)
        result.update(left=float(np.mean([r['task_s'] for r in a])), right=float(np.mean([r['task_s'] for r in b])),
                      difference=comparison(a,b,['task_s'],seed,reps)['task_s'])
    return result


def summarize(arms, reg, stages):
    seed, reps = reg['bootstrap_seed'], reg['bootstrap_replicates']
    master = {arm: pickup_stats(arms[arm]) for arm in NAMES}
    comparisons = {}
    for other in ('focused', RANDOM):
        a, b = arms[VOI], arms[other]
        comparisons[other] = dict(pickup=comparison(a,b,['physical'],seed,reps)['physical'],
                                  joint=joint_times(a,b,'physical',seed,reps))
    subgroups = {}
    for key in GROUPS:
        groups = {}
        for value in sorted({r[key] for r in arms[VOI]}):
            cells = {}
            for arm in NAMES:
                group = [r for r in arms[arm] if r[key] == value]
                s = pickup_stats(group)
                cells[arm] = {k: s[k] for k in ('n', 'pickups', 'mean_s')}
            groups[str(value)] = cells
        subgroups[key] = groups
    strict = {}
    for arm in (VOI, RANDOM):
        rows = arms[arm]
        strict[arm] = {k: float(np.mean([r[k] for r in rows])) for k in METRICS}
        strict[arm]['median_task_s'] = float(np.median([r['task_s'] for r in rows]))
        strict[arm]['failures'] = dict(Counter(r['failure'] for r in rows if r['failure']))
    paired_strict = comparison(arms[VOI], arms[RANDOM], METRICS, seed, reps)
    reasons = sorted(set(strict[VOI]['failures']) | set(strict[RANDOM]['failures']))
    failure_diffs = {}
    for reason in reasons:
        groups = [[dict(case_id=r['case_id'], failure=int(r['failure'] == reason)) for r in arms[k]] for k in (VOI,RANDOM)]
        failure_diffs[reason] = comparison(*groups,['failure'],seed,reps)['failure']
    return dict(n=len(arms[VOI]), case_ids=[r['case_id'] for r in arms[VOI]], stages=stages,
                bootstrap_seed=seed, bootstrap_replicates=reps, family_first_counts=reg['family_first_counts'],
                master=master, paired_pickups=comparisons, subgroups=subgroups, strict=strict,
                paired_strict=paired_strict, paired_failures=failure_diffs,
                jointly_successful_task=joint_times(arms[VOI], arms[RANDOM], 'task_success',seed,reps))


def fmt(x, places=2):
    return '—' if x is None else f'{x:.{places}f}'


def delta(d, scale=1):
    if d is None:
        return '—'
    lo, hi = d['ci95']
    return f"{scale*d['delta']:+.2f} [{scale*lo:+.2f}, {scale*hi:+.2f}]"


def wlt(d):
    return '—' if d is None else f"{d['wins']} / {d['losses']} / {d['ties']}"


def render(data):
    n = data['n']
    title = 'Full benchmark' if n == 400 else 'Partial benchmark'
    lines = [f'# {title} · multi400', f'{n} of 400 scenes completed in both arms ({2*n} audited attempts). '
             f'Last completed stage `{data["stages"][-1]}`.',
             '## 1. Physical pickup on matched scenes',
             'Each method contributes one attempt per completed case ID. Time is search plus grasp execution. '
             'Time and motion summaries use each method’s physical pickups. A dash marks an empty sample. '
             'Post-entry loss counts attempts that entered execution and failed to pick up the target.']
    rows = []
    for arm, s in data['master'].items():
        lo, hi = s['wilson95']
        rows.append([NAMES[arm], f"{s['pickups']}/{n} ({s['rate']:.2%}) [{lo:.2%}, {hi:.2%}]",
                     *[fmt(s[k], 3) for k in ('mean_s','median_s','p90_s','observation_m','total_joint_rad')],
                     f"{s['entered']}/{n}", s['post_entry_loss']])
    lines.append(table(['Method','Pickup (95% Wilson CI)','Mean time (s)','Median (s)','P90 (s)',
                        'Observation travel (m)','Total joint motion (rad)','Entered execution','Post-entry loss'], rows))
    lines.extend(['### Scene-paired pickup comparisons',
                  f'Differences are VOI minus the comparator. Pointwise 95% percentile intervals use '
                  f'{data["bootstrap_replicates"]:,} scene-paired resamples with seed {data["bootstrap_seed"]}. '
                  'Time differences use scenes where both methods picked up the target. Lower time wins.'])
    rows = []
    for other, d in data['paired_pickups'].items():
        joint = d['joint']
        rows.append([NAMES[other], delta(d['pickup'],100), wlt(d['pickup']), joint['n'],
                     delta(joint['difference']), wlt(joint['difference'])])
    lines.append(table(['Comparator','Pickup Δ (pp) [95% CI]','Pickup W / L / T','Joint pickups',
                        'Mean time Δ (s) [95% CI]','Time W / L / T'],rows))
    lines.append('Subgroup cells give pickup count / mean successful time in seconds.')
    for key, groups in data['subgroups'].items():
        rows = [[name, cells[VOI]['n'], *[f"{s['pickups']} / {fmt(s['mean_s'])}" for s in cells.values()]]
                for name, cells in groups.items()]
        lines += [f'### {GROUPS[key]}', table(['Group','Scenes',*NAMES.values()],rows)]
    lines += ['## 2. Strict physical audit',
              'All-attempt means include failures and zero grasp time before entry. Strict task success requires '
              'pickup, allowed-part contact and the requested direction. Clean success additionally requires zero '
              'incidental active-phase contacts. Screen drop records an occluder center over 10 cm below the table. '
              'View MoveIt calls count IK-solved view planning attempts. Differences use percentage points for rates. '
              'Wins favor higher success and lower time, motion, planning effort or failure incidence.']
    left, right = (data['strict'][k] for k in (VOI,RANDOM))
    rows = []
    for k, d in data['paired_strict'].items():
        values = [f'{round(r[k]*n)}/{n} ({r[k]:.1%})' if k in BINARY else fmt(r[k],3) for r in (left,right)]
        rows.append([metric_label(k), *values, delta(d,100 if k in BINARY else 1), wlt(d)])
    joint = data['jointly_successful_task']
    rows.append([f"Jointly successful task time (s), n={joint['n']}", fmt(joint['left']),fmt(joint['right']),
                 delta(joint['difference']), wlt(joint['difference'])])
    for cause, d in data['paired_failures'].items():
        rows.append([f'Failure · {cause}', *[f"{r['failures'].get(cause,0)}/{n}" for r in (left,right)],
                     delta(d,100),wlt(d)])
    lines.append(table(['Metric','VOI-TAMP','Random-NBV','Δ [paired 95% CI]','W / L / T'], rows))
    if not data['paired_failures']:
        lines.append('Both arms completed all strict tasks successfully.')
    lines += ['![Physical pickups and strict outcomes](comparison_multi400.png)',
              'Registration alternates the first arm in frozen suite order (200 scenes per order). '
              'VOI-first / Random-first counts by family across the registered schedule are ' +
              ', '.join(f"{family} {c[VOI]}/{c[RANDOM]}" for family,c in data['family_first_counts'].items()) + '.']
    return '\n\n'.join(lines) + '\n'


def plot(data, out):
    n = data['n']
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(11, 4), constrained_layout=True)
    labels = ['Geometry','Region','Coupled','Focused','Random-NBV','VOI-TAMP']
    colors = ['#8799a7']*4 + ['#cb7842','#16766c']
    for i, (s, color) in enumerate(zip(data['master'].values(), colors)):
        lo, hi = [100*x for x in s['wilson95']]
        ax.hlines(i, lo, hi, color=color, lw=3)
        ax.plot(100*s['rate'], i, 'o', color=color, ms=8, clip_on=False)
    ax.set(yticks=range(6), yticklabels=labels, xlim=(-3,103), xlabel='Pickup rate (%) · Wilson 95% CI',
           title='Physical pickup')
    ax.invert_yaxis()
    x = np.arange(3)
    for arm, offset, color, name in [(VOI,-.19,colors[-1],'VOI-TAMP'),(RANDOM,.19,colors[-2],'Random-NBV')]:
        rates = [100*data['strict'][arm][k] for k in ('physical','task_success','clean_task_success')]
        bx.bar(x+offset, rates, width=.36, color=color, label=name)
    bx.set(xticks=x, xticklabels=['Pickup','Strict task','Clean task'], ylim=(0,105),
           ylabel='All attempts (%)', title='Same-batch strict audit')
    bx.legend(loc='upper center', bbox_to_anchor=(.5,-.09), ncol=2, frameon=False)
    fig.suptitle(f'multi400  ·  {n} of 400 matched scenes')
    tmp = out/'comparison_multi400.tmp.png'
    fig.savefig(tmp,dpi=160)
    plt.close(fig)
    tmp.replace(out/'comparison_multi400.png')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--partial', action='store_true')
    args = parser.parse_args()
    reg = read(RAW/'registration.json')
    assert sha(REFERENCE) == reg['reference_sha256']
    arms, stages = completed(RAW, reg, args.partial)
    match_history(arms, read(REFERENCE))
    data = summarize(arms, reg, stages)
    text = render(data)
    plot(data, RAW)
    save(RAW/'summary.json', data)
    for name in (('report.md', 'progress_report.md') if args.partial else ('report.md',)):
        tmp = RAW/(name+'.tmp')
        tmp.write_text(text)
        tmp.replace(RAW/name)
    print(f"Wrote report for {data['n']} matched scenes", flush=True)


if __name__ == '__main__':
    main()
