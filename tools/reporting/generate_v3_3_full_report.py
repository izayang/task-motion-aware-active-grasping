"""Generate the full 7-method multi400 master report and strict audit for VOI-TAMP v3.3."""
from collections import Counter
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(ROOT / 'benchmarks/occlusion'))

from export_registered400 import table
from summarize_voi_v3 import BINARY, METRICS, metric_label
from register_voi_multi400 import RAW as V32_OUT, REFERENCE, VOI, RANDOM, read, save, sha
from register_voi_v3_3_multi400 import RAW as V33_OUT
from report_voi_multi400 import (
    GROUPS, HISTORY, completed as completed_v32, comparison, delta, extract, fmt,
    joint_times, match_history, pickup_stats, wilson, wlt
)

V33 = 'voi_g4_v3_3'
NAMES = dict(
    geometry='Geometry NBV',
    region='Task region NBV',
    coupled='Original coupled policy',
    focused='Focused (default)',
    random_nbv='Random-NBV (matched random baseline)',
    voi_g4_full='ActiveGrasp v3.2 (VOI-TAMP)',
    voi_g4_v3_3='ActiveGrasp v3.3 (VOI-TAMP v3.3)',
)


def completed_v33(out):
    reg = read(out / 'registration.json')
    assert reg['reference_sha256'] == sha(REFERENCE)
    rows = []
    stages = []
    for st in reg['stages']:
        base = out / st['name']
        state = read(base / 'checkpoint.json')
        assert state['kept'] == st['n'] and sha(base / 'experiment_plan.json') == st['plan_sha256']
        plan = read(base / 'experiment_plan.json')['trials']
        offset = 0
        for part in state['parts']:
            n = part['n']
            if not n:
                continue
            run = out / part['directory']
            assert sha(run / part['audit']) == part['audit_sha256']
            assert sha(run / 'protocol.json') == part['protocol_sha256']
            audit = read(run / part['audit'])
            records = read(run / 'trial_records.json')[:n]
            assert n == audit['reset_count'] == len(audit['rows']) == len(records)
            for i, (r, a) in enumerate(zip(records, audit['rows']), 1):
                expected = plan[offset]
                assert r['global_trial'] == i == a['trial']
                assert all(r[k] == v for k, v in expected.items() if k not in ('global_trial', 'config'))
                assert (a['case_id'], a['arm']) == (r['case_id'], VOI)
                rows.append(extract(run, r, a))
                offset += 1
        assert offset == len(plan) == st['n']
        stages.append(base.name)
    assert len(rows) == 400 and len({r['case_id'] for r in rows}) == 400
    return rows, stages


def build_summary():
    v32_reg = read(V32_OUT / 'registration.json')
    arms, _ = completed_v32(V32_OUT, v32_reg, partial=False)
    v33_rows, stages = completed_v33(V33_OUT)
    by_cid = {r['case_id']: r for r in v33_rows}
    anchor_ids = [r['case_id'] for r in arms[VOI]]
    arms[V33] = [by_cid[cid] for cid in anchor_ids]
    match_history(arms, read(REFERENCE))

    seed, reps = v32_reg['bootstrap_seed'], v32_reg['bootstrap_replicates']
    master = {arm: pickup_stats(arms[arm]) for arm in NAMES}
    paired_pickups = {}
    for other in ('focused', RANDOM, VOI):
        a, b = arms[V33], arms[other]
        paired_pickups[other] = dict(
            pickup=comparison(a, b, ['physical'], seed, reps)['physical'],
            joint=joint_times(a, b, 'physical', seed, reps),
        )

    subgroups = {}
    for key in GROUPS:
        groups = {}
        for value in sorted({r[key] for r in arms[V33]}):
            cells = {}
            for arm in NAMES:
                group = [r for r in arms[arm] if r[key] == value]
                s = pickup_stats(group)
                cells[arm] = {k: s[k] for k in ('n', 'pickups', 'mean_s')}
            groups[str(value)] = cells
        subgroups[key] = groups

    strict = {}
    for arm in (V33, VOI, RANDOM):
        rows = arms[arm]
        strict[arm] = {k: float(np.mean([r[k] for r in rows])) for k in METRICS}
        strict[arm]['median_task_s'] = float(np.median([r['task_s'] for r in rows]))
        strict[arm]['failures'] = dict(Counter(r['failure'] for r in rows if r['failure']))

    paired_vs_rnd = comparison(arms[V33], arms[RANDOM], METRICS, seed, reps)
    paired_vs_v32 = comparison(arms[V33], arms[VOI], METRICS, seed, reps)

    reasons = sorted(set(strict[V33]['failures']) | set(strict[VOI]['failures']) | set(strict[RANDOM]['failures']))
    failures_vs_rnd, failures_vs_v32 = {}, {}
    for reason in reasons:
        g_v33 = [dict(case_id=r['case_id'], failure=int(r['failure'] == reason)) for r in arms[V33]]
        g_rnd = [dict(case_id=r['case_id'], failure=int(r['failure'] == reason)) for r in arms[RANDOM]]
        g_v32 = [dict(case_id=r['case_id'], failure=int(r['failure'] == reason)) for r in arms[VOI]]
        failures_vs_rnd[reason] = comparison(g_v33, g_rnd, ['failure'], seed, reps)['failure']
        failures_vs_v32[reason] = comparison(g_v33, g_v32, ['failure'], seed, reps)['failure']

    return dict(
        n=400,
        stages=stages,
        bootstrap_seed=seed,
        bootstrap_replicates=reps,
        master=master,
        paired_pickups=paired_pickups,
        subgroups=subgroups,
        strict=strict,
        paired_strict_vs_random=paired_vs_rnd,
        paired_strict_vs_v32=paired_vs_v32,
        paired_failures_vs_random=failures_vs_rnd,
        paired_failures_vs_v32=failures_vs_v32,
        joint_task_vs_random=joint_times(arms[V33], arms[RANDOM], 'task_success', seed, reps),
        joint_task_vs_v32=joint_times(arms[V33], arms[VOI], 'task_success', seed, reps),
    )


def render_markdown(data):
    n = data['n']
    lines = [
        '# Full benchmark · multi400 · ActiveGrasp v3.3 (VOI-TAMP v3.3)',
        f'400 of 400 scenes completed with full strict physical contact audit. Last completed stage `{data["stages"][-1]}`.',
        '## 1. Physical pickup on matched scenes (7-method aligned table)',
        'Each method contributes one attempt per case ID across all 400 scenes of `multi400.json`. '
        'Time and motion summaries in Section 1 use each method’s physical pickups (matching the published `multi400` convention). '
        'Post-entry loss counts attempts that entered grasp execution and failed to pick up the target.',
    ]
    rows = []
    for arm, s in data['master'].items():
        lo, hi = s['wilson95']
        rows.append([
            NAMES[arm],
            f"{s['pickups']}/{n} ({s['rate']:.2%}) [{lo:.2%}, {hi:.2%}]",
            *[fmt(s[k], 3) for k in ('mean_s', 'median_s', 'p90_s', 'observation_m', 'total_joint_rad')],
            f"{s['entered']}/{n}",
            s['post_entry_loss'],
        ])
    lines.append(table([
        'Method', 'Pickup (95% Wilson CI)', 'Mean time (s)', 'Median (s)', 'P90 (s)',
        'Observation travel (m)', 'Total joint motion (rad)', 'Entered execution', 'Post-entry loss'
    ], rows))

    lines.extend([
        '### Scene-paired pickup comparisons (VOI-TAMP v3.3 minus comparator)',
        f'Pointwise 95% percentile intervals use {data["bootstrap_replicates"]:,} scene-paired resamples with seed {data["bootstrap_seed"]}. '
        'Time differences use scenes where both methods picked up the target.',
    ])
    rows = []
    for other, d in data['paired_pickups'].items():
        joint = d['joint']
        rows.append([
            NAMES[other], delta(d['pickup'], 100), wlt(d['pickup']), joint['n'],
            f"{fmt(joint['left'])} vs {fmt(joint['right'])}", delta(joint['difference']), wlt(joint['difference']),
        ])
    lines.append(table([
        'Comparator', 'Pickup Δ (pp) [95% CI]', 'Pickup W / L / T', 'Joint pickups',
        'Joint mean time (s)', 'Mean time Δ (s) [95% CI]', 'Time W / L / T'
    ], rows))

    lines.append('Subgroup cells give pickup count / mean successful time in seconds.')
    for key, groups in data['subgroups'].items():
        rows = [[name, cells[V33]['n'], *[f"{s['pickups']} / {fmt(s['mean_s'])}" for s in cells.values()]]
                for name, cells in groups.items()]
        lines += [f'### {GROUPS[key]}', table(['Group', 'Scenes', *NAMES.values()], rows)]

    lines += [
        '## 2. Strict physical audit (VOI-TAMP v3.3 vs Random-NBV & ActiveGrasp v3.2)',
        'All-attempt means include failures and zero grasp time before entry. Strict task success requires '
        'pickup, allowed-part bilateral dominant force >= 0.5, and requested approach direction. Clean task success '
        'additionally requires zero incidental active-phase contacts with obstacles or table.',
    ]
    s33, s32, srnd = data['strict'][V33], data['strict'][VOI], data['strict'][RANDOM]
    rows = []
    for k in data['paired_strict_vs_random']:
        d_rnd = data['paired_strict_vs_random'][k]
        d_v32 = data['paired_strict_vs_v32'][k]
        vals = [f'{round(r[k]*n)}/{n} ({r[k]:.1%})' if k in BINARY else fmt(r[k], 3) for r in (s33, srnd, s32)]
        scale = 100 if k in BINARY else 1
        rows.append([metric_label(k), *vals, delta(d_rnd, scale), wlt(d_rnd), delta(d_v32, scale)])
    jr = data['joint_task_vs_random']
    jv = data['joint_task_vs_v32']
    rows.append([
        f"Jointly successful task time (s), n={jr['n']} (Rnd) / {jv['n']} (v3.2)",
        fmt(jr['left']), fmt(jr['right']), fmt(jv['right']),
        delta(jr['difference']), wlt(jr['difference']), delta(jv['difference']),
    ])
    for cause in data['paired_failures_vs_random']:
        d_rnd = data['paired_failures_vs_random'][cause]
        d_v32 = data['paired_failures_vs_v32'][cause]
        rows.append([
            f'Failure · {cause}',
            f"{s33['failures'].get(cause, 0)}/{n}",
            f"{srnd['failures'].get(cause, 0)}/{n}",
            f"{s32['failures'].get(cause, 0)}/{n}",
            delta(d_rnd, 100), wlt(d_rnd), delta(d_v32, 100),
        ])
    lines.append(table([
        'Metric', 'VOI-TAMP v3.3', 'Random-NBV', 'ActiveGrasp v3.2',
        'Δ vs Random [95% CI]', 'W / L / T vs Random', 'Δ vs v3.2 [95% CI]'
    ], rows))
    lines.append('![Physical pickups and strict outcomes](comparison_multi400_v3_3.png)')
    return '\n\n'.join(lines) + '\n'


def render_plot(data, out):
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(11.8, 4.4), constrained_layout=True)
    labels = ['Geometry', 'Region', 'Coupled', 'Focused', 'Random-NBV', 'VOI v3.2', 'VOI-TAMP v3.3']
    colors = ['#8799a7']*4 + ['#cb7842', '#5b8f8b', '#0f6a5f']
    for i, (s, color) in enumerate(zip(data['master'].values(), colors)):
        lo, hi = [100*x for x in s['wilson95']]
        ax.hlines(i, lo, hi, color=color, lw=3)
        ax.plot(100*s['rate'], i, 'o', color=color, ms=8, clip_on=False)
    ax.set(yticks=range(7), yticklabels=labels, xlim=(65, 90), xlabel='Pickup rate (%) · Wilson 95% CI',
           title='Physical pickup (400 scenes)')
    ax.invert_yaxis()
    ax.grid(axis='x', alpha=0.25)

    x = np.arange(3)
    bars = [
        (V33, -0.25, '#0f6a5f', 'VOI-TAMP v3.3'),
        (VOI, 0.0, '#5b8f8b', 'VOI v3.2'),
        (RANDOM, 0.25, '#cb7842', 'Random-NBV'),
    ]
    for arm, offset, color, name in bars:
        rates = [100*data['strict'][arm][k] for k in ('physical', 'task_success', 'clean_task_success')]
        rects = bx.bar(x + offset, rates, width=0.24, color=color, label=name)
        for rect, val in zip(rects, rates):
            bx.text(rect.get_x() + rect.get_width()/2, val + 1.2, f'{val:.1f}%',
                    ha='center', va='bottom', fontsize=8)
    bx.set(xticks=x, xticklabels=['Physical pickup', 'Strict part task', 'Clean task (0 contact)'],
           ylim=(0, 96), ylabel='All 400 attempts (%)', title='Strict physical contact audit')
    bx.legend(loc='upper right', frameon=False)
    bx.grid(axis='y', alpha=0.25)
    fig.suptitle('multi400 · 400 of 400 matched multi-obstacle scenes')
    fig.savefig(out / 'comparison_multi400_v3_3.png', dpi=180)
    plt.close(fig)


def main():
    data = build_summary()
    md = render_markdown(data)
    render_plot(data, V33_OUT)
    save(V33_OUT / 'summary.json', data)
    (V33_OUT / 'full_report.md').write_text(md)
    print(f'Wrote {V33_OUT}/full_report.md and summary.json')


if __name__ == '__main__':
    main()
