"""Run a fixed-A comparison of two wall-clock grasp planning budgets."""
import argparse
import csv
from collections import Counter
from pathlib import Path

import numpy as np

from execution_collision_ab import (ROOT, SCREEN_CASES, ROBOT_URDF, aggregate_metrics,
    audited_rows, digest, load, measure_reset_spread, scene_bootstrap, write_json, write_shard)

LIMITS = {'short': 1.5, 'long': 3.0}
ARMS = tuple(f'{method}_{level}' for method in ('G1', 'T1') for level in LIMITS)
METRICS = ('entered_execution', 'clean_part_success', 'part_success', 'execution_contact',
           'execution_table_contact', 'execution_obstacle_contact')
RESOURCE_LAYOUT = ('0-3,12', '4-7,13', '8-11,14', '15-19')


def register(previous, out):
    variants = {level:dict(motion_check_budget_s=seconds) for level,seconds in LIMITS.items()}
    register_a_comparison(previous,out,variants,'time_budget')


def register_a_comparison(previous, out, variants, suite, extra_sources=()):
    previous, out = previous.resolve(), out.resolve()
    previous_group = load(previous/'experiment_group.json')
    archive = Path(previous_group['archive'])
    protocol = load(archive/'protocol.json')
    plan = load(archive/'experiment_plan.json')
    if digest(archive/'experiment_plan.json') != protocol['plan_sha256']:
        raise ValueError('Archived plan checksum mismatch')
    if tuple(previous_group['case_ids']) != SCREEN_CASES:
        raise ValueError('Budget comparison requires the same 20 screening scenes')
    templates = {}
    shards = previous_group['shards']
    if len(shards) != len(RESOURCE_LAYOUT):
        raise ValueError('The previous workload must have four parallel shards')
    cases_by_shard = {}
    for name in shards:
        shard = previous/name
        frozen = load(shard/'experiment_plan.json')
        if digest(shard/'experiment_plan.json') != load(shard/'protocol.json')['plan_sha256']:
            raise ValueError(f'A/B registration changed in {shard}')
        cases_by_shard[name] = frozen['case_ids']
        templates.update({(r['case_id'], r['method'][:2]): r for r in frozen['trials']
                          if r['method'].endswith('_A')})
    # Preserve the archive fixture paths for checksum validation, and keep the A assignment otherwise.
    for r in plan['trials']:
        key = (r['case_id'], r['method'][:2])
        if r['execution_collision'] == 'observed':
            templates[key] = dict(templates[key], config=r['config'])
    definitions = {f'{method}_{level}':dict(previous_group['arm_definition'][f'{method}_A'], **changes)
                   for method in ('G1', 'T1') for level, changes in variants.items()}
    out.mkdir()
    for name in shards:
        write_shard(archive, out/name, protocol, plan, templates, cases_by_shard[name], definitions,
                    suite=suite, extra_sources=[str(Path(__file__).resolve().relative_to(ROOT)), *extra_sources])
    cohort = [(r['case'], r['method'][:2]) for r in load(previous/'trials.json')
              if r['method'].endswith('_A') and r['pre_execution_stop_trigger'] == 'time_budget_exceeded']
    write_json(out/'experiment_group.json', dict(
        source_ab=str(previous), archive=str(archive), shards=shards, case_ids=list(SCREEN_CASES),
        planned_trials=4*len(SCREEN_CASES), arm_definition=definitions, historical_timeouts=cohort,
        parallel_shards=len(shards), cpu_affinity=dict(zip(shards, RESOURCE_LAYOUT, strict=True))))


def quantiles(values):
    return dict(zip(('p50','p90','max'), map(float, np.quantile(values,[.5,.9,1.])))) if values else {}


def analyze(out):
    from active_grasp.expanded_map import RobotSelfMask

    group = load(out/'experiment_group.json')
    robot = RobotSelfMask(ROBOT_URDF)
    by_case = {c:{} for c in group['case_ids']}
    rows, records, attempts = [], [], []
    for shard in group['shards']:
        for record, row in audited_rows(out/shard, robot):
            case, arm = row['case'], row['method']
            if arm in by_case[case]:
                raise ValueError(f'Duplicate case/arm {case}, {arm}')
            row['budget_s'] = record['motion_check_budget_s']
            events = record['validation_trace']
            row['attempt_count_total'] = sum(len(e['candidates']) for e in events)
            for event_number, event in enumerate(events):
                for candidate in event['candidates']:
                    attempts.append(dict(case=case, method=arm, shard=shard, event=event_number,
                        rank=candidate['rank'], result=candidate['result'],
                        planning_wall_s=candidate['planning_wall_s'],
                        planning_client_cpu_s=candidate['planning_client_cpu_s']))
            by_case[case][arm] = row
            rows.append(row)
            records.append(record)
    if any(set(arms)!=set(ARMS) for arms in by_case.values()):
        raise ValueError('Incomplete four-way budget pairing')
    for row in load(Path(group['archive'])/'execution_analysis/trials.json'):
        if row['method'].endswith('_legacy'):
            by_case[row['case']][row['method']] = row
    short = {(r['case'],r['method'][:2]) for r in rows if r['method'].endswith('_short')
             and r['pre_execution_stop_trigger']=='time_budget_exceeded'}
    cohorts = {}
    for label, pairs in [('historical_timeouts',group['historical_timeouts']),
                         ('matched_short_timeouts',sorted(short))]:
        outcomes = {level:[by_case[c][f'{m}_{level}'] for c,m in pairs] for level in LIMITS}
        cohorts[label] = dict(n=len(pairs), pairs=pairs, outcomes={
            level:dict(entered=sum(r['entered_execution'] for r in group_rows),
                       clean=sum(r['clean_part_success'] for r in group_rows),
                       used_four=sum(r['attempt_count_total']==4 for r in group_rows),
                       stops=dict(Counter(r['pre_execution_stop_trigger'] for r in group_rows
                                          if not r['entered_execution'])))
            for level,group_rows in outcomes.items()})
    summary = dict(
        completed=len(rows), planned=group['planned_trials'],
        initialization=measure_reset_spread(records,expected_arms=4),
        aggregate={level:aggregate_metrics([r for r in rows if r['budget_s']==budget])
                   for level,budget in LIMITS.items()},
        time_per_attempt={level:{field:quantiles([a[field] for a in attempts if a['method'].endswith('_'+level)])
                                 for field in ('planning_wall_s','planning_client_cpu_s')} for level in LIMITS},
        attempts_per_trial={level:dict(Counter(r['attempt_count_total'] for r in rows if r['budget_s']==budget))
                            for level,budget in LIMITS.items()},
        cohorts=cohorts, contacts_including_observation={
            level:sum(r['any_table_contact'] for r in rows if r['budget_s']==budget) for level,budget in LIMITS.items()},
        contrasts={f'{new}_vs_{base}':{metric:scene_bootstrap(base,new,by_case,metric) for metric in metrics}
                   for base,new,metrics in [('short','long',METRICS),('legacy','short',METRICS[:3]),
                                             ('legacy','long',METRICS[:3])]},
    )
    write_json(out/'summary.json',summary)
    write_json(out/'trials.json',rows)
    for name, data in [('trials', rows),('attempts', attempts)]:
        with (out/f'{name}.csv').open('w',newline='') as stream:
            writer=csv.DictWriter(stream,fieldnames=list(data[0]))
            writer.writeheader()
            writer.writerows(data)
    print(f'Analyzed {len(rows)} paired trials in {out}',flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    sub=parser.add_subparsers(dest='action',required=True)
    setup=sub.add_parser('register')
    setup.add_argument('previous',type=Path)
    setup.add_argument('out',type=Path)
    report=sub.add_parser('analyze')
    report.add_argument('out',type=Path)
    args=parser.parse_args()
    if args.action=='register':
        register(args.previous,args.out)
    else:
        analyze(args.out)
