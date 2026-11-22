"""Pair fixed-A grasp execution with and without unchanged-pose redundant IK."""
import argparse
import csv
from collections import Counter
from pathlib import Path

from execution_collision_ab import aggregate_metrics, audited_rows, measure_reset_spread, scene_bootstrap
from execution_time_budget import ROOT, ROBOT_URDF, load, quantiles, register_a_comparison, write_json

VARIANTS = {level:dict(motion_check_budget_s=3.,arm_configurations=enabled)
            for level,enabled in (('off',False),('on',True))}
ARMS = {f'{m}_{level}' for m in ('G1','T1') for level in VARIANTS}


def ledger(row):
    stats = Counter()
    times, selected, attempts, skips = [], None, [], Counter()
    for event in row['validation_trace']:
        candidates = event['candidates']
        primaries = {c['grasp_rank']:c for c in candidates if 'alternative_configuration' not in c}
        generated = sum(c.get('distinct_ik_configurations',0) for c in primaries.values())
        alt = [c for c in candidates if 'alternative_configuration' in c]
        stats.update(eligible=sum('alternative_ik_trigger' in c for c in primaries.values()),
                     sampled=sum('alternative_ik_wall_s' in c for c in primaries.values()),
                     generated=generated, dispatched=len(alt), generated_not_dispatched=generated-len(alt),
                     ready=sum(c['result']=='ready' for c in alt))
        times.extend(c['alternative_ik_wall_s'] for c in primaries.values() if 'alternative_ik_wall_s' in c)
        skips.update(c['alternative_ik_skipped'] for c in primaries.values() if 'alternative_ik_skipped' in c)
        for c in alt:
            primary = primaries[c['grasp_rank']]
            chosen = c['rank']==event.get('selected_rank')
            outcome = dict(case=row['case_id'],method=row['method'],track_id=c['track_id'],
                rank=c['rank'],result=c['result'],selected=chosen,primary_result=primary['result'],
                primary_error=primary.get('planning_failure',{}).get('moveit_error_code'),
                planning_wall_s=c['planning_wall_s'],generation_wall_s=primary['alternative_ik_wall_s'],
                solution_delta_rad=c['alternative_configuration']['joint_distance'])
            attempts.append(outcome)
            if chosen:
                selected=outcome
    return stats, times, skips, selected, attempts


def analyze(out):
    from active_grasp.expanded_map import RobotSelfMask

    group=load(out/'experiment_group.json')
    robot=RobotSelfMask(ROBOT_URDF)
    by_case={c:{} for c in group['case_ids']}
    rows, records, attempt_rows, selected_trials, times = [], [], [], [], []
    stats, skips = Counter(), Counter()
    for shard in group['shards']:
        for record,row in audited_rows(out/shard,robot):
            case,method=row['case'],row['method']
            if method in by_case[case]:
                raise ValueError(f'Duplicate arm {case}, {method}')
            stats_row,t,skipped,selected,attempts=ledger(record)
            row.update(alternative_plans=stats_row['dispatched'], alternative_selected=selected is not None)
            if selected:
                selected_trials.append(dict(selected, clean_part_success=row['clean_part_success'],
                                            entered_execution=row['entered_execution']))
            stats.update(stats_row)
            skips.update(skipped)
            times.extend(t)
            attempt_rows.extend(attempts)
            rows.append(row)
            records.append(record)
            by_case[case][method]=row
    if any(set(arms)!=ARMS for arms in by_case.values()):
        raise ValueError('Incomplete IK comparison')
    for row in load(Path(group['archive'])/'execution_analysis/trials.json'):
        if row['method'].endswith('_legacy'):
            by_case[row['case']][row['method']]=row
    metrics=('entered_execution','clean_part_success','execution_contact','execution_obstacle_contact',
             'execution_table_contact')
    cohort = group['historical_timeouts']
    write_json(out/'summary.json',dict(
        completed=len(rows),planned=group['planned_trials'],
        initialization=measure_reset_spread(records,expected_arms=4),
        aggregate={level:aggregate_metrics([r for r in rows if r['method'].endswith('_'+level)])
                   for level in VARIANTS},
        historical_timeouts={level:{m:sum(by_case[c][f'{method}_{level}'][m] for c,method in cohort)
                                    for m in ('entered_execution','clean_part_success')} for level in VARIANTS},
        alternative_ik=dict(stats,skipped=dict(skips),selected_trials=selected_trials,
            generation_wall_s=quantiles(times),full_plan_wall_s=quantiles([a['planning_wall_s'] for a in attempt_rows])),
        contrasts={'on_vs_off':{m:scene_bootstrap('off','on',by_case,m) for m in metrics},
                   'on_vs_legacy':{m:scene_bootstrap('legacy','on',by_case,m) for m in metrics[:2]}},
    ))
    write_json(out/'trials.json',rows)
    write_json(out/'alternative_attempts.json',attempt_rows)
    with (out/'trials.csv').open('w',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print(f'Analyzed {len(rows)} trials in {out}',flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    actions=parser.add_subparsers(dest='action',required=True)
    setup=actions.add_parser('register')
    setup.add_argument('previous',type=Path)
    setup.add_argument('out',type=Path)
    report=actions.add_parser('analyze')
    report.add_argument('out',type=Path)
    args=parser.parse_args()
    if args.action=='register':
        files=[str(Path(__file__).resolve().relative_to(ROOT)),'src/active_grasp/arm_configurations.py']
        register_a_comparison(args.previous,args.out,VARIANTS,'alternative_ik',files)
    else:
        analyze(args.out)
