"""Analyze a paired one-view recovery experiment using the frozen physical-contact audit."""
import argparse
import json
from collections import Counter
from pathlib import Path

from diagnose_paired_execution import robot_contact
from execution_collision_ab import aggregate_metrics, audited_rows, measure_reset_spread, scene_bootstrap
from execution_time_budget import ROBOT_URDF, load, quantiles, register_a_comparison, write_json

VARIANTS = {mode: dict(motion_check_budget_s=1.5,one_validation_revisit=mode=='on') for mode in ('off','on')}
SOURCES = ['src/active_grasp/validation_revisit.py','src/active_grasp/feedback_controller.py',
           'src/active_grasp/candidate_screening.py','scripts/part_grasp/run_trials.py']


def recovery_details(run, record, item):
    events = record['validation_trace']
    recovery = [v for v in record['feedback_trace'] if v['action']=='one_distinct_view']
    enabled = record['one_validation_revisit']
    if len(recovery)>int(enabled) or len(events)>1+len(recovery):
        raise ValueError('Recovery count exceeds assignment')
    if not recovery:
        return None
    log = recovery[0]
    paths = [p for p in record['path_decisions'] if p['frame']>=log['frame']]
    if len(paths)>1:
        raise ValueError('Multiple recovery camera paths')
    phases = [p for p in record['phase_events'] if p['epoch_s']>=log['triggered_epoch_s']]
    move = next((p['epoch_s'] for p in phases if p['phase']=='observation_motion'),None)
    validation = next((p['epoch_s'] for p in phases if p['phase']=='grasp_validation'),None)
    contacts = set()
    for frame in map(json.loads,(run/f'physics_trial_{record["global_trial"]:02d}.jsonl').read_text().splitlines()):
        if frame['phase']!='observation_motion' or move is None or frame['epoch_s']<move:
            continue
        for body,_,_ in robot_contact(frame,require_legal_phase=True):
            contacts.add('table' if body==frame['support_uid'] else 'target' if body==frame['target_uid'] else 'occluder')
    second = events[1] if len(events)==2 else {}
    attempts = second.get('candidates',[])
    pool = {c['track_id']:c for c in log.get('recheck_pool',[])}
    if second:
        if not (log['measured']['distinct'] and log['new_frames']>0 and second['recovery_validation']):
            raise ValueError('Recheck before distinct observed arrival')
        priorities = [pool[c['track_id']]['dispatch_priority'] for c in attempts]
        if 3 in priorities or priorities!=sorted(priorities):
            raise ValueError('Recovery priority or skip rule violated')
    exec_log=paths[0].get('execution',{}) if paths else {}
    if second and item['entered_execution']:
        selected=attempts[second['selected_rank']]
        assert selected['track_id']==log['selected_track_id']
    return dict(case=item['case'],method=item['method'],trigger=log['first_stop'],
        view_options=log.get('distinct_view_options'),path_started=move is not None,
        path_completed=exec_log.get('success',False),planned=log.get('planned'),measured=log.get('measured'),
        view_contacts=sorted(contacts),camera_motion_s=exec_log.get('wall_s'),
        trigger_to_second_validation_s=validation-log['triggered_epoch_s'] if validation is not None else None,
        stability_window=record['stability_window'],new_frames=log.get('new_frames'),new_tracks_generated=log.get('new_tracks_generated'),
        revalidated=bool(second),pool_origins=dict(Counter(c['origin'] for c in pool.values())),
        dispatched=[pool[c['track_id']] | {'result':c['result']} for c in attempts],
        skipped_unchanged=sum(c['skipped'] for c in pool.values()),outcome=record['stop_reason'],
        second_stop=second.get('stop_trigger'),entered=item['entered_execution'],
        clean=item['clean_part_success'],part_success=item['part_success'],selected_origin=log.get('selected_origin'),
        selected_new_track=log.get('selected_generated_after_view'),selected_previously_rejected=log.get('selected_previously_rejected'),
        new_pose_succeeded=log.get('selected_origin')=='new_pose' if item['clean_part_success'] else None)


def analyze(out):
    from active_grasp.expanded_map import RobotSelfMask
    experiment=load(out/'experiment_group.json')
    robot=RobotSelfMask(ROBOT_URDF)
    rows,records,visits=[],[],[]
    by_case={c:{} for c in experiment['case_ids']}
    for shard in experiment['shards']:
        run=out/shard
        for record,item in audited_rows(run,robot):
            enabled=item['method'].endswith('_on')
            if enabled!=record['one_validation_revisit'] or record['arm_configurations'] or record['motion_check_budget_s']!=1.5:
                raise ValueError('Unexpected trial config')
            visit=recovery_details(run,record,item)
            item.update(triggered=visit is not None,validation_rounds=len(record['validation_trace']),
                        selected_origin=visit['selected_origin'] if visit else None)
            if visit:
                visits.append(visit)
            rows.append(item)
            records.append(record)
            case=by_case[item['case']]
            assert item['method'] not in case
            case[item['method']]=item
    expected={f'{method}_{mode}' for mode in VARIANTS for method in ('G1','T1')}
    assert len(rows)==80 and all(set(c)==expected for c in by_case.values())
    for item in load(Path(experiment['archive'])/'execution_analysis/trials.json'):
        if item['method'].endswith('_legacy'):
            by_case[item['case']][item['method']]=item
    metrics=['clean_part_success','entered_execution','part_success','execution_contact','execution_table_contact','any_table_contact','observation_contact']
    recovered=[v for v in visits if v['clean']]
    checked=[v for v in visits if v['revalidated']]
    def pair(v):
        return by_case[v['case']][v['method'][:2]+'_off']
    summary=dict(completed=len(rows),initialization=measure_reset_spread(records,expected_arms=4),
        aggregate={mode:aggregate_metrics([r for r in rows if r['method'].endswith('_'+mode)]) for mode in VARIANTS},
        contrasts={f'on_vs_{base}':{m:scene_bootstrap(base,'on',by_case,m) for m in fields}
                   for base,fields in [('off',metrics),('legacy',['clean_part_success','entered_execution'])]},
        recovery=dict(triggered=len(visits),camera_path_started=sum(v['path_started'] for v in visits),
            revalidated=len(checked),entered=sum(v['entered'] for v in visits),clean=len(recovered),
            paired_extra_clean_on_recovery=sum(not pair(v)['clean_part_success'] for v in recovered),
            contact_during_recovery=sum(bool(v['view_contacts']) for v in visits),
            actual_distance_m=quantiles([v['measured']['from_start_m'] for v in checked]),
            actual_angle_deg=quantiles([v['measured']['from_start_deg'] for v in checked]),
            reobservation_elapsed_s=quantiles([v['trigger_to_second_validation_s'] for v in checked]),
            new_frames=quantiles([v['new_frames'] for v in checked]),
            below_stability_window=sum(v['new_frames'] < v['stability_window'] for v in checked),
            eligible_new_pose=sum(v['pool_origins'].get('new_pose',0) for v in checked),
            generated_track_dispatches=sum(c['generated_after_view'] for v in checked for c in v['dispatched']),
            generated_tracks=sum(v['new_tracks_generated'] for v in checked),
            skipped_unchanged=sum(v['skipped_unchanged'] for v in checked),
            dispatch_origins=dict(Counter(c['origin'] for v in checked for c in v['dispatched'])),
            selected_origins=dict(Counter(v['selected_origin'] for v in checked if v['entered'])),
            clean_origins=dict(Counter(v['selected_origin'] for v in recovered)),
            stops=dict(Counter(v['second_stop'] or v['outcome'] for v in visits if not v['entered']))))
    write_json(out/'trials.json',rows)
    write_json(out/'recovery.json',visits)
    write_json(out/'summary.json',summary)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action',choices=['register','analyze'])
    parser.add_argument('out',type=Path)
    parser.add_argument('--previous',type=Path,default=Path('outputs/execution_collision_ab_20261122'))
    args=parser.parse_args()
    if args.action=='register':
        register_a_comparison(args.previous,args.out,VARIANTS,'validation_revisit',SOURCES)
    else:
        analyze(args.out)
