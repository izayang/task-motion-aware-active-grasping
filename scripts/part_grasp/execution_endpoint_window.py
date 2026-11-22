"""Register and audit one-view recovery with or without a stationary observation window."""
import argparse
import json
from collections import Counter
from pathlib import Path

import numpy as np

from execution_time_budget import (ROBOT_URDF, aggregate_metrics, audited_rows, load, measure_reset_spread,
                                  quantiles, register_a_comparison, scene_bootstrap, write_json)
from execution_validation_revisit import SOURCES, recovery_details
from diagnose_paired_execution import robot_contact

MODES = ('arrival','dwell')
VARIANTS = {m:dict(motion_check_budget_s=1.5,one_validation_revisit=True,
                   revisit_endpoint_window=m=='dwell') for m in MODES}


def check_revisit(run, record, row):
    visit = recovery_details(run,record,row)
    if visit is None:
        return None
    log = record['feedback_trace'][0]
    pool = log.get('recheck_pool',[])
    fresh = {c['track_id'] for c in pool if c['origin']=='new_pose'}
    checks = record['validation_trace'][1]['candidates'] if visit['revalidated'] else []
    novel = [c for c in checks if c['track_id'] in fresh]
    stamps = log.get('endpoint_stamps_ns',[])
    dwell = record['revisit_endpoint_window']
    assert len(stamps)==log.get('endpoint_frames',0)
    if dwell and visit['revalidated']:
        assert len(stamps)==record['stability_window']
        assert np.all(np.diff([log['arrival_stamp_ns'],*stamps])>0)
        assert record['validation_trace'][1]['frame']==log['frame']+log['arrival_frames']+len(stamps)
    else:
        assert dwell or not stamps
    # The stationary segment has its own observation phase after the recovery motion.
    dwell_contacts=set()
    if stamps:
        t0=next(e['epoch_s'] for e in record['phase_events'] if
                e['epoch_s']>=log['triggered_epoch_s'] and e['phase']=='observation')
        with (run/f'physics_trial_{record["global_trial"]:02d}.jsonl').open() as stream:
            for line in stream:
                f=json.loads(line)
                if f['epoch_s']>=t0 and f['phase']=='observation':
                    for body,_,_ in robot_contact(f,require_legal_phase=True):
                        dwell_contacts.add('table' if body==f['support_uid'] else 'target' if body==f['target_uid'] else 'occluder')
    change_fractions=[]
    final_view=None
    if stamps:
        with np.load(run/f'observations_{record["global_trial"]:02d}.npz') as saved:
            start=log['frame']+log['arrival_frames']
            from active_grasp.validation_revisit import view_separation
            poses=saved['poses']
            center=(np.array(record['audit']['bbox_min'])+record['audit']['bbox_max'])/2
            final_view=view_separation(poses[start+len(stamps)-1,:3,3],poses[:log['frame'],:3,3],center)
            depths=saved['depths'][start:start+len(stamps)]
            assert len(depths)==len(stamps)
            change_fractions=[float(np.mean(a!=b)) for a,b in zip(depths,depths[1:])]
    representatives=[]
    if fresh:
        from active_grasp.efficient_feedback import materially_new_pose
        from active_grasp.graspgen_geometry import to_vgn_pose
        trace=load(run/f'backend_trace_{record["global_trial"]:02d}.json')
        final=next(t for t in trace if t['frame']==record['validation_trace'][1]['frame'])
        poses={t['id']:to_vgn_pose(np.array(t['pose'])) for t in final['tracks'] if t['id'] in fresh}
        for item in pool:
            track=item['track_id']
            if track in fresh and materially_new_pose(poses[track],[poses[i] for i in representatives]):
                representatives.append(track)
    ready=[c['track_id'] for c in novel if c['result']=='ready']
    selected=visit['selected_origin']=='new_pose'
    if selected:
        assert log['selected_track_id'] in ready
    visit.update(endpoint_frames=len(stamps),endpoint_wall_s=log.get('endpoint_wall_s'),
                 endpoint_max_drift_m=log.get('endpoint_max_drift_m'),dwell_contacts=sorted(dwell_contacts),
                 final_stationary_view=final_view,consecutive_depth_change_fractions=change_fractions,eligible_novel_ids=sorted(fresh),novel_checks=[dict(track_id=c['track_id'],result=c['result'],
                    stage=c.get('planning_failure',{}).get('stage')) for c in novel],ready_novel_ids=ready,
                 novel_representative_ids=representatives,novel_selected=selected,novel_clean=selected and row['clean_part_success'])
    return visit


def analyze(out):
    from active_grasp.expanded_map import RobotSelfMask
    group=load(out/'experiment_group.json')
    robot=RobotSelfMask(ROBOT_URDF)
    by_case={c:{} for c in group['case_ids']}
    rows,records,visits=[],[],[]
    expected={m+'_'+mode for m in ('G1','T1') for mode in MODES}
    for shard in group['shards']:
        run=out/shard
        for record,row in audited_rows(run,robot):
            mode=row['method'].split('_')[-1]
            if not all(record[k]==v for k,v in VARIANTS[mode].items()) or record['arm_configurations']:
                raise ValueError('Trial configuration changed')
            visit=check_revisit(run,record,row)
            if visit:
                visits.append(visit)
            rows.append(row)
            records.append(record)
            case=by_case[row['case']]
            assert row['method'] not in case
            case[row['method']]=row
    assert len(rows)==80 and all(set(r)==expected for r in by_case.values())
    summaries={}
    for mode in MODES:
        subset=[v for v in visits if v['method'].endswith('_'+mode)]
        novel=[c for v in subset for c in v['novel_checks']]
        summaries[mode]=dict(triggered=len(subset), rechecked=sum(v['revalidated'] for v in subset),
            stationary_final_distinct=sum(bool(v['final_stationary_view'] and v['final_stationary_view']['distinct']) for v in subset),
            stationary_12=sum(v['endpoint_frames']==12 for v in subset),
            novel_eligible=sum(len(v['eligible_novel_ids']) for v in subset),
            novel_after_within_round_dedup=sum(len(v['novel_representative_ids']) for v in subset),
            rounds_with_novel=sum(bool(v['eligible_novel_ids']) for v in subset),
            novel_dispatched=len(novel), novel_ready=sum(len(v['ready_novel_ids']) for v in subset),
            novel_selected=sum(v['novel_selected'] for v in subset),novel_clean=sum(v['novel_clean'] for v in subset),
            novel_results=dict(Counter(c['result'] for c in novel)),
            new_tracks=sum(v['new_tracks_generated'] or 0 for v in subset),
            recovery_clean=sum(v['clean'] for v in subset),
            clean_origins=dict(Counter(v['selected_origin'] for v in subset if v['clean'])),
            outcome_after_trigger=dict(Counter(v['second_stop'] or v['outcome'] for v in subset)),
            revisit_to_check_s=quantiles([v['trigger_to_second_validation_s'] for v in subset if v['revalidated']]),
            consecutive_depth_change_fraction=quantiles([x for v in subset for x in v['consecutive_depth_change_fractions']]),
            endpoint_wall_s=quantiles([v['endpoint_wall_s'] for v in subset if v['endpoint_frames']]),
            max_drift_m=max((v['endpoint_max_drift_m'] for v in subset if v['endpoint_frames']),default=None),
            view_contacts=sum(bool(v['view_contacts'] or v['dwell_contacts']) for v in subset))
    visit_by_pair={mode:{(v['case'],v['method'].split('_')[0]):v for v in visits if v['method'].endswith('_'+mode)} for mode in MODES}
    common=visit_by_pair['arrival'].keys() & visit_by_pair['dwell'].keys()
    matched=dict(n=len(common),eligible={mode:sum(len(visit_by_pair[mode][k]['eligible_novel_ids']) for k in common) for mode in MODES},
                 novel_clean={mode:sum(visit_by_pair[mode][k]['novel_clean'] for k in common) for mode in MODES})
    write_json(out/'summary.json',dict(completed=len(rows),initialization=measure_reset_spread(records,expected_arms=4),
        aggregate={m:aggregate_metrics([r for r in rows if r['method'].endswith('_'+m)]) for m in MODES},
        recovery=summaries,both_triggered=matched,paired={m:scene_bootstrap(*MODES,by_case,m) for m in
            ('entered_execution','clean_part_success','part_success','execution_contact','any_table_contact')}))
    write_json(out/'trials.json',rows)
    write_json(out/'revisits.json',visits)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action',choices=['register','analyze'])
    parser.add_argument('out',type=Path)
    args=parser.parse_args()
    if args.action=='register':
        register_a_comparison(Path('outputs/execution_collision_ab_20261122'),args.out,VARIANTS,
                              'endpoint_window',[*SOURCES,'src/active_grasp/planned_camera.py'])
    else:
        analyze(args.out)
