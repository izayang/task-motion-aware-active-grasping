"""Audit the executed ablation, including unsuccessful candidate plans."""
import argparse
import hashlib
import json
import statistics
from collections import Counter
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[2]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('batch', type=Path)
    a = p.parse_args()
    batch = a.batch.resolve()
    protocol = json.loads((batch/'protocol.json').read_text())
    changed = [name for name, digest in protocol['source_sha256'].items()
               if hashlib.sha256((ROOT/name).read_bytes()).hexdigest() != digest]
    assert not changed, changed
    assert hashlib.sha256((batch/'experiment_plan.json').read_bytes()).hexdigest() == protocol['plan_sha256']
    assert hashlib.sha256((batch/'evaluation_protocol.json').read_bytes()).hexdigest() == protocol['evaluation_protocol_sha256']
    records = json.loads((batch/'trial_records.json').read_text())
    plan = json.loads((batch/'experiment_plan.json').read_text())
    assert len(records) == plan['planned_trials']
    rows = []
    for r in records:
        assert r['known_table_prior'] == plan['shared_known_environment']['table']
        assert r['collect_execution_environment']
        frame_trace = json.loads((batch/f"backend_trace_{r['global_trial']:02d}.json").read_text())
        for frame in frame_trace:
            table = frame['support_estimate']
            assert table['source'] == 'supplied_known_table'
            assert table['height_m'] == r['known_table_prior']['height_m']
            assert table['attempts'] == 0
            assert not frame.get('palm_guard_s', 0)
        attempts = [c for event in r['validation_trace'] for c in event.get('candidates', [])]
        for c in attempts:
            executor = c['executor']
            if r['execution_repair'] == 'obstacles':
                scene = executor['observed_execution_map']
                assert not scene['include_support'] and not scene['support']['available']
                assert not scene['checks_target_surface']
                assert not executor['pregrasp_checks_target_surface']
                assert not executor['clears_world_after_pregrasp_plan']
                assert not scene['unknown_space_blocked']
                assert all(n.startswith('execution_obstacle_') for n in scene['mesh_ids'])
                if 'cartesian_world_ids' in executor:
                    assert sorted(scene['mesh_ids']) == executor['cartesian_world_ids']
            else:
                assert executor['grasp_map'] == 'empty_diagnostic'
                assert not executor.get('cartesian_world_ids', [])
        poses = {tuple(np.round(np.asarray(c['pose']).ravel(), 3)) for c in attempts}
        rows.append(dict(trial=r['global_trial'], arm=r['execution_repair'],
            object=r['object_id'], task=r['part_task'], result=r['official']['result'],
            frames=len(frame_trace), mapping_s=frame_trace[-1]['environment_mapping_total_s'],
            attempts=len(attempts), distinct_rounded_poses=len(poses),
            plan_results=dict(Counter(c['result'] for c in attempts)),
            table_source=frame_trace[-1]['support_estimate']['source']))
    result = dict(source_verified_unchanged=True, trials=len(rows),
        table_height_m=plan['shared_known_environment']['table']['height_m'],
        collision_scope='visible occluders only; no table, target, palm or carried-object hard checks',
        rows=rows)
    outcomes=json.loads((batch/'analysis/records.json').read_text())
    result['efficiency']={}
    for arm in ('off','obstacles'):
        group=[r for r in outcomes if r['execution_repair']==arm]
        result['efficiency'][arm]=dict(
            mean_mapping_s=statistics.mean(r['mapping_s'] for r in rows if r['arm']==arm),
            successful_by_seconds={str(t):sum(r['primary_part_success'] and r['total_task_s']<=t
                for r in group) for t in (20,30,45,60)},
            mean_observing_and_planning_s=statistics.mean(r['official']['search_time'] for r in group),
            mean_execution_s_all_trials=statistics.mean(r['official'].get('grasp_time',0) for r in group),
            mean_success_time_s=statistics.mean(r['total_task_s'] for r in group if r['primary_part_success'])
                if any(r['primary_part_success'] for r in group) else None)
    (batch/'analysis/obstacle_map_audit.json').write_text(json.dumps(result, indent=2)+'\n')
    (batch/'run_status.json').write_text(json.dumps(dict(status='complete', trials=len(rows),
        source_verified_unchanged=True, plan_verified=True, evaluation_verified=True), indent=2)+'\n')
    print(json.dumps({k:v for k,v in result.items() if k!='rows'}, indent=2))


if __name__ == '__main__':
    main()
