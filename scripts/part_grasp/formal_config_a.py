"""Register and audit the frozen five-arm, 100-scene configuration A experiment."""
import argparse
import hashlib
import json
import subprocess
from collections import Counter
from pathlib import Path
from statistics import mean

import numpy as np
from analyze_execution_evaluation import evaluate_execution_row, paired_interval
from analyze_paired_evaluation import FrozenAnnotations, ContactSuccessEvaluator, PAIRS, measure_reset_spread
from diagnose_paired_execution import ROBOT_URDF
from execution_collision_ab import COMMON, load, write_shard
from execution_time_budget import RESOURCE_LAYOUT
from prepare_paired_evaluation import ROOT, ARMS, AUTHOR_FILES, digest, write_json

TAG = 'formal-config-a-100-20261122-r1'
SOURCE = ROOT/'outputs/paired_nbv_full_camera_fix_20261121'
SETTINGS = dict(COMMON, execution_obstacle_margin_m=0., motion_check_budget_s=1.5,
                one_validation_revisit=False, revisit_endpoint_window=False, screen_table_crossing=False,
                record_execution_trajectories=True)
ARMS_CONFIG = {arm: (dict(record_execution_trajectories=True) if arm == 'original' else SETTINGS)
               for arm in ARMS}
BOOLEAN_METRICS = ('part_success','clean_part_success','entered_execution','execution_contact',
                   'execution_table_contact','execution_obstacle_contact','any_table_contact')


def register(out):
    parent = SOURCE/'experiment_plan.json'
    protocol, plan = load(SOURCE/'protocol.json'), load(parent)
    assert digest(parent) == protocol['plan_sha256']
    for name in AUTHOR_FILES:
        assert digest(ROOT/name) == digest(ROOT/'baseline/active_grasp'/name), name
    templates = {(row['case_id'],row['method']):row for row in plan['trials']}
    cases = list(range(1,101))
    assert len(templates) == len(plan['trials']) == 500
    for case in cases:
        rows = [templates[case,arm] for arm in ARMS]
        for key in ('config','backend_seed','known_table_prior','allowed_parts','target_index','scene_initialization'):
            assert all(row[key] == rows[0][key] for row in rows), (case,key)
        for arm, (info,weight) in ARMS.items():
            row = templates[case,arm]
            assert row['information'] == info and row['motion_objective']['weight'] == weight
        varying = {'global_trial','method','ablation_arm','information','motion_objective'}
        fixed = [{k:v for k,v in r.items() if k not in varying} for r in rows[1:]]
        assert all(r == fixed[0] for r in fixed)
    out.mkdir(exist_ok=False)
    names = [f'shard-{i+1}' for i in range(4)]
    extras = ['runtime/efficiency/run_trials.py', 'src/active_grasp/validation_revisit.py',
              'scripts/part_grasp/formal_config_a.py', 'scripts/part_grasp/run_formal_a.sh',
              'scripts/part_grasp/execution_time_budget.py']
    for i, name in enumerate(names):
        write_shard(SOURCE, out/name, protocol, plan, templates, cases[i::4], ARMS_CONFIG, 'formal_config_a', extras)
    commit = subprocess.check_output(['git','rev-parse',TAG+'^{commit}'],text=True).strip()
    model_files = [*sorted((ROOT/'data/graspgen/checkpoints').glob('graspgen_franka_panda*')),
                   ROOT/'third_party/vgn/assets/models/vgn_conv.pth']
    model_hashes = {}
    for file in model_files:
        h = hashlib.sha256()
        with file.open('rb') as f:
            for block in iter(lambda: f.read(1024*1024), b''):
                h.update(block)
        model_hashes[str(file.relative_to(ROOT))] = h.hexdigest()
    write_json(out/'experiment_group.json',dict(git_tag=TAG,git_commit=commit,parent=str(parent),
               parent_sha256=digest(parent),case_ids=cases,planned_trials=500,shards=names,
               shard_protocol_sha256={n:digest(out/n/'protocol.json') for n in names},
               cpu_affinity=dict(zip(names,RESOURCE_LAYOUT)),arms=ARMS_CONFIG,
               view_information_motion_weights=ARMS,model_sha256=model_hashes))


def analyze(out, partial=False):
    from active_grasp.expanded_map import RobotSelfMask
    group = load(out/'experiment_group.json')
    robot = RobotSelfMask(ROBOT_URDF)
    items, resets, by_case = [], [], {}
    for shard in group['shards']:
        run = out/shard
        assert digest(run/'protocol.json') == group['shard_protocol_sha256'][shard]
        protocol = load(run/'protocol.json')
        assert digest(run/'experiment_plan.json') == protocol['plan_sha256']
        assert digest(run/'evaluation_protocol.json') == protocol['evaluation_protocol_sha256']
        plan = load(run/'experiment_plan.json')['trials']
        if partial and not (run/'trial_records.json').exists():
            continue
        rows = load(run/'trial_records.json')
        assert partial or len(rows) == len(plan) == 125
        annotations = FrozenAnnotations(run)
        evaluator = ContactSuccessEvaluator(load(run/'evaluation_protocol.json'), label_loader=annotations.labels)
        recs = {r['trial']+1:r for r in load(run/'state_recordings.json')}
        for row, expected in zip(rows,plan[:len(rows)],strict=True):
            assert all(row[k]==v for k,v in expected.items())
            number=row['global_trial']
            rec=recs[number]
            with (run/rec['physics_file']).open() as stream:
                frames=[json.loads(line) for line in stream]
            assert len(frames) == rec['physics_frames'] and frames
            checks=row['validation_trace']
            for e in checks:
                assert e['budget_s']==1.5 and e['candidate_limit']==4 and len(e['candidates'])<=4
            item,_=evaluate_execution_row(row,run,frames,annotations,evaluator,robot)
            if row['method']=='original' and row['physical_success']:
                assert 'closure_start' in {e['stage'] for e in row['executor']['execution_events']}
            item.update(view_count=row['official']['view_count'], stop_reason=row['stop_reason'],
                        validation_stops=[e.get('stop_trigger') or e['result'] for e in checks],
                        physics_frames=len(frames), shard=shard)
            for label, phases in [('observation',{'observation_motion','observation','view_planning'}),
                                  ('execution',{'grasp_execution'})]:
                item[label+'_joint_path_rad']=sum(
                    float(np.linalg.norm(np.subtract(f['joints'][:7],p['joints'][:7])))
                    for p,f in zip(frames,frames[1:]) if f['phase'] in phases and p['phase'] in phases)
            arms=by_case.setdefault(item['case'],{})
            assert item['method'] not in arms
            arms[item['method']]=item
            items.append(item)
            resets.append({'case_id':row['case_id'],'audit':row['audit']})
    init=measure_reset_spread(resets)
    if partial:
        print(json.dumps(dict(audited=len(items),fully_paired=init['scenes_with_all_five_arms'],initialization=init)))
        return
    assert len(items)==500 and len(by_case)==init['scenes_with_all_five_arms']==100
    metrics={}
    for arm in ARMS:
        data=[item for item in items if item['method']==arm]
        assert len(data)==100
        metrics[arm]=dict(n=len(data),counts={k:sum(d[k] for d in data) for k in BOOLEAN_METRICS},
                          means={k:mean(d[k] for d in data) for k in ('view_count','search_s','task_s',
                          'observation_travel_m','observation_joint_path_rad','execution_joint_path_rad')},
                          pre_execution_stops=dict(Counter(d['pre_execution_stop_trigger'] for d in data
                                                          if not d['entered_execution'])))
    write_json(out/'trials.json',items)
    write_json(out/'summary.json',dict(completed=len(items),initialization=init,methods=metrics,
               paired={f'{a}_to_{b}':{k:paired_interval(a,b,by_case,k) for k in BOOLEAN_METRICS}
                       for a,b in PAIRS}))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('command',choices=('register','analyze','check'))
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    if args.command=='register':
        register(args.output.resolve())
    else:
        analyze(args.output.resolve(),partial=args.command=='check')
