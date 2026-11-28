"""Check registration, physical verdicts, permutation replay and observation budgets."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
RAW = ROOT/'outputs/random_nbv_20261128'
PREVIOUS = ROOT/'outputs/view_comparison_20261127/formal'


def read(path):
    return json.loads(path.read_text())


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def save(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, allow_nan=False, indent=2)+'\n')


def check_decision(row, d):
    paths, poses = d['paths'], d['poses']
    order_info = d['view_objective']
    index = d['chosen']
    assert len(paths)==len(poses)<=32
    checked = [i for i,p in enumerate(paths) if p.get('checked',True)]
    clear = order_info['camera_safety_checks']
    assert len(clear)<=4
    if row['ablation_arm']=='random_nbv':
        seed = [20261128,row['case_id'],row['backend_seed'],d['decision']]
        order = np.random.Generator(np.random.PCG64(seed)).permutation(len(paths)).tolist()
        assert order_info['seed']==seed and order_info['order']==order
        prefix = order[:len(checked)]
        assert sorted(prefix)==checked
        assert [c['view'] for c in clear]==[i for i in prefix if 'camera_safety' in paths[i]]
        if index is not None:
            assert index==prefix[-1] and all(c['blocked'] for c in clear[:-1])
    else:
        assert len(checked)==len(paths)
        assert order_info['config']['weight']==.25
    if 'execution' in d:
        assert index is not None and not paths[index]['camera_safety']['blocked']
    return dict(pool=len(paths), endpoint_ik_probes=32, path_ik_probes=len(checked),
                moveit_calls=sum(bool(paths[i]['ik_solved']) for i in checked),
                clearance_checks=len(clear), dispatched=int('execution' in d))


def below_table(run, audit, height):
    affected=set()
    with (run/audit['physics_file']).open() as stream:
        for line in stream:
            f=json.loads(line)
            if f['phase'] in ('initialization','finished'):
                continue
            affected.update(i for i,(xyz,quat) in enumerate(f['objects'][1:],1) if xyz[2]<height-.10)
    return sorted(affected)


def scene_geometry(row):
    scene = yaml.safe_load(Path(row['config']).read_text())
    for obj in scene['objects']:
        obj['object_id']=Path(obj['object_id']).name
    return scene


def verify(stage):
    reg=read(HERE/'registration.json')
    run=RAW/stage
    assert sha(run/'protocol.json')==reg['stages'][stage]['protocol_sha256']
    assert sha(run/'experiment_plan.json')==reg['stages'][stage]['plan_sha256']
    assert sha(run/'evaluation_protocol.json')==reg['scorer_sha256']
    assert sha(ROOT/'baseline/view_comparison/final_trials.json')==reg['reference_results_sha256']
    segment_specs=[(run,'strict_results.json',None)]
    if stage=='2' and (HERE/'recovery.json').exists():
        recovery=read(HERE/'recovery.json')
        suffix=RAW/'2_resume'
        assert sha(run/'trial_records.json')==recovery['prefix_sha256']
        assert sha(suffix/'protocol.json')==recovery['resume_protocol_sha256']
        assert sha(suffix/'experiment_plan.json')==recovery['resume_plan_sha256']
        segment_specs=[(run,'prefix_strict_results.json',recovery['kept_count']),
                       (suffix,'strict_results.json',None)]
    segments=[]
    for directory,audit_file,limit in segment_specs:
        plan=read(directory/'experiment_plan.json')
        params=read(directory/'effective_parameters.json')
        assert not params['bt_sim']['gui'] and plan['seed']==270295
        assert params['nbv_grasp']['max_views']==80 and sha(directory/'evaluation_protocol.json')==reg['scorer_sha256']
        chunk=read(directory/'trial_records.json')
        verified=read(directory/audit_file)
        assert len(chunk)==len(plan['trials'][:limit])==len(verified['rows'])==verified['reset_count']
        segments.extend((directory,r,a) for r,a in zip(chunk,verified['rows']))
    records=[r for directory,r,a in segments]
    assert [[r['case_id'],r['run_seed'],r['ablation_arm']] for r in records]==reg['stages'][stage]['schedule']
    if stage!='dev':
        ref={r['case_id']:r for r in read(PREVIOUS/stage/'experiment_plan.json')['trials'] if r['ablation_arm']=='focused'}
        assert len(records)==60 and Counter(r['ablation_arm'] for r in records[::2])=={'random_nbv':15,'focused':15}
        for left,right in zip(records[::2],records[1::2]):
            assert (left['case_id'],left['run_seed'])==(right['case_id'],right['run_seed'])
            assert left['ablation_arm']!=right['ablation_arm']
            base=ref[left['case_id']]
            assert scene_geometry(left)==scene_geometry(right)==scene_geometry(base)
            for r in (left,right):
                assert all(r[k]==base[k] for k in base if k not in ('config','global_trial','observation_protocol','ablation_arm'))
    rows=[]
    for logical_trial,(run,r,a) in enumerate(segments,1):
        assert r['global_trial']==a['trial'] and r['ablation_arm']==a['arm']
        ds=r['path_decisions']
        assert [d['decision'] for d in ds]==list(range(len(ds))) and len(ds)<=8
        assert len(r['observation_trace'])==a['view_frames']<=80
        with np.load(run/f"observations_{a['trial']:02d}.npz") as frames:
            epochs=frames['epochs']
            assert len(epochs)==a['view_frames'] and np.all(np.diff(epochs)>0)
        assert r['stability_window']==12 and not r['check_final_approach']
        assert a['milestones']['backend_quality_threshold']==.8
        steps=[check_decision(r,d) for d in ds]
        dispatched=sum(d['dispatched'] for d in steps)
        if stage=='dev':
            assert dispatched and a['view_frames']>=2
        rows.append(dict(stage=stage,run_segment=run.name,logical_trial=logical_trial,case_id=r['case_id'],seed=r['run_seed'],arm=r['ablation_arm'],
                         band=r['band'],direction=r['task'],object_id=r['object_id'],part=r['part_task'],
                         steps=steps,decisions=len(ds),requests=dispatched,
                         drop_proxy=below_table(run,a,r['known_table_prior']['height_m']),
                         peak_N=max(a['peak_normal_force_N'].values(),default=0.),
                         max_screen_mm=1000*max(a['max_screen_translation_m'],default=0.),
                         **{k:a[k] for k in ('trial','physical','task_success','clean_task_success','part_success',
                            'observation_m','view_frames','task_s','result','stop_reason','peak_normal_force_N',
                            'contact_seconds','physics_file','physics_sha256','phase_contact_frames','initial_q','initial_objects')}))
    save(HERE/(stage+'_trials.json'),rows)
    print(f'{stage}: verified {len(rows)} resets, physical verdicts and candidate orders', flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('stage',choices=['dev','1','2'])
    verify(parser.parse_args().stage)
