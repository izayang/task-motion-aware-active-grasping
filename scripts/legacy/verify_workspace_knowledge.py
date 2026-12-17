"""Recompute every evidence decision from saved inputs, not hidden geometry."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import numpy as np
import active_grasp

ROOT=Path(__file__).resolve().parents[3]
active_grasp.__path__.append(str(ROOT/'active_grasp_project/src/active_grasp'))
from active_grasp.workspace_knowledge import FreeSpacePrior
from active_grasp.corridor_observation import seen_free


def main():
    p=argparse.ArgumentParser();p.add_argument('run',type=Path);a=p.parse_args();run=a.run.resolve()
    plan=json.loads((run/'experiment_plan.json').read_text());protocol=json.loads((run/'protocol.json').read_text())
    rows=json.loads((run/'trial_records.json').read_text());meta=json.loads((run/'state_recordings.json').read_text())
    assert len(rows)==len(meta)==plan['planned_trials']==protocol['runs']
    assert not list(run.glob('infrastructure_failure*'))
    assert hashlib.sha256((run/'experiment_plan.json').read_bytes()).hexdigest()==protocol['plan_sha256']
    mismatches=[f for f,h in protocol['source_sha256'].items() if hashlib.sha256((ROOT/f).read_bytes()).hexdigest()!=h]
    assert not mismatches,mismatches
    common=json.loads((run/'effective_parameters.json').read_text())
    previous=json.loads((ROOT/'outputs/motion_cost_20261117/paired_time_v1/effective_parameters.json').read_text())
    assert common==previous,'Shared ROS/network/controller parameters changed'
    prior=FreeSpacePrior(**plan['workspace_prior']);total_queries=0;enabled_queries=0;ready_checks=0;changed=[]
    for r in rows:
        assert r['vgn_calls']==len(r['observation_trace'])==len(r['pool_trace'])
        es={x['corridor']['knowledge_query']:x['corridor'] for v in r['validation_trace']
            for c in v['candidates'] for x in c['attempts'] if 'corridor'in x}
        with np.load(run/f"observations_{r['global_trial']:02d}.npz") as d, np.load(run/f"knowledge_queries_{r['global_trial']:02d}.npz") as q:
            assert len(d['poses'])==r['vgn_calls'];assert len(q['frames'])==len(es)
            intr=dict(zip(('fx','fy','cx','cy','width','height'),d['intrinsic']))
            for idx,f in enumerate(q['frames']):
                sl=slice(q['offsets'][idx],q['offsets'][idx+1]);points=q['points'][sl];e=es[idx]
                observed=seen_free(points,d['poses'][:f],d['depths'][:f],intr,far_clip=1.)
                expected_prior=prior.contains(points) & (not e['prior_contradicted'])
                used=observed|(expected_prior & r['use_known_free_prior'])
                np.testing.assert_array_equal(observed,q['observed'][sl])
                np.testing.assert_array_equal(expected_prior,q['prior'][sl])
                np.testing.assert_array_equal(used,q['accepted'][sl])
                assert e['frame']==f and e['samples']==len(points)
                assert e['free_samples']==int(used.sum())
                assert np.isclose(e['free_fraction'],used.mean() if len(points) else 0.)
                assert np.isclose(e['observed_free_fraction'],observed.mean() if len(points) else 0.)
                enabled=observed.mean()<.9<=used.mean() if len(points) else False
                enabled_queries+=int(enabled);total_queries+=1
                if enabled:changed.append(dict(trial=r['global_trial'],query=idx,frame=int(f),depth_fraction=float(observed.mean()),used_fraction=float(used.mean())))
        for v in r['validation_trace']:
            if v['result']=='ready':
                candidate=v['candidates'][v['selected_rank']]
                ready=[x for x in candidate['attempts'] if x['reason']=='ready'];assert len(ready)==1
                x=ready[0];assert x['approach_fraction']>=.999 and x['retreat_fraction']>=.999
                assert x['corridor']['free_fraction']>=.9;ready_checks+=1
        for d in r['path_decisions']:
            if d['chosen'] is not None:assert d['paths'][d['chosen']]['feasible']
    groups={}
    for r in rows:groups.setdefault((r['scene_id'],r['task'],r['repeat']),{})[r['method']]=r
    differences=[]
    for key,group in groups.items():
        assert set(group)=={'depth_task','prior_geometry','prior_task'}
        for left,right,allowed in [('depth_task','prior_task',{'use_known_free_prior'}),
                                   ('prior_geometry','prior_task',{'score_method'})]:
            x,y=group[left],group[right]
            allowed|={'global_trial','method','method_label'}
            cfg=[plan['trials'][r['global_trial']-1] for r in (x,y)]
            assert {k:v for k,v in cfg[0].items() if k not in allowed}=={k:v for k,v in cfg[1].items() if k not in allowed}
            poses=[np.array([o['pose'][0] for o in r['audit']['initial_objects']]) for r in (x,y)]
            differences.append(float(np.max(abs(poses[0]-poses[1]))))
    result=dict(trials=len(rows),condition_blocks=len(groups),all_shared_settings_match=True,
        shared_ros_settings_match_accepted_baseline=True,source_model_asset_hashes_verified=len(protocol['source_sha256']),
        evidence_queries_verified=total_queries,queries_crossing_threshold_due_to_prior=enabled_queries,
        complete_grasp_preflights_verified=ready_checks,online_vgn_per_frame=True,
        max_initial_object_position_difference_m=max(differences),prior_enabled_decisions=changed,
        note='Different ROS/OMPL timing is not removed by matching scene settings; this is one repeat per condition.')
    (run/'analysis/protocol_verification.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({k:v for k,v in result.items() if k!='prior_enabled_decisions'},indent=2))


if __name__=='__main__':main()
