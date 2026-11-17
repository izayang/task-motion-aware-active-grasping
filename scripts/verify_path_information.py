"""Check completed paired-run provenance, shared settings and initial states."""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parents[2]


def main():
    parser=argparse.ArgumentParser();parser.add_argument('run',type=Path)
    out=parser.parse_args().run.resolve()
    protocol=json.loads((out/'protocol.json').read_text())
    plan=json.loads((out/'experiment_plan.json').read_text())
    rows=json.loads((out/'trial_records.json').read_text())
    meta=json.loads((out/'state_recordings.json').read_text())
    assert len(rows)==len(meta)==plan['planned_trials']==protocol['runs']
    assert hashlib.sha256((out/'experiment_plan.json').read_bytes()).hexdigest()==protocol['plan_sha256']
    hashes={name:hashlib.sha256((ROOT/name).read_bytes()).hexdigest()==digest
            for name,digest in protocol['source_sha256'].items()}
    assert all(hashes.values()),[name for name,ok in hashes.items() if not ok]
    assert not list(out.glob('infrastructure_failure*'))
    key=lambda r:(r['scene_id'],r['task'],r['repeat'])
    first={key(r):r for r in rows if r['method']=='endpoint_motion'}
    second={key(r):r for r in rows if r['method']=='path_motion'}
    assert first.keys()==second.keys()
    different={'global_trial','method','method_label','information_mode'}
    comparisons=[]
    for k,a in first.items():
        b=second[k]
        pa,pb=(plan['trials'][r['global_trial']-1] for r in (a,b))
        assert {k:v for k,v in pa.items() if k not in different}=={k:v for k,v in pb.items() if k not in different}
        states=[];initial_observations=[]
        for r in (a,b):
            assert r['vgn_calls']==len(r['observation_trace'])==len(r['pool_trace'])
            item=meta[r['global_trial']-1]
            with (out/item['state_file']).open() as f:states.append(json.loads(next(f)))
            with np.load(out/f"observations_{r['global_trial']:02d}.npz") as d:
                assert len(d['depths'])==r['vgn_calls']
                initial_observations.append((d['depths'][0],d['poses'][0],d['joints'][0]))
        objects=[np.array([o[0] for o in s['objects']]) for s in states]
        quats=[np.array([o[1] for o in s['objects']]) for s in states]
        depths=[o[0] for o in initial_observations]
        comparisons.append(dict(scene=k[0],task=k[1],repeat=k[2],trials=[a['global_trial'],b['global_trial']],
            initial_object_translation_max_m=float(np.max(abs(objects[0]-objects[1]))),
            initial_object_quaternion_component_max=float(np.max(abs(quats[0]-quats[1]))),
            initial_depth_identical=bool(np.array_equal(depths[0],depths[1])),
            initial_depth_mean_abs_m=float(np.mean(abs(depths[0]-depths[1]))),
            initial_camera_position_difference_m=float(np.linalg.norm(initial_observations[0][1][:3,3]-initial_observations[1][1][:3,3])),
            initial_joint_max_rad=float(np.max(abs(initial_observations[0][2]-initial_observations[1][2])))))
    output=dict(completed_trials=len(rows),matched_pairs=len(comparisons),all_shared_settings_match=True,
        checked_source_hashes=len(hashes),all_source_hashes_match=True,online_vgn_per_frame=True,
        maximum_initial_object_translation_difference_m=max(r['initial_object_translation_max_m'] for r in comparisons),
        initial_depth_identical_pairs=sum(r['initial_depth_identical'] for r in comparisons),
        maximum_initial_depth_mean_abs_m=max(r['initial_depth_mean_abs_m'] for r in comparisons),pairs=comparisons,
        note='Same scene settings are controlled. Real-time simulation settling, TRAC-IK/OMPL and frame timing are not bitwise locked.')
    (out/'analysis/protocol_verification.json').write_text(json.dumps(output,indent=2)+'\n')
    print(json.dumps({k:v for k,v in output.items() if k!='pairs'},indent=2))


if __name__=='__main__':main()
