"""Reconstruct recorded candidate gates and prescreen ranking before motion counterfactuals."""
from collections import Counter
import hashlib
import sys
import json
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src/active_grasp'))
from graspgen_geometry import to_vgn_pose
RUN=ROOT/'outputs/proposal_paired_20261127'
DEST=ROOT/'results/strict_main_20261127'
def read(path):return json.loads(path.read_text())

def qualified(track,threshold,history):
    h=track['history']
    stable=len(h)==12 and min(h)>0 and np.mean(h)>threshold
    return track['compatible'] and track['score']>=threshold and (not history or stable)

def main():
    rows=read(RUN/'trial_records.json')
    result={}
    for row in rows:
        case=row['case_id']
        if row['cohort']!='paired' or row['ablation_arm']!='focused_025' or case not in (191,203,352,366):continue
        trial=row['global_trial']
        log=RUN/f'backend_trace_{trial:02d}.json';events=read(log)
        for e in events:
            for x in e['tracks']:
                h=x['history']
                assert x['stable']==bool(len(h)==12 and min(h)>0 and np.mean(h)>.8 and x['compatible'])
        data=dict(trial=trial,backend_sha256=hashlib.sha256(log.read_bytes()).hexdigest())
        if case in (191,203):
            data['gates']={}
            for th in (.8,.4):
                for hist in (True,False):
                    hits=[(e['frame'],x) for e in events for x in e['tracks'] if qualified(x,th,hist)]
                    data['gates'][f'{th}/history={hist}']=dict(track_count=len({x['id'] for _,x in hits}),
                          qualifying_frames=sorted({f for f,_ in hits}),first_track=hits[0][1] if hits else None)
        else:
            e=row['validation_trace'][0];probe=e['prescreen']
            ranked=sorted((x for x in probe['probes'] if 'score' in x),key=lambda x:-x['score'])
            prefix=[x['track_id'] for x in ranked];assert prefix==probe['ordered_track_ids'][:len(prefix)]
            by_track={x['id']:x for x in events[e['frame']-1]['tracks']}
            for c in e['candidates']:
                assert np.allclose(to_vgn_pose(np.asarray(by_track[c['track_id']]['pose'])),c['pose'])
            data.update(frame=e['frame'],screened_order_verified=prefix,execution_order=[
                [c['track_id'],c['result']] for c in e['candidates']],terminal_reason=e['result'],
                note='Verified frozen scored prefix and attempted poses. This does not reproduce an OMPL plan.')
        result[case]=data
    assert len(result)==4
    (DEST/'frozen_frame_diagnostics.json').write_text(json.dumps(result,indent=2)+'\n')
if __name__=='__main__':main()
