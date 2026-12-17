"""Offline audit of predicted corridor coverage against actual recorded depth.

Future observations are read only after execution, for evaluation. They are
never imported by the online controller or used to choose a camera action.
"""
import argparse
import json
from pathlib import Path
import sys
import numpy as np
import active_grasp
ROOT=Path(__file__).resolve().parents[3]
active_grasp.__path__.append(str(ROOT/'active_grasp_project/src/active_grasp'))
from active_grasp.corridor_observation import seen_free


def main():
    parser=argparse.ArgumentParser();parser.add_argument('run',type=Path)
    out=parser.parse_args().run.resolve()
    rows=json.loads((out/'analysis/records.json').read_text())
    records=[]
    for row in rows:
        with np.load(out/f"observations_{row['global_trial']:02d}.npz") as data:
            poses=data['poses'];depths=data['depths']
            intr=dict(zip(('fx','fy','cx','cy','width','height'),data['intrinsic']))
            for i, decision in enumerate(row['path_decisions']):
                first=decision['frame'];chosen=decision['chosen']
                if chosen is None:continue
                events=[v for v in row['validation_trace'] if v['frame']<=first]
                if not events or events[-1]['result']!='observe_unknown_corridor':continue
                points=np.asarray(events[-1]['unknown_points'])
                if len(points)>192:points=points[np.linspace(0,len(points)-1,192).astype(int)]
                if not len(points):continue
                last=row['path_decisions'][i+1]['frame'] if i+1<len(row['path_decisions']) else len(poses)
                before=seen_free(points,poses[:first],depths[:first],intr,far_clip=1.)
                after=seen_free(points,poses[:last],depths[:last],intr,far_clip=1.)
                log=decision['path_information']
                predicted=(log['corridor_union_gains'][chosen] if log['mode']=='path'
                           else decision['corridor_gains'][chosen])
                records.append(dict(trial=row['global_trial'],method=row['method'],scene=row['scene_id'],task=row['task'],
                    decision=i,frames=[first,last],sampled_corridor_points=len(points),
                    already_free_before_path=int(before.sum()),predicted_visible_points=predicted,
                    newly_confirmed_free=int((after & ~before).sum()),still_unresolved=int((~after).sum()),
                    changed_choice=log.get('choice_changed',False),final_strict_success=row['strict_clean']))
    dest=out/'analysis'
    (dest/'information_evidence.json').write_text(json.dumps(records,ensure_ascii=False,indent=2)+'\n')
    lines=['# Does path scoring expose the approach corridor?','',
        'This offline check recomputes corridor evidence from recorded depth frames. No simulation rerun or future information entered the policy.',
        'Predicted visible points and new free-space observations measure different quantities. Their ratio is not an accuracy score. A path may end early.',
        'Each path tracks up to 192 corridor points retained from the latest failed verification using the online sampling rule.',
        'Previously confirmed points indicate stale feedback before revalidation. Both arms use this behavior.','',
        '| Trial | Method | Decision | Frame interval | Samples | Previously confirmed | Predicted visible | Newly confirmed | Unresolved | Choice changed |',
        '|---:|---|---:|---|---:|---:|---:|---:|---:|---|']
    for r in records:
        lines.append(f"| {r['trial']} | {r['method']} | {r['decision']} | {r['frames']} | {r['sampled_corridor_points']} | {r['already_free_before_path']} | {r['predicted_visible_points']:.0f} | {r['newly_confirmed_free']} | {r['still_unresolved']} | {r['changed_choice']} |")
    (dest/'information_evidence.md').write_text('\n'.join(lines)+'\n')
    print(json.dumps(dict(corridor_decisions=len(records),
        by_method={m:dict(n=sum(r['method']==m for r in records),
            new_free=sum(r['newly_confirmed_free'] for r in records if r['method']==m),
            already_free=sum(r['already_free_before_path'] for r in records if r['method']==m))
            for m in ('endpoint_motion','path_motion')}),indent=2))


if __name__=='__main__':main()
