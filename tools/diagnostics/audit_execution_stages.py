"""Describe physical failure evidence by exact logged action stage, offline."""
import argparse
from collections import Counter
import json
from pathlib import Path
from audit_target_motion import distance, angle_deg


def summarize(frames, target_index):
    if not frames:
        return dict(frames=0)
    reference=frames[0]['objects'][target_index]
    contacts=Counter();bilateral=0;first_bilateral=None
    for f in frames:
        robot,target,support=(f[k] for k in ('robot_uid','target_uid','support_uid'))
        frame_contacts=set();fingers=set()
        for c in f['contacts']:
            a,b=c['body_a'],c['body_b']
            if robot in (a,b):
                other,link=(b,c['link_a']) if a==robot else (a,c['link_b'])
                kind='target' if other==target else 'table' if other==support else 'occluder'
                if other==robot:continue
                frame_contacts.add(f'{kind}/link{link}')
                if other==target and link in (9,10):fingers.add(link)
        if len(fingers)==2:
            bilateral+=1
            if first_bilateral is None:first_bilateral=f['epoch_s']
        contacts.update(frame_contacts)
    final=frames[-1]['objects'][target_index]
    return dict(frames=len(frames),duration_sim_s=len(frames)/60.,
        maximum_translation_m=max(distance(f['objects'][target_index][0],reference[0]) for f in frames),
        maximum_rotation_deg=max(angle_deg(f['objects'][target_index][1],reference[1]) for f in frames),
        final_translation_m=distance(final[0],reference[0]),
        final_height_change_m=final[0][2]-reference[0][2],
        width_start_m=sum(frames[0]['joints'][9:11]),
        width_final_m=sum(frames[-1]['joints'][9:11]),
        bilateral_frames=bilateral,first_bilateral_epoch_s=first_bilateral,
        contact_frames_by_body_link=dict(contacts))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('batch',type=Path);args=parser.parse_args();b=args.batch
    rows=json.loads((b/'trial_records.json').read_text())
    meta={m['trial']+1:m for m in json.loads((b/'state_recordings.json').read_text())}
    results=[]
    for r in rows:
        n=r['global_trial'];events=r.get('executor',{}).get('execution_events',[])
        with (b/meta[n]['physics_file']).open() as h:frames=[json.loads(l) for l in h]
        stage={}
        times={e['stage']:e['epoch_s'] for e in events}
        ordered=sorted(times.values())
        for name in ('pregrasp','approach','closure','retreat'):
            start=times.get(name+'_start')
            if start is None:continue
            end=times.get(name+'_end',next((t for t in ordered if t>start),float('inf')))
            stage[name]=summarize([f for f in frames if start<=f['epoch_s']<=end],r['target_index'])
        results.append(dict(global_trial=n,ablation_arm=r.get('ablation_arm'),
            scene_id=r['scene_id'],part_task=r['part_task'],physical_success=r['physical_success'],
            official_result=r['official']['result'],stages=stage,
            hand_position_error_m=r.get('executor',{}).get('hand_position_error_m'),
            scope='Contact frames and movement describe evidence; contact alone is not task failure.'))
    out=b/'analysis';out.mkdir(exist_ok=True)
    (out/'execution_stage_audit.json').write_text(json.dumps(results,ensure_ascii=False,indent=2)+'\n')
    for r in results:
        if not r['physical_success']:print(json.dumps(r,ensure_ascii=False),flush=True)


if __name__=='__main__':main()
