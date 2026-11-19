"""Replay both measured heights on the SAME recorded old candidate pools.

This isolates numerical height changes from different observations and grasp
proposals in closed-loop runs. It does not replay IK, planning or physics.
"""
import argparse
import json
import sys
from pathlib import Path
from types import ModuleType
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
package=ModuleType('active_grasp');package.__path__=[str(ROOT/'src/active_grasp')]
sys.modules['active_grasp']=package
from active_grasp.support_grasp_cost import SupportGraspCost


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('batch',type=Path);p.add_argument('results',type=Path);a=p.parse_args()
    summary=json.loads((a.results/'summary.json').read_text())
    rows={r['global_trial']:r for r in json.loads((a.batch/'analysis/records.json').read_text())}
    model=SupportGraspCost();audit=[]
    for pair in summary['pairs']:
        if pair['old_success']==pair['new_success']:continue
        old,new=pair['old_trial'],pair['new_trial']
        traces=[json.loads((a.batch/f'backend_trace_{t:02d}.json').read_text()) for t in [old,new]]
        heights=[t[-1]['support_estimate'].get('height_m') for t in traces]
        if any(h is None for h in heights):continue
        changed=0;maximum=0.;nonempty=0
        for event in traces[0]:
            tracks=[t for t in event['tracks'] if t['compatible'] and t['score']>=.8]
            if not tracks:continue
            nonempty+=1;orders=[]
            for height in heights:
                priorities=[t['score']-rows[old]['support_cost_weight']*
                            model.evaluate(np.asarray(t['pose']),height)[0] for t in tracks]
                orders.append((tuple(tracks[i]['id'] for i in np.argsort(-np.asarray(priorities),kind='stable')),priorities))
            changed+=orders[0][0]!=orders[1][0]
            maximum=max(maximum,float(np.max(abs(np.asarray(orders[0][1])-orders[1][1]))))
        audit.append(dict(old_trial=old,new_trial=new,scene=pair['scene'],
            old_success=pair['old_success'],new_success=pair['new_success'],
            height_difference_mm=1000*(heights[1]-heights[0]),
            same_recorded_old_pools=nonempty,frames_with_changed_priority_order=changed,
            max_priority_difference=maximum,
            scope='Same poses and quality scores; height effect on compatible-pool order only, no IK/physics counterfactual.'))
    (a.results/'height_ranking_replay.json').write_text(json.dumps(audit,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(audit,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
