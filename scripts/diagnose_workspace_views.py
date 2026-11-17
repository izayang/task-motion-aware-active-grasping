"""Same-map, same-planned-path counterfactual of geometry/task view scoring."""
import argparse
import json
from pathlib import Path
import numpy as np
import active_grasp

ROOT=Path(__file__).resolve().parents[2]
active_grasp.__path__.append(str(ROOT/'active_grasp_project/src/active_grasp'))
from active_grasp.motion_cost import MotionCostConfig,rank_motion_views


def main():
    p=argparse.ArgumentParser();p.add_argument('run',type=Path);a=p.parse_args();run=a.run.resolve()
    rows=json.loads((run/'analysis/records.json').read_text());records=[]
    for r in rows:
        cfg=MotionCostConfig(**r['motion_objective'])
        for d in r['path_decisions']:
            corridor=np.asarray(d['corridor_gains']);choices={};scores={}
            for label,field in [('geometry','geometry_gains'),('contact','task_gains')]:
                gain=np.asarray(d[field])
                if corridor.sum()>0:gain=.5*gain/max(gain.sum(),1e-12)+.5*corridor/corridor.sum()
                score,choice,_=rank_motion_views(gain,d['paths'],cfg)
                choices[label]=choice;scores[label]=score
            actual=r['score_method'];assert choices[actual]==d['chosen']
            np.testing.assert_allclose([x if x is not None else -np.inf for x in d['scores']],scores[actual])
            records.append(dict(trial=r['global_trial'],method=r['method'],frame=d['frame'],
                geometry_choice=choices['geometry'],task_choice=choices['contact'],actual_choice=d['chosen'],
                choices_differ=choices['geometry']!=choices['contact']))
    summary={m:dict(decisions=len(group),different_choices=sum(r['choices_differ'] for r in group),
        trials_with_changed_choice=len({r['trial'] for r in group if r['choices_differ']}))
        for m in sorted({r['method'] for r in records}) if (group:=[r for r in records if r['method']==m])}
    out=dict(scope='Fixed actual map and planned paths; does not simulate another full feedback trajectory.',summary=summary,decisions=records)
    (run/'analysis/view_score_counterfactual.json').write_text(json.dumps(out,indent=2)+'\n')
    print(json.dumps(summary,indent=2))


if __name__=='__main__':main()
