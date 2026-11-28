"""Pair all methods within layout and repeat, resampling entire layouts."""
import hashlib
import json
from collections import Counter
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
DEST=ROOT/'results/strict_main_20261127'
DATA=ROOT/'outputs/strict_main_20261127'

def compute(stages):
    file=DEST/'registration.json'
    assert hashlib.sha256(file.read_bytes()).hexdigest()==(DEST/'registration.sha256').read_text().split()[0]
    manifest=json.loads(file.read_text())
    paired={}
    allrows=[]
    for stage in stages:
        run=DATA/f'batch{stage}'
        records=json.loads((run/'strict_results.json').read_text())['rows']
        plan=json.loads((run/'experiment_plan.json').read_text())['trials']
        assert len(records)==len(plan)==150
        for r,row,expected in zip(records,plan,manifest['schedule'][str(stage)]):
            assert expected==[r['case_id'],r['arm'],row['run_seed']]
            key=(r['arm'],r['case_id'],stage)
            assert key not in paired
            paired[key]=r
            allrows.append(dict(r,batch=stage,seed=row['run_seed']))
    cases=sorted({r['case_id'] for r in allrows})
    assert len(cases)==30
    idx=np.random.default_rng(271103).integers(0,len(cases),(100000,len(cases)))
    stats={}
    for arm in manifest['arms']:
        rows=[r for r in allrows if r['arm']==arm]
        stats[arm]=dict(attempts=len(rows),**{k:sum(r[k] for r in rows) for k in
            ['physical','task_success','clean_task_success','final_checks','final_checks_blocked']},
            p90_s=float(np.quantile([r['task_s'] for r in rows],.9)),
            median_s=float(np.median([r['task_s'] for r in rows])),
            mean_camera_m=float(np.mean([r['observation_m'] for r in rows])))
    pairs={}
    for a,b in [('G4','G2'),('G4','G3'),('G5','G4'),('G4','G1')]:
        for metric in ['task_success','clean_task_success','observation_m','task_s']:
            d=np.array([np.mean([float(paired[a,c,s][metric])-float(paired[b,c,s][metric]) for s in stages]) for c in cases])
            pairs[f'{a}-{b}/{metric}']=dict(delta=d.mean(),ci95=np.quantile(d[idx].mean(axis=1),[.025,.975]).tolist(),
                                                positive=int(sum(d>0)),tied=int(sum(d==0)),negative=int(sum(d<0)))
    clean=pairs['G5-G4/clean_task_success'];task=pairs['G5-G4/task_success'];limits=manifest['promotion']
    qualifies=(clean['delta']>=limits['clean_gain_min'] and clean['ci95'][0]>limits['clean_gain_ci_lower_exclusive']
               and task['ci95'][0]>=limits['task_difference_ci_lower_min'] and
               stats['G5']['p90_s']/stats['G4']['p90_s']<=limits['p90_time_ratio_max'])
    tag='final' if len(stages)==2 else 'batch1'
    (DEST/f'{tag}_trials.json').write_text(json.dumps(allrows)+'\n')
    (DEST/f'{tag}_summary.json').write_text(json.dumps(dict(stages=stages,arms=stats,pairs=pairs,
              promotion_criteria_met=bool(qualifies) if tag=='final' else None),indent=2)+'\n')

if __name__=='__main__':
    import sys
    compute([1,2] if sys.argv[1]=='final' else [1])
