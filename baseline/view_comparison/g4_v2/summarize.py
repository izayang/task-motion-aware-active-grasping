"""Paired layout summaries from strict physical audits; pass completed run directories."""
from collections import Counter, defaultdict
import json
from pathlib import Path
import sys

import numpy as np


def summarize(paths):
    conditions = defaultdict(dict)
    for directory in paths:
        trials = json.loads((directory / 'trial_records.json').read_text())
        audit = json.loads((directory / 'strict_results.json').read_text())['rows']
        planned = json.loads((directory / 'experiment_plan.json').read_text())['trials']
        assert len(audit) == len(trials) == len(planned)
        for item, physical, plan in zip(trials, audit, planned):
            key = (item['case_id'], item['backend_seed'])
            arm = item['ablation_arm']
            assert physical['arm'] == plan['ablation_arm'] == arm and arm not in conditions[key]
            triggers = [event.get('approach_backup', {}) for event in item['validation_trace']]
            legs = item['path_decisions']
            phases = item['phase_events']
            conditions[key][arm] = dict(task=int(physical['task_success']), clean=int(physical['clean_task_success']),
                seconds=physical['task_s'], meters=physical['observation_m'],
                view_planning_s=sum(b['epoch_s']-a['epoch_s'] for a,b in zip(phases,phases[1:]) if a['phase']=='view_planning'),
                view_ik_solved_paths=sum(bool(p.get('ik_solved')) for leg in legs for p in leg['paths']),
                triggered=sum(bool(t.get('triggered')) for t in triggers), switched=sum(bool(t.get('switched')) for t in triggers))
    arms = sorted(next(iter(conditions.values())))
    assert all(sorted(values) == arms for values in conditions.values())
    metrics = list(next(iter(conditions.values()))[arms[0]])
    result = dict(pairs=len(conditions), layouts=len({k[0] for k in conditions}), arms={}, contrasts={})
    for arm in arms:
        records=[v[arm] for v in conditions.values()]
        result['arms'][arm]={m:sum(r[m] for r in records) if m in ('task','clean','triggered','switched','view_ik_solved_paths') else np.mean([r[m] for r in records]) for m in metrics}
    for a,b in [('lazy','focused'),('combined','lazy'),('combined','focused'),('combined','random_nbv')]:
        if a not in arms or b not in arms:continue
        by_layout=defaultdict(list)
        for (layout,_),v in conditions.items():by_layout[layout].append([v[a][m]-v[b][m] for m in metrics])
        values=np.stack([np.mean(rows,axis=0) for rows in by_layout.values()])
        ids=np.random.default_rng(271129).integers(len(values),size=(10000,len(values)))
        bounds=np.quantile(values[ids].mean(axis=1),[.025,.975],axis=0)
        result['contrasts'][a+' minus '+b]={m:dict(delta=values[:,i].mean(),ci95=bounds[:,i].tolist()) for i,m in enumerate(metrics)}
    return result


if __name__=='__main__':
    print(json.dumps(summarize([Path(s) for s in sys.argv[1:]]),indent=2))
