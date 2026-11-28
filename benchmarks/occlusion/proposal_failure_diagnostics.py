"""Register separate paired reruns of previously published spoon planning failures."""
import argparse
import copy
import json
from pathlib import Path
import random

from prepare import HERE, ROOT, check_assets, materialize, sha


def register(out, pilot):
    source=json.loads((HERE/'multi400.json').read_text())
    public=ROOT/'results/github_views_new_backend400_20261126/cases.json'
    published=json.loads(public.read_text())['focused']
    used={r['case_id'] for r in json.loads((pilot/'experiment_plan.json').read_text())['trials']}
    failures=[r for r in published if r['object_id']=='polyhaven_wooden_spoon' and r['part_task']=='bowl'
              and r['official_result']=='observed_transit_unresolved' and r['case_origin']=='new_seeded_layout'
              and r['case_id'] not in used]
    rng=random.Random(20261127)
    rows, overrides = [], []
    for band in ('light','moderate','heavy'):
        case=min(r['case_id'] for r in failures if r['band']==band)
        template=next(r for r in source['trials'] if r['case_id']==case)
        arms=['focused_025','reasoned_recovery']
        rng.shuffle(arms)
        for arm in arms:
            row=copy.deepcopy(template)
            row.update(global_trial=len(rows)+1,cohort='diagnostic',ablation_arm=arm,parent_band=band)
            rows.append(row)
            overrides.append(dict(method='focused',information='focused',reasoned_recovery=arm=='reasoned_recovery',
                                  check_final_approach=False,motion_objective=dict(row['motion_objective'],weight=.25)))
    fixture=dict(trials=rows,scenes=source['scenes'],reference_algorithm_commit=source['reference_algorithm_commit'],
                 seed=20261127,source_results_sha256=sha(public),excluded_pilot_plan_sha256=sha(pilot/'experiment_plan.json'),
                 design='First new-seeded historical spoon bowl planning failure by case ID per source band, excluding pilot parents. Original layouts and inference seeds. Fixed focused score; recovery toggle only.')
    materialize(fixture,check_assets(),out,'spoon-failure-diagnostics',trial_overrides=overrides)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    parser.add_argument('pilot',type=Path)
    args=parser.parse_args()
    register(args.output.resolve(),args.pilot.resolve())
