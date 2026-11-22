"""Build the full-cohort and screening-excluded reports from audited formal trials."""
import argparse
from collections import Counter
import json
from math import comb
from pathlib import Path

import numpy as np

from prepare_paired_evaluation import ARMS, write_json

CONTINUOUS = ('vgn_observation_frames', 'view_count', 'search_s', 'task_s',
              'observation_travel_m', 'observation_joint_path_rad', 'execution_joint_path_rad')
METRICS = ('physical_success', 'part_success', 'clean_part_success', 'entered_execution',
           'execution_contact', 'execution_table_contact', 'execution_obstacle_contact',
           'any_table_contact', 'observation_contact', *CONTINUOUS)
CONTRASTS = {
    'T1_vs_original': {'T1': 1., 'original': -1.},
    'T0_vs_G0': {'T0': 1., 'G0': -1.},
    'T1_vs_G1': {'T1': 1., 'G1': -1.},
    'G1_vs_G0': {'G1': 1., 'G0': -1.},
    'T1_vs_T0': {'T1': 1., 'T0': -1.},
    'information_by_motion_interaction': {'T1': 1., 'G1': -1., 'T0': -1., 'G0': 1.},
}

def load(path):
    return json.loads(path.read_text())


def contrast_stats(values, bootstrap, simple_binary):
    result = dict(difference=float(values.mean()),
                  paired_bootstrap_ci95=np.quantile(values[bootstrap].mean(axis=1), [.025,.975]).tolist())
    if simple_binary:
        gains = int((values == 1).sum())
        losses = int((values == -1).sum())
        discordant = gains + losses
        result.update(gained=gains, lost=losses, mcnemar_exact_p=min(
            1., 2 * sum(comb(discordant,i) for i in range(min(gains,losses)+1)) / 2**discordant))
    return result


def summarize(by_case, cases):
    count = len(cases)
    bootstrap = np.random.default_rng(20261122).integers(count, size=(20000, count))
    data = {arm: [by_case[c][arm] for c in cases] for arm in ARMS}
    values = {arm: {m: np.array([r[m] for r in rows], dtype=float) for m in METRICS}
              for arm, rows in data.items()}
    methods = {}
    for arm, rows in data.items():
        methods[arm] = {
            'n': count,
            'binary': {m: dict(count=int(v.sum()), fraction=float(v.mean()))
                       for m, v in values[arm].items() if m not in CONTINUOUS},
            'means': {m: float(values[arm][m].mean()) for m in CONTINUOUS},
            'pre_execution_stops': dict(Counter(r['pre_execution_stop_trigger']
                                                for r in rows if not r['entered_execution'])),
        }
    comparisons = {
        name: {m: contrast_stats(sum(weight*values[arm][m] for arm, weight in weights.items()),
                                 bootstrap, len(weights) == 2 and m not in CONTINUOUS)
               for m in METRICS}
        for name, weights in CONTRASTS.items()
    }
    return dict(scenes=count, case_ids=cases, methods=methods, paired=comparisons)


def demo_candidates(by_case, cases):
    candidates = []
    for case in cases:
        baseline, full = (by_case[case][method] for method in ('original', 'T1'))
        if not full['clean_part_success'] or baseline['clean_part_success']:
            continue
        # A successful but unsafe grasp, task mismatch, or failure can each be shown.
        reason = ('execution_contact' if baseline['execution_contact']
                  else 'failed_pickup' if not baseline['physical_success'] else 'task_mismatch')
        if reason == 'task_mismatch' and baseline['part_success']:
            reason = 'observation_or_validation_contact'
        candidates.append(dict(case=case, object=full['object'], task=full['part'],
                               original_trial=baseline['trial'], full_trial=full['trial'],
                               original_result=baseline['execution_result'], shard=full['shard'],
                               reason=reason, first_original_contact=baseline['first_contact']))
    return sorted(candidates, key=lambda r: (r['object'] != '025_mug', r['reason'] != 'execution_contact',
                                             r['case']))


def report(run, screening):
    group = load(run/'experiment_group.json')
    audited = load(run/'trials.json')
    all_cases = sorted(group['case_ids'])
    tuning = set(load(screening)['case_ids'])
    held_out = sorted(set(all_cases) - tuning)
    assert len(audited) == group['planned_trials'] == 500
    assert len(all_cases) == 100 and len(tuning) == 20 and len(held_out) == 80
    by_case = {case: {} for case in all_cases}
    for row in audited:
        assert row['method'] not in by_case[row['case']]
        by_case[row['case']][row['method']] = row
    assert all(set(arms) == set(ARMS) for arms in by_case.values())
    write_json(run/'report_cohorts.json', dict(
        screening_case_ids=sorted(tuning),
        method='Within-scene differences. Percentile bootstrap over paired scenes, 20,000 draws. '
               'Exact two-sided McNemar p-values are unadjusted.',
        all_100=summarize(by_case,all_cases), excluding_screening_80=summarize(by_case,held_out)))
    write_json(run/'demo_candidates.json',demo_candidates(by_case,held_out))


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('screening_group', type=Path)
    args = parser.parse_args()
    report(args.run, args.screening_group)
