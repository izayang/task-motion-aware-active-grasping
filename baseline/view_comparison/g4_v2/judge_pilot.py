"""Apply protocol_zh.md once 240 unique trials have independent physical audits."""
import json
from collections import Counter
from pathlib import Path

from summarize import summarize

REPORT = Path(__file__).resolve().parent
ROOT = REPORT.parents[2]
BASE = ROOT / 'outputs/g4_v2_20261128'
STAGES = ('short60_balanced', 'short60_remainder', 'short120_seed2')


def main():
    runs = [BASE / stage for stage in STAGES]
    data = summarize(runs)
    assert data['pairs'] == 60 and data['layouts'] == 30
    arms = data['arms']
    original, lazy, combined, random = (arms[k] for k in ('focused','lazy','combined','random_nbv'))
    gates = {
        'lazy_saves_at_least_one_second': original['seconds'] - lazy['seconds'] >= 1,
        'lazy_reduces_planner_calls': lazy['view_ik_solved_paths'] < original['view_ik_solved_paths'],
        'net_clean_gain_vs_lazy_at_least_two': combined['clean'] >= lazy['clean'] + 2,
        'net_clean_gain_vs_g4_at_least_two': combined['clean'] >= original['clean'] + 2,
        'task_loss_vs_g4_at_most_one': combined['task'] >= original['task'] - 1,
        'task_loss_vs_random_at_most_one': combined['task'] >= random['task'] - 1,
        'within_one_second_of_random': combined['seconds'] <= random['seconds'] + 1,
        'backup_used': combined['switched'] > 0,
    }
    by_arm = {}
    for run in runs:
        raw = json.loads((run/'trial_records.json').read_text())
        checked = json.loads((run/'strict_results.json').read_text())['rows']
        for r, a in zip(raw, checked):
            by_arm.setdefault(r['ablation_arm'], {})[(r['case_id'],r['backend_seed'])] = a
    def transitions(left, right, metric):
        assert left.keys() == right.keys()
        keys = [(bool(left[k][metric]),bool(right[k][metric])) for k in left]
        counts = Counter(keys)
        return {k:counts[v] for k,v in [('both_pass',(True,True)),('both_fail',(False,False)),('left_only',(True,False)),('right_only',(False,True))]}
    history = {}
    for st in ['1','2']:
        records = json.loads((REPORT.parent/'batch3'/f'{st}_trials.json').read_text())
        history.update({(r['case_id'],r['seed']):r for r in records if r['arm']=='focused'})
    data['g4_anchor_vs_batch3'] = transitions(by_arm['focused'],history,'task_success')
    data['transitions'] = {b:{m: transitions(by_arm['combined'],by_arm[b],m) for m in ['task_success','clean_task_success']} for b in ['focused','lazy','random_nbv']}
    data['promotion_gates'] = {k:bool(v) for k,v in gates.items()}
    data['promote'] = all(gates.values())
    (REPORT/'pilot_decision.json').write_text(json.dumps(data,indent=2)+'\n')
    print(json.dumps(data['promotion_gates']), data['promote'])


if __name__ == '__main__':
    main()
