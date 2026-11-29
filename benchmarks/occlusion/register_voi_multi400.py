"""Register the two alternating arms in the original multi400 scene order."""
from collections import Counter, defaultdict
from copy import deepcopy
import json

from prepare import HERE, ROOT, check_assets, materialize, sha

RAW = ROOT / 'outputs/voi_v3_2_multi400'
ENDS = (2, 50, 100, 150, 200, 250, 300, 350, 400)
VOI, RANDOM = 'voi_g4_full', 'random_nbv'
PROCESS_SEED = 2026112309
FROZEN_POLICY = '19ce90ae4597e7a0df397a45e6e347c1bd5fc86f'
REFERENCE = ROOT / 'results/github_views_new_backend400_20261126/cases.json'


def read(path):
    return json.loads(path.read_text())


def save(path, data):
    tmp = path.with_suffix('.tmp')
    tmp.write_text(json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False) + '\n')
    tmp.replace(path)


def arm_protocol(arm):
    return {VOI: 'voi_g4', RANDOM: 'random_nbv'}[arm]


def schedule(suite, preset):
    trials = suite['trials']
    assert suite['seed'] == PROCESS_SEED
    assert len(trials) == len({r['case_id'] for r in trials}) == len(suite['scenes']) == 400
    stages, families = {}, defaultdict(Counter)
    rows = []
    for pair, trial in enumerate(trials, 1):
        assert trial['task'] == 'unconstrained' and trial['backend'] == 'part_obb'
        order = (VOI, RANDOM) if pair % 2 else (RANDOM, VOI)
        families[trial['family']][order[0]] += 1
        for arm in order:
            row = deepcopy(trial)
            row.update(preset)
            row.update(config=trial['scene_id'] + '.yaml', run_seed=int(trial['backend_seed']),
                       backend_seed=int(trial['backend_seed']), cohort='multi400', strict_audit=True,
                       pair_number=pair, ablation_arm=arm, observation_protocol=arm_protocol(arm),
                       voi_early_stop=arm == VOI, approach_occluder_soft_rank=arm == VOI,
                       approach_backup=False, check_final_approach=False, global_trial=len(rows)+1)
            rows.append(row)
        if pair in ENDS:
            stages[f'to_{pair:03d}'] = rows
            rows = []
    assert len(families) == 5 and all(sum(c.values()) == 80 for c in families.values())
    assert sum(c[VOI] for c in families.values()) == sum(c[RANDOM] for c in families.values()) == 200
    return stages, dict(families)


def materialize_rows(suite, assets, rows, out):
    fixture = dict(trials=rows, scenes=suite['scenes'], seed=PROCESS_SEED,
                   frozen_policy_commit=FROZEN_POLICY, reference_algorithm_commit=suite['reference_algorithm_commit'])
    materialize(fixture, assets, out, out.name, trial_overrides=rows, gui=False)


def main():
    suite = read(HERE / 'multi400.json')
    stages, families = schedule(suite, read(ROOT / 'cfg/contact_regions/approach_repair.json')['runtime_overrides'])
    assets = check_assets()
    RAW.mkdir(exist_ok=False)
    manifest = []
    for name, rows in stages.items():
        out = RAW / name
        materialize_rows(suite, assets, rows, out)
        manifest.append(dict(name=name, n=len(rows), protocol_sha256=sha(out/'protocol.json'),
                             plan_sha256=sha(out/'experiment_plan.json')))
    save(RAW/'registration.json', dict(stages=manifest, bootstrap_seed=271202, bootstrap_replicates=40000,
         family_first_counts=families, reference_sha256=sha(REFERENCE), suite_sha256=sha(HERE/'multi400.json'),
         frozen_policy_commit=FROZEN_POLICY))


if __name__ == '__main__':
    main()
