"""Register VOI-TAMP v3.3 on the frozen multi400 scenes and seeds."""
import argparse

from register_voi_multi400 import (HERE, ROOT, REFERENCE, VOI, check_assets, materialize_rows,
                                   read, save, schedule as paired_schedule, sha)

RAW = ROOT / 'outputs/voi_v3_3_multi400'
GATE = ROOT / 'outputs/voi_v3_3_gate24'
GATE_IDS = (17, 52, 53, 67, 71, 209, 214, 222, 223, 227, 237, 315,
            1, 4, 12, 25, 48, 86, 105, 125, 165, 250, 300, 376)


def schedule(suite, preset, gate=False):
    stages, _ = paired_schedule(suite, preset)
    trials = {r['case_id']: r for rows in stages.values() for r in rows if r['ablation_arm'] == VOI}
    ids = GATE_IDS if gate else list(trials)
    size = len(GATE_IDS) if gate else 50
    return {f'to_{start+size:03d}': [dict(trials[cid], global_trial=i)
                                    for i, cid in enumerate(ids[start:start+size], 1)]
            for start in range(0, len(ids), size)}


def register(out, gate=False):
    suite = read(HERE / 'multi400.json')
    preset = read(ROOT / 'cfg/contact_regions/approach_repair.json')['runtime_overrides']
    assets = check_assets()
    out.mkdir(parents=True, exist_ok=False)
    stages = []
    for name, rows in schedule(suite, preset, gate).items():
        base = out / name
        materialize_rows(suite, assets, rows, base)
        stages.append(dict(name=name, n=len(rows), plan_sha256=sha(base/'experiment_plan.json'),
                           protocol_sha256=sha(base/'protocol.json')))
    save(out/'registration.json', dict(method='VOI-TAMP v3.3', stages=stages, reference_sha256=sha(REFERENCE),
                                       suite_sha256=sha(HERE/'multi400.json')))


if __name__ == '__main__':
    argparse.ArgumentParser(description=__doc__).parse_args()
    register(RAW)
