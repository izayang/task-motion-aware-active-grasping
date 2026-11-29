"""Compare strictly audited checkpoints by case ID against the frozen multi400 runs."""
import argparse
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'benchmarks/occlusion'))
from register_voi_multi400 import RAW as V32, RANDOM, REFERENCE, VOI, read, sha
from register_voi_v3_3_multi400 import GATE, GATE_IDS, RAW


def audited(out, partial=False):
    reg = read(out/'registration.json')
    assert reg['reference_sha256'] == sha(REFERENCE)
    rows = {}
    for stage in reg['stages']:
        base = out/stage['name']
        checkpoint = base/'checkpoint.json'
        if partial and (not checkpoint.exists() or read(checkpoint)['kept'] < stage['n']):
            break
        state = read(checkpoint)
        assert state['kept'] == stage['n'] and sha(base/'experiment_plan.json') == stage['plan_sha256']
        assert sha(base/'protocol.json') == stage['protocol_sha256']
        plan = read(base/'experiment_plan.json')['trials']
        offset = 0
        for part in state['parts']:
            if not part['n']:
                continue
            run = out/part['directory']
            assert sha(run/'protocol.json') == part['protocol_sha256']
            assert sha(run/part['audit']) == part['audit_sha256']
            audit = read(run/part['audit'])
            assert len(audit['rows']) == part['n'] == audit['reset_count']
            for i, row in enumerate(audit['rows'], 1):
                trial = plan[offset]
                key = (trial['ablation_arm'], trial['case_id'])
                assert key == (row['arm'], row['case_id']) and key not in rows
                assert row['scene'] == trial['scene_id'] and row['trial'] == i and trial['strict_audit']
                rows[key] = row
                offset += 1
        assert offset == len(plan) == stage['n']
    return rows


def report(out, gate=False, partial=False):
    current, previous = audited(out, partial), audited(V32)
    ids = [cid for arm, cid in current if arm == VOI]
    assert ids and len(ids) == len(current)
    if gate:
        assert ids == list(GATE_IDS)
    elif not partial:
        assert len(ids) == 400
    arms = {'VOI-TAMP v3.3': [current[VOI, cid] for cid in ids],
            'ActiveGrasp v3.2': [previous[VOI, cid] for cid in ids],
            'Random-NBV': [previous[RANDOM, cid] for cid in ids]}
    lines = [f'# multi400 — {len(ids)} matched scenes', '',
             '| Method | Pickups | Clean tasks | Mean task time (s) |',
             '|---|---:|---:|---:|']
    for name, rows in arms.items():
        pickups = sum(r['physical'] for r in rows)
        clean = sum(r['clean_task_success'] for r in rows)
        lines.append(f"| {name} | {pickups} | {clean} | {sum(r['task_s'] for r in rows)/len(ids):.2f} |")
    if gate:
        lines += ['', 'Each cell shows pickup / clean task / task seconds.', '',
                  '| Case | ' + ' | '.join(arms) + ' |', '|---:|---|---|---|']
        for cid, *rows in zip(ids, *arms.values()):
            cells = [f"{int(r['physical'])} / {int(r['clean_task_success'])} / {r['task_s']:.2f}" for r in rows]
            lines.append(f'| {cid} | ' + ' | '.join(cells) + ' |')
    else:
        reference = read(REFERENCE)
        for name in ('geometry', 'region', 'coupled', 'focused'):
            indexed = {r['case_id']: r for r in reference[name]}
            assert len(indexed) == len(reference[name]) == 400
            rows = [indexed[cid] for cid in ids]
            pickups = sum(r['physical_success'] for r in rows)
            seconds = sum(r['search_time_s'] + r['grasp_time_s'] for r in rows)
            lines.append(f'| {name} | {pickups} | — | {seconds/len(ids):.2f} |')
    content = '\n'.join(lines) + '\n'
    (out/'report.md').write_text(content)
    print(content, flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--gate', action='store_true')
    parser.add_argument('--partial', action='store_true')
    args = parser.parse_args()
    report(GATE if args.gate else RAW, args.gate, args.partial)
