"""Assemble the user-amended cohort; exclude every spatula condition symmetrically."""
import argparse
import copy
import json
from pathlib import Path


def load(path):
    return json.loads(path.read_text())


def main():
    p = argparse.ArgumentParser()
    p.add_argument('root', type=Path)
    args = p.parse_args()
    root = args.root.resolve()
    destination = root/'active_objects_54'
    plan = load(destination/'experiment_plan.json')
    sources = {}
    for folder in ('paired_72', 'continuation_23_72', 'remaining_active_49_72'):
        base = root/folder
        metadata = {m['trial']+1:m for m in load(base/'state_recordings.json')}
        for row in load(base/'trial_records.json'):
            if row['object_id'] == '033_spatula':
                continue
            local = row['global_trial']
            original = row.get('registered_trial', local)
            assert original not in sources, original
            sources[original] = (base, row, metadata[local])
    expected = {r['registered_original_trial'] for r in plan['trials']}
    assert sources.keys() == expected, (sources.keys()-expected, expected-sources.keys())
    assert len(expected) == 54
    results, meta, mapping = [], [], []
    for target in plan['trials']:
        original = target['registered_original_trial']
        base, row, metadata = sources[original]
        local, new = row['global_trial'], target['global_trial']
        for k, value in target.items():
            if k not in ('global_trial', 'registered_original_trial'):
                assert row[k] == value, (original, k)
        result = copy.deepcopy(row)
        result.update(global_trial=new, registered_original_trial=original,
                      source_batch=str(base), source_local_trial=local)
        result['audit'].update(source_local_trial=result['audit']['trial'], trial=new-1)
        m = copy.deepcopy(metadata)
        m.update(trial=new-1, source_local_trial=local)
        for field in ('state_file', 'physics_file'):
            source = base/m[field]
            assert source.is_file()
            m[field] = str(source)
        for stem, suffix in (('part_trace_', '.json'), ('backend_trace_', '.json'), ('observations_', '.npz')):
            source = base/f'{stem}{local:02d}{suffix}'
            dest = destination/f'{stem}{new:02d}{suffix}'
            assert source.is_file()
            if dest.is_symlink():
                assert dest.resolve() == source.resolve()
            else:
                assert not dest.exists()
                dest.symlink_to(source)
        results.append(result)
        meta.append(m)
        mapping.append(dict(trial=new, registered_original_trial=original,
                            source_batch=str(base), source_local_trial=local))
    for name, value in (('trial_records.json', results), ('state_recordings.json', meta), ('assembly.json', mapping)):
        (destination/name).write_text(json.dumps(value, ensure_ascii=False, indent=2)+'\n')
    (destination/'completed_trials.txt').write_text(str(len(results)))
    print('Assembled 54 active-object trials, 18 per method; no spatula outcomes included.')


if __name__ == '__main__':
    main()
