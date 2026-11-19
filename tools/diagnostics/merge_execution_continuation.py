"""Join an interrupted batch with its registered continuation without dropping trials.

Completed original records and incomplete physics remain in the interruption archive.
Only result files are joined; the original registered plan and code are untouched.
"""
import argparse
import copy
import hashlib
import json
from pathlib import Path


def load(path):
    return json.loads(path.read_text())


def dump(path, value):
    temp = path.with_suffix(path.suffix+'.tmp')
    temp.write_text(json.dumps(value, ensure_ascii=False, indent=2)+'\n')
    temp.replace(path)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('original', type=Path)
    parser.add_argument('continuation', type=Path)
    args = parser.parse_args()
    original, continuation = args.original.resolve(), args.continuation.resolve()
    note = load(original/'interruption.json')
    archive = original/f"interrupted_trial_{note['incomplete_registered_trial']:02d}"
    rows = load(archive/'completed_before_resume_trial_records.json')
    meta = load(archive/'completed_before_resume_state_recordings.json')
    added = load(continuation/'trial_records.json')
    added_meta = {m['trial']+1:m for m in load(continuation/'state_recordings.json')}
    plan = load(original/'experiment_plan.json')
    later_plan = load(continuation/'experiment_plan.json')
    assert len(added) == later_plan['planned_trials']
    assert len(rows)+len(added) == plan['planned_trials']
    assert len(meta) == len(rows)
    mapping = []
    for row in added:
        local, registered = row['global_trial'], row['registered_trial']
        assert registered == len(rows)+1
        expected = plan['trials'][registered-1]
        for field, value in expected.items():
            if field != 'global_trial':
                assert row[field] == value, (registered, field)
        merged = copy.deepcopy(row)
        merged.update(global_trial=registered, continuation_local_trial=local,
                      continuation_directory=str(continuation))
        merged['audit']['continuation_local_trial'] = merged['audit']['trial']
        merged['audit']['trial'] = registered-1
        m = copy.deepcopy(added_meta[local])
        m.update(trial=registered-1, continuation_local_trial=local)
        for field in ('state_file', 'physics_file'):
            source = continuation/m[field]
            assert source.is_file()
            m[field] = str(source)
        for stem, suffix in (('part_trace_', '.json'), ('backend_trace_', '.json'), ('observations_', '.npz')):
            source = continuation/f'{stem}{local:02d}{suffix}'
            dest = original/f'{stem}{registered:02d}{suffix}'
            assert source.is_file()
            if dest.is_symlink():
                assert dest.resolve() == source.resolve()
            else:
                assert not dest.exists(), dest
                dest.symlink_to(source)
        rows.append(merged)
        meta.append(m)
        mapping.append(dict(registered_trial=registered, local_trial=local,
                            state_file=m['state_file'], physics_file=m['physics_file']))
    dump(original/'trial_records.json', rows)
    dump(original/'state_recordings.json', meta)
    (original/'completed_trials.txt').write_text(str(len(rows)))
    dump(original/'continuation_merge.json', dict(
        completed_original=note['completed'], continued=len(added), total=len(rows),
        skipped_incomplete_attempt=note['incomplete_registered_trial'], mapping=mapping,
        original_plan_sha256=hashlib.sha256((original/'experiment_plan.json').read_bytes()).hexdigest(),
        rationale='External interruption, not an algorithm outcome. Only unfinished trial retried; no completed outcome replaced.'))
    print('Joined', len(rows), 'registered completed trials; interruption archive retained.')


if __name__ == '__main__':
    main()
