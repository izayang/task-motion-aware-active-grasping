"""Run registered stages in order, keeping only strictly audited complete pairs."""
import argparse
import fcntl
import os
from pathlib import Path
import signal
import subprocess
import sys

from register_voi_multi400 import (ENDS, HERE, PROCESS_SEED, RAW, ROOT, arm_protocol,
                                   check_assets, materialize_rows, read, save, sha)

sys.path.insert(0, str(ROOT/'tools/reporting'))
from strict_metrics import verify

MAX_PARTS = 4
REPORTER = ROOT/'tools/reporting/report_voi_multi400.py'


def available_trials(run):
    # Physics metadata is flushed separately from the controller's record.
    if not all((run/name).is_file() for name in ('trial_records.json', 'state_recordings.json')):
        return 0
    records = read(run/'trial_records.json')
    metadata = read(run/'state_recordings.json')
    numbers = [m['trial'] for m in metadata]
    assert numbers == list(range(len(metadata)))
    return min(len(records), len(metadata))


def verified_rows(run, partial=False, paired=True):
    plan = read(run/'experiment_plan.json')
    n = available_trials(run) if partial else len(plan['trials'])
    if paired:
        n -= n % 2
    if not n:
        return []
    verify(run, prefix=n if partial else None)
    audit = read(run/('prefix_audit.json' if partial else 'strict_results.json'))
    rows = audit['rows']
    assert len(rows) == audit['reset_count'] == n
    params = read(run/'effective_parameters.json')
    assert not params['bt_sim']['gui'] and read(run/'compute.json')['cuda_available']
    assert params['nbv_grasp']['max_views'] == 80 and plan['seed'] == PROCESS_SEED
    records = read(run/'trial_records.json')[:n]
    for record, outcome, expected in zip(records, rows, plan['trials']):
        arm = record['ablation_arm']
        if not paired:
            assert arm == 'voi_g4_full' and record['voi_early_stop'] and record['approach_occluder_soft_rank']
            assert all(record[k] == v for k, v in expected.items() if k not in ('global_trial', 'config'))
        method = arm_protocol(arm)
        assert outcome['arm'] == arm and record['observation_protocol'] == method
        assert record['method'] == 'focused' and record['strict_audit']
        assert record['run_seed'] == record['backend_seed'] and record['cohort'] == 'multi400'
        assert not record['approach_backup'] and not record['check_final_approach']
        assert record['case_id'] == outcome['case_id'] and outcome['physics_sha256'] == sha(run/outcome['physics_file'])
        assert not any('approach_backup' in event for event in record['validation_trace'])
        for decision in record['path_decisions']:
            obj = decision['view_objective']
            assert obj['method'] == method and min(obj['order_wall_s'], obj['plan_wall_s']) >= 0
    if paired:
        for left, right in zip(records[::2], records[1::2]):
            assert left['ablation_arm'] != right['ablation_arm']
            assert all(left[k] == right[k] for k in ('case_id', 'pair_number', 'backend_seed', 'task'))
    return rows


def verified_pair_rows(run, partial=False):
    return verified_rows(run, partial, paired=True)


def create_suffix(base, pending, out):
    rows = [dict(r, global_trial=i, config=r['scene_id']+'.yaml') for i, r in enumerate(pending, 1)]
    materialize_rows(read(HERE/'multi400.json'), check_assets(), rows, out)
    original = read(base/'protocol.json')['source_sha256']
    new = read(out/'protocol.json')['source_sha256']
    assert all(new.get(k) == v for k, v in original.items() if not k.startswith('outputs/'))


def launch(run, lock):
    # Hold the lock in the child too if the parent runner exits during a live trial.
    with (run/'launch_console.log').open('x') as console:
        proc = subprocess.Popen(['bash', str(ROOT/'scripts/part_grasp/run.sh'), str(run), '12610'],
                                stdout=console, stderr=subprocess.STDOUT, start_new_session=True,
                                pass_fds=(lock.fileno(),))
        offset = 0
        try:
            while True:
                try:
                    return proc.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    server = run/'server.log'
                    if server.exists():
                        with server.open('rb') as log:
                            log.seek(offset)
                            chunk = log.read()
                            offset = max(0, log.tell() - 80)
                        if b'process has died' in chunk:
                            print('ROS node exited in', run.name, flush=True)
                            break
        finally:
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
                try:
                    proc.wait(timeout=30)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()
        return proc.returncode


def run_stage(stage, lock, *, out=None, auditor=None):
    out = RAW if out is None else out
    auditor = verified_pair_rows if auditor is None else auditor
    base = out/stage['name']
    assert sha(base/'protocol.json') == stage['protocol_sha256']
    assert sha(base/'experiment_plan.json') == stage['plan_sha256']
    target = read(base/'experiment_plan.json')['trials']
    assert len(target) == stage['n']
    cursor = base/'checkpoint.json'
    state = read(cursor) if cursor.exists() else dict(kept=0, parts=[])
    assert state['kept'] == sum(p['n'] for p in state['parts']) <= len(target)
    while state['kept'] < len(target):
        index = len(state['parts'])
        if index >= MAX_PARTS:
            raise RuntimeError(f'{base.name} exhausted its four parts with {state["kept"]} trials kept')
        run = out/(f'{base.name}_resume{index}' if index else base.name)
        pending = target[state['kept']:]
        if not run.exists():
            create_suffix(base, pending, run)
        plan = read(run/'experiment_plan.json')
        assert plan['trials'] == [dict(r, global_trial=i, config=str(run/Path(r['config']).name))
                                  for i, r in enumerate(pending, 1)]
        if not (run/'launch_console.log').exists():
            code = launch(run, lock)
            if code:
                print('Interrupted', run.name, code, flush=True)
        complete = available_trials(run) == len(pending)
        rows = auditor(run, partial=not complete)
        audit = 'strict_results.json' if complete else 'prefix_audit.json'
        state['parts'].append(dict(directory=run.name, n=len(rows), audit=audit,
                                   audit_sha256=sha(run/audit) if rows else None,
                                   protocol_sha256=sha(run/'protocol.json')))
        state['kept'] += len(rows)
        save(cursor, state)
    print('PHYSICALLY VERIFIED', base.name, state['kept'], flush=True)


def main():
    names = [f'to_{end:03d}' for end in ENDS]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--until', choices=names, default=names[-1])
    args = parser.parse_args()
    with (RAW/'runner.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        stages = read(RAW/'registration.json')['stages']
        assert [s['name'] for s in stages] == names
        for stage in stages:
            run_stage(stage, lock)
            subprocess.run([sys.executable, str(REPORTER), '--partial'], check=True)
            if stage['name'] == names[-1]:
                subprocess.run([sys.executable, str(REPORTER)], check=True)
            if stage['name'] == args.until:
                break


if __name__ == '__main__':
    main()
