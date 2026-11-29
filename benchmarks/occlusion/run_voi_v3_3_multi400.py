"""Run single-arm multi400 stages, resuming from strictly audited scene prefixes."""
import argparse
import fcntl
from functools import partial

from register_voi_v3_3_multi400 import RAW, read
from run_voi_multi400 import run_stage, verified_rows
from report_voi_v3_3_multi400 import report


def run(out, until, gate=False):
    with (out/'runner.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        stages = read(out/'registration.json')['stages']
        assert until in [s['name'] for s in stages]
        for stage in stages:
            run_stage(stage, lock, out=out, auditor=partial(verified_rows, paired=False))
            report(out, gate=gate, partial=stage != stages[-1])
            if stage['name'] == until:
                break


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--until', choices=[f'to_{n:03d}' for n in range(50, 401, 50)], default='to_400')
    run(RAW, parser.parse_args().until)
