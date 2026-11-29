"""Register and run the fixed 24-scene VOI-only diagnostic gate."""
import argparse

from register_voi_v3_3_multi400 import GATE, register
from run_voi_v3_3_multi400 import run


if __name__ == '__main__':
    argparse.ArgumentParser(description=__doc__).parse_args()
    if not (GATE/'registration.json').exists():
        register(GATE, gate=True)
    run(GATE, 'to_024', gate=True)
