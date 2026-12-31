"""Run all nine external inputs serially, checking every build and input first."""
import argparse
from pathlib import Path
import subprocess
import sys

from phase4_clock import EXTERNAL, MATHS


def launch(cpu, flatwall, maths, output, mode):
    output = output.resolve()
    if Path.cwd() in (output, *output.parents):
        raise ValueError('expected an external output directory')
    output.mkdir()
    checks = output/'checks'
    checks.mkdir()
    for stage in (['check'] if mode == 'check' else ['check', mode]):
        for dataset in EXTERNAL:
            root = maths if dataset == MATHS else flatwall
            dest = (checks if stage == 'check' else output)/dataset
            print(stage, dataset, flush=True)
            subprocess.run([sys.executable, '-B', 'eval/phase4_clock.py', 'external',
                            str(cpu), str(root), dataset, str(dest), stage], check=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cpu', type=int)
    parser.add_argument('flatwall', type=Path)
    parser.add_argument('maths', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('mode', choices=['check', 'pilot', 'variable', 'fixed'])
    args = parser.parse_args()
    launch(args.cpu, args.flatwall, args.maths, args.output, args.mode)
