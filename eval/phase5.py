"""Run a pinned C-v1 / D comparison. No changes to host clock settings."""
import argparse
import os
from pathlib import Path
import re
from types import SimpleNamespace

import phase4_clock as clock
import phase4_internal as internal

DEV = ['avia-quick-shack', 'ouster-nc-quad-easy']


def run(args):
    if not re.fullmatch('[0-9a-f]{40}', args.commit):
        raise ValueError('expected full D commit')
    out = args.output.resolve()
    if Path.cwd() in (out, *out.parents):
        raise ValueError('output must be external')
    out.mkdir()
    cpu_set = os.sched_getaffinity(0)
    datasets = DEV if args.scope == 'dev' else clock.EXTERNAL
    if args.mode == 'internal':
        if not args.timing:
            raise ValueError('expected timing folder')
        for name in datasets:
            root = args.build / ('maths' if name == clock.MATHS else 'standard')
            internal.inspect(args.timing, root.resolve(), out, name, args.commit)
        return
    if args.timing:
        raise ValueError('timing folder only used for internal checks')
    checks = out/'checks'
    checks.mkdir()
    for mode in (['check'] if args.mode == 'check' else ['check', args.mode]):
        for name in datasets:
            root = args.build / ('maths' if name == clock.MATHS else 'standard')
            dest = (checks if mode == 'check' else out)/name
            print(mode, name, flush=True)
            opt = SimpleNamespace(cpu=args.cpu, root=root, out=dest, mode=mode,
                                  variants='CD', revision=args.commit)
            if name in DEV:
                opt.action, opt.sensor = 'run', name
            else:
                opt.action, opt.dataset = 'external', name
            try:
                clock.run_comparison(opt)
            finally:
                os.sched_setaffinity(0, cpu_set)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('scope', choices=['dev', 'external'])
    parser.add_argument('cpu', type=int)
    parser.add_argument('commit')
    parser.add_argument('build', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('mode', choices=['check', 'pilot', 'variable', 'internal'])
    parser.add_argument('--timing', type=Path)
    run(parser.parse_args())
