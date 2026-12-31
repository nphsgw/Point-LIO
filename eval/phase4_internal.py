"""Inspect nonfinite flags separately from completed external timing runs."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
from types import SimpleNamespace

from phase4_clock import EXTERNAL, MATHS, command, dump, jumped, preflight


def trace_command(a, env, run, variant):
    cmd = command(a, run, variant, 0, None)
    folder = a.root / variant
    config = folder / 'config' / (a.config + '.yaml')
    config_sha = hashlib.sha256(config.read_bytes()).hexdigest()
    commit = subprocess.check_output(['git', 'rev-parse', variant+'-v1^{commit}'],
                                     text=True).strip()
    with (folder/'build.log').open() as log:
        compiler = log.readline().strip()
    cpu = next(line.split(':', 1)[1].strip() for line in Path('/proc/cpuinfo').read_text().splitlines()
               if line.startswith('model name'))
    if variant == 'C':
        # Only the calibrated export contains a source change relative to C-v1.
        return cmd[:-2] + ['divergence', '0', commit, str(int(a.dataset == MATHS)), compiler,
                           a.image, cpu, config_sha, env['input_sha256']]
    return cmd + ['--trace', 'divergence', '/out/trace.bin', '--trace-commit', commit,
                  '--trace-dirty', '0', '--trace-build', 'V0', '--trace-compiler', compiler,
                  '--trace-image', a.image, '--trace-threads', '1', '--trace-cpu', cpu,
                  '--trace-config-sha256', config_sha, '--trace-input-sha256', env['input_sha256']]


def inspect(timing, root, output, dataset):
    src = timing/dataset
    env = json.loads((src/'environment.json').read_text())
    if env['dataset'] != dataset or env['mode'] not in ('variable', 'fixed'):
        raise ValueError(f'not a formal result: {src}')
    out = output/dataset
    out.mkdir()
    a = SimpleNamespace(dataset=dataset, action='external', root=root, out=out, cpu=env['cpu'])
    if preflight(a) != env['input_sha256'] or a.image != env['image']:
        raise ValueError('input or image differs from timing run')
    for v in 'BC':
        if [(root/v/name).read_text() for name in ('build.meta', 'build.sha256')] != env['builds'][v]:
            raise ValueError('build differs from timing run')
    for v in 'BC':
        run = out/v
        run.mkdir()
        cmd = trace_command(a, env, run, v)
        meta = dict(dataset=dataset, variant=v, command=cmd)
        dump(run/'check.json', meta)
        with (run/'run.log').open('wb') as log:
            meta['exit'] = subprocess.run(cmd, stdout=log, stderr=subprocess.STDOUT).returncode
        dump(run/'check.json', meta)
        if meta['exit']:
            raise RuntimeError(f'trace execution failed: {run}')
        check = subprocess.run(['python3', '-B', 'tests/trace/compare_trace.py', 'j5',
                                str(run/'trace.bin')], capture_output=True, text=True)
        if not check.stdout:
            raise ValueError(check.stderr)
        meta['trace'] = json.loads(check.stdout)
        meta['jump'] = jumped(run/'odom.bin')
        meta['identical'] = {file: subprocess.run(
            ['cmp', '-s', run/file, src/(v+'-0')/file]).returncode == 0
            for file in ('traj.tum', 'odom.bin', 'cloud.bin', 'cloud_frames.txt')}
        dump(run/'check.json', meta)
        if (meta['trace']['trace_error'] or not meta['trace']['records_checked']
                or not all(meta['identical'].values())):
            raise ValueError(f'check trace and output: {run}')
        print(dataset, v, meta['trace'], flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('timing', 'flatwall', 'maths', 'output'):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    output = args.output.resolve()
    if Path.cwd() in (output, *output.parents):
        parser.error('output must be external')
    output.mkdir()
    for dataset in EXTERNAL:
        inspect(args.timing, args.maths if dataset == MATHS else args.flatwall, output, dataset)
