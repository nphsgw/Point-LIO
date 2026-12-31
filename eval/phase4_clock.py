"""Phase 4 scheduling, host monitoring and paired summaries (Python 3.12)."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import random
import re
import shutil
import statistics
import struct
import subprocess
import time

ORDER = 'ABC CBA BCA ACB CAB BAC ABC BCA CAB CBA'.split()
METRICS = ('frame_ms_p50', 'frame_ms_p95', 'frame_ms_p99', 'max_rss_kib', 'cpu_percent')
CPU = Path('/sys/devices/system/cpu')


MATHS = 'ncd-maths-hard'
EXTERNAL = [f'glim-flatwall-{i:02}' for i in range(1, 9)] + [MATHS]
MATHS_CONFIG = '2b902e25780ebefc0cf97a60b2457d6f06d241cddae11530c26eeaa46a0c102b'
CPP_PATCH = 'b006b49863483ca6b46addc9fd43a099d77409643191c59e97103164af8c0134'
RUST_PATCH = '3b2f61b0062db0b98eda28976ffb53b2cd973eb674cc5a0664c9b5768bede987'
AVIA_CONFIG = '83c80ba78dec4110e41f40876060a855d2ad47d1ac0dbe5760a4d330c6c1731e'


def select_input(a):
    if a.action == 'external':
        a.sensor = 'ouster-nc-quad-easy' if a.dataset == MATHS else 'avia-quick-shack'
        a.config = MATHS if a.dataset == MATHS else a.sensor
        return Path('phase4-4d6d13b') / (a.dataset + '.plin')
    a.config = a.sensor
    return Path(a.sensor + '.plin')


def schedule(mode, variants='ABC'):
    if variants == 'CD':
        orders = ['CD', 'DC'] * 5
    elif variants == 'ABC':
        orders = ORDER
    else:
        raise ValueError('unknown comparison')
    for group, order in enumerate([variants] + (orders[:1] if mode == 'pilot' else orders)):
        for variant in order:
            yield group, variant


def quantile(ordered, p):
    x = (len(ordered) - 1) * p
    i = int(x)
    return ordered[i] + (ordered[math.ceil(x)] - ordered[i]) * (x - i)


def stats(series, draws=None):
    values = [v for v in series if v is not None]
    result = dict(values=series, n=len(values), median=None, sd=None, min=None, max=None)
    if values:
        result.update(median=statistics.median(values), min=min(values), max=max(values))
    if len(values) > 1:
        result['sd'] = statistics.stdev(values)
    if draws is not None:
        result['interval'] = None
        if len(values) == 10:
            samples = sorted(statistics.median(values[i] for i in draw) for draw in draws)
            result['interval'] = [quantile(samples, p) for p in (.025, .975)]
    return result


def summarize(rows, variants='ABC'):
    data = {}
    attempts = {v: dict(started=0, divergent=0, unknown=0, not_started=0) for v in variants}
    for row in rows:
        g, v = row['group'], row['variant']
        if not g:
            continue
        if (g, v) in data or not 1 <= g <= 10:
            raise ValueError('invalid or duplicate group')
        data[g, v] = row
        if row.get('outcome') in ('unknown', 'invalid_odometry'):
            attempts[v]['unknown'] += 1
        if not row['started']:
            attempts[v]['not_started'] += 1
        if row['started']:
            attempts[v]['started'] += 1
            attempts[v]['divergent'] += int(row['divergent'])
    complete = [g for g in range(1, 11)
                if all(data.get((g, v), {}).get('status') == 'ok' for v in variants)]
    rng = random.Random(20261231)
    draws = [[rng.randrange(10) for _ in range(10)] for _ in range(10000)]
    report = dict(attempts=attempts, groups=complete, python=platform.python_version(),
                  internal_state='unobserved', missing=[])
    for key in METRICS:
        by_variant = {}
        for v in variants:
            series = []
            for g in complete:
                x = data[g, v]['metrics'].get(key)
                if x is None or not math.isfinite(x):
                    report['missing'].append([g, v, key, 'absent or nonfinite'])
                    x = None
                series.append(x)
            by_variant[v] = series
        result = {v: stats(xs) for v, xs in by_variant.items()}
        for before, after in zip(variants, variants[1:]):
            pairs = list(zip(by_variant[before], by_variant[after]))
            name = after + '/' + before
            for g, (x, _) in zip(complete, pairs):
                if x == 0:
                    report['missing'].append([g, name, key, 'zero denominator'])
            result[name] = stats([y/x if x and y is not None else None for x, y in pairs], draws)
            if key == 'cpu_percent':
                result[after+'-'+before] = stats([y-x if None not in (x, y) else None
                                                  for x, y in pairs])
        report[key] = result
    return report


def read(path):
    try:
        return path.read_text().strip()
    except OSError:
        return None


def controls(cpu):
    core = CPU / f'cpu{cpu}'
    policy = core / 'cpufreq'
    return dict(low=int((policy / 'scaling_min_freq').read_text()),
                high=int((policy / 'scaling_max_freq').read_text()),
                governor=(policy / 'scaling_governor').read_text().strip(),
                driver=(policy / 'scaling_driver').read_text().strip(),
                boost=(policy / 'boost').read_text().strip(),
                preference=read(policy / 'energy_performance_preference'),
                siblings=(core / 'topology/thread_siblings_list').read_text().strip(),
                power={p.parent.name: p.read_text().strip()
                       for p in Path('/sys/class/power_supply').glob('*/online')} or None)


def check(mode, initial, current):
    if initial != current or (mode == 'fixed' and current['low'] != current['high']):
        raise ValueError(f'invalid CPU policy: {current}')


def jumped(path):
    if path.suffix == '.bin':
        points = [r[2:5] for r in struct.iter_unpack('<II7d36d', path.read_bytes())]
    else:
        points = [list(map(float, line.split()[1:4])) for line in path.read_text().splitlines()]
    return any(math.dist(a, b) > 10 for a, b in zip(points, points[1:]))


def sample(cpu, siblings, temp):
    counters = {}
    for line in Path('/proc/stat').read_text().splitlines():
        label, *fields = line.split()
        if label in siblings:
            vals = list(map(int, fields[:8]))
            counters[label] = [sum(vals), vals[3] + vals[4]]
    return dict(time_ns=time.time_ns(), ticks_total_idle=counters,
                khz=read(CPU / f'cpu{cpu}/cpufreq/scaling_cur_freq'),
                temp_mC=read(temp) if temp else None, loadavg=read(Path('/proc/loadavg')))


def dump(path, obj):
    path.write_text(json.dumps(obj, allow_nan=False, sort_keys=True) + '\n')


def command(a, run, v, group, initial):
    args = ['docker', 'run', '--rm', '--network', 'none', '--user', f'{os.getuid()}:{os.getgid()}',
            '--cpuset-cpus', str(a.cpu), '-e', 'OMP_NUM_THREADS=1',
            '-v', f'{a.input}:/input:ro', '-v', f'{a.root/v}:/binset:ro', '-v', f'{run}:/out',
            '-v', f'{Path(__file__).resolve().with_name("profile_offline.py")}:/profile.py:ro',
            a.image, 'bash', '-ec', '. /opt/ros/noetic/setup.sh; . /ws/devel/setup.sh; "$@"; exit $?', '_']
    config = '/binset/config/' + a.config + '.yaml'
    if not group:
        return args + ['/binset/baseline'] + ([a.sensor, 'off', '0'] if v in ('C', 'D') else
                 ['/input', config, '/out', '--dump-params', '/out/params.txt'])
    return args + ['python3', '-B', '/profile.py', 'measure', '/binset/timed', '/input',
                   config, '/out', '--mode', a.mode, '--min-khz', str(initial['low']),
                   '--max-khz', str(initial['high']), '--track-child'] + (
                       ['--rust-sensor', a.sensor] if v in ('C', 'D') else [])


def cpu_ids(text):
    ids = set()
    for part in text.split(','):
        low, _, high = part.partition('-')
        ids.update(range(int(low), int(high or low)+1))
    return ids


def recover(run, row):
    if not row['group']:
        return
    row['started'] = (run/'child.started').exists()
    row['divergent'] = False
    code = read(run/'child.exit')
    row['child_exit'] = int(code) if code else None
    if not row['started']:
        row['outcome'] = 'not_started'
    elif not code:
        row['outcome'] = 'unknown'
    elif int(code):
        row.update(outcome='abnormal_exit', divergent=True)
    else:
        try:
            row.update(outcome='finished', divergent=jumped(run/'odom.bin'))
        except (OSError, struct.error):
            row['outcome'] = 'invalid_odometry'


def monitor_summary(path):
    samples = []
    for line in (read(path) or '').splitlines():
        try:
            samples.append(json.loads(line))
        except json.JSONDecodeError:
            samples.append({})
    report = dict(samples=len(samples), busy_percent={})
    for key in ('khz', 'temp_mC', 'loadavg'):
        values = [float(str(s[key]).split()[0]) for s in samples if s.get(key) is not None]
        report[key] = dict(median=statistics.median(values) if values else None,
                           missing=len(samples)-len(values))
    ticks = [s.get('ticks_total_idle', {}) for s in samples]
    if ticks:
        for cpu, (total, idle) in ticks[0].items():
            end, wait = ticks[-1].get(cpu, (total, idle))
            report['busy_percent'][cpu] = (100*(1-(wait-idle)/(end-total))
                                           if end > total else None)
    return report


def flags(v, log):
    rust = v == 'C'
    lines = [line for line in log.splitlines() if ('rustc --crate-name' in line if rust else
             '/usr/bin/c++ ' in line and ' -c ' in line)]
    expected = 'opt-level=3' if rust else '-O3'
    if len(lines) != {'A': 12, 'B': 13, 'C': 8}[v]:
        raise ValueError('incomplete compilation log: '+v)
    for line in lines:
        levels = [f for f in line.split() if f.startswith(('opt-level=', '-O'))]
        if levels != [expected] or any(f in line for f in ('-march=native', 'target-cpu=native',
                                                          '-ffast-math', '-Ofast')):
            raise ValueError('unexpected compilation flags: '+v)
    return dict(optimization=expected, native=False, fast_math=False, commands=len(lines))


def verify_build(folder, v, image, dataset=None, revision=None):
    names = []
    for line in (folder/'build.sha256').read_bytes().decode('ascii').split('\n'):
        if not line:
            continue
        match = re.fullmatch(r'[a-f0-9]{64}  ([a-zA-Z0-9_./-]+)', line)
        if not match:
            raise ValueError('malformed build manifest: '+v)
        names.append(match[1])
    required = {'baseline', 'timed', 'build.log', 'build.meta', 'instrumentation.patch'}
    if dataset == MATHS:
        required.update({'config/ncd-maths-hard.yaml', 'calibration.patch'})
    else:
        required.update({'config/avia-quick-shack.yaml', 'config/ouster-nc-quad-easy.yaml'})
    if set(names) != required or len(names) != len(required):
        raise ValueError('unexpected build manifest: '+v)
    subprocess.run(['sha256sum', '--strict', '-c', 'build.sha256'], cwd=folder, check=True)
    if v == 'D' and not re.fullmatch('[a-f0-9]{40}', revision or ''):
        raise ValueError('missing D commit')
    tag = revision if v == 'D' else v+'-v1'
    rev = subprocess.check_output(['git', 'rev-parse', tag+'^{commit}'], text=True).strip()
    expected = f'tag={tag}\ncommit={rev}\nimage={image}\n'
    if dataset:
        checks = {'config/avia-quick-shack.yaml': AVIA_CONFIG}
        if dataset == MATHS:
            expected += f'dataset={MATHS}\n'
            checks = {'config/ncd-maths-hard.yaml': MATHS_CONFIG,
                      'calibration.patch': RUST_PATCH if v in ('C', 'D') else CPP_PATCH}
        for name, digest in checks.items():
            if hashlib.sha256((folder/name).read_bytes()).hexdigest() != digest:
                raise ValueError(f'unexpected {name}: {v}')
    if (folder/'build.meta').read_text() != expected:
        raise ValueError(f'unexpected build: {tag}')
    return flags('C' if v == 'D' else v, (folder/'build.log').read_text())


def execute(a, initial, temp, group, variant, position):
    run = a.out / f'{variant}-{group}'
    run.mkdir()
    meta = run.with_suffix('.meta.txt')
    cmd = command(a, run, variant, group, initial)
    row = dict(group=group, variant=variant, position=position, mode=a.mode, command=cmd,
               environment='environment.json', monitor=run.name+'.jsonl', status='failed',
               started=False, divergent=False, start_ns=time.time_ns(), exit=None)
    dump(meta, row)
    try:
        row['before'] = controls(a.cpu)
        check(a.mode, initial, row['before'])
        siblings = {'cpu'+n for n in map(str, cpu_ids(initial['siblings']))}
        with run.with_suffix('.log').open('wb') as log, run.with_suffix('.jsonl').open('w') as trace:
            with subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT) as proc:
                while True:
                    print(json.dumps(sample(a.cpu, siblings, temp)), file=trace, flush=True)
                    try:
                        row['exit'] = proc.wait(timeout=1)
                        break
                    except subprocess.TimeoutExpired:
                        pass
                print(json.dumps(sample(a.cpu, siblings, temp)), file=trace)
        row['end_ns'] = time.time_ns()
        recover(run, row)
        row['after'] = controls(a.cpu)
        check(a.mode, initial, row['after'])
        if group and getattr(a, 'dataset', None) and row['outcome'] == 'abnormal_exit':
            # Preserve the failed attempt, finish the fixed schedule without retries.
            row['error'] = f"estimator exited {row['child_exit']}"
            print(run.name, row['error'], flush=True)
            return
        if row['exit'] or (group and row['outcome'] != 'finished'):
            raise RuntimeError(f'failed execution: {run}')
        if group:
            row['metrics'] = json.loads((run / 'performance.json').read_text())
            files = ['traj.tum', 'odom.bin', 'cloud.bin', 'cloud_frames.txt']
            if variant not in ('C', 'D'):
                files.append('params.txt')
            for file in files:
                if subprocess.call(['cmp', a.out / f'{variant}-0' / file, run / file]):
                    row['status'] = 'mismatch'
                    raise ValueError(f'output mismatch: {file}')
        row['status'] = 'ok'
    except BaseException as exc:
        row['error'] = repr(exc)
        raise
    finally:
        recover(run, row)
        row.setdefault('end_ns', time.time_ns())
        dump(meta, row)
    print(run.name, 'OK', flush=True)


def check_outputs(out, save=False):
    hashes = {}
    for v in 'CD':
        hashes[v] = {}
        for name in ('traj.tum', 'odom.bin', 'cloud.bin', 'cloud_frames.txt'):
            path = out/(v+'-0')/name
            if path.is_file():
                with path.open('rb') as fp:
                    hashes[v][name] = hashlib.file_digest(fp, 'sha256').hexdigest()
    record = out/'outputs.json'
    if save:
        dump(record, hashes)
    return (len(hashes['C']) == 4 and hashes['C'] == hashes['D']
            and record.is_file() and hashes == json.loads(record.read_text()))


def replay(out):
    env = json.loads((out / 'environment.json').read_text())
    rows = []
    variants = env.get('variants', 'ABC')
    absent = []
    for g, v in schedule(env['mode'], variants):
        path = out / f'{v}-{g}.meta.txt'
        if path.exists():
            row = json.loads(path.read_text())
            if (row['group'], row['variant'], row['mode']) != (g, v, env['mode']):
                raise ValueError(f'inconsistent run: {path}')
            recover(out / f'{v}-{g}', row)
            if g and row['outcome'] != 'finished':
                row['status'] = 'failed'
            rows.append(row)
        else:
            absent.append([g, v])
    if variants == 'CD':
        matched = check_outputs(out)
        if not matched:
            for row in rows:
                row['status'] = 'unverified'
    report = summarize(rows, variants)
    if variants == 'CD':
        report.update(outputs_match=matched, missing_runs=absent, scheduled_complete=not absent)
    sequence = []
    ratios = [b+'/'+a for a, b in zip(variants, variants[1:])]
    for r in rows:
        group = r['group']
        entry = {k: r.get(k) for k in ('group', 'variant', 'position', 'status', 'outcome',
                                       'monitor', 'divergent', 'error')}
        entry['monitor_summary'] = monitor_summary(out / r['monitor'])
        if group in report['groups']:
            i = report['groups'].index(group)
            entry['ratios'] = {k: {pair: report[k][pair]['values'][i] for pair in ratios}
                               for k in METRICS}
        sequence.append(entry)
    if 'dataset' in env:
        report.update(dataset=env['dataset'], config=env['config'],
                      scheduled_complete=len(rows) == len(list(schedule(env['mode'], variants))))
    return dict(mode=env['mode'], sensor=env['sensor'], sequence=sequence, **report)


def preflight(a):
    a.image = 'sha256:1aec8ce20e45bf85982dc8fd4cbd90e45ee8c58f65d61b6a07f5b6813d79ddb5'
    base = Path.home() / 'data/slamrun-input'
    relative = select_input(a)
    a.input = base / relative
    a.root = a.root.resolve(strict=True)
    lines = Path('eval/phase4.sha256').read_text().splitlines()
    [entry] = [s for s in lines if s.endswith('  '+str(relative))]
    subprocess.run(['sha256sum', '--strict', '-c', '-'], cwd=base, input=entry+'\n',
                   text=True, check=True)
    variants = getattr(a, 'variants', 'ABC')
    a.flags = {}
    for v in variants:
        folder = a.root / v
        a.flags[v] = verify_build(folder, v, a.image, getattr(a, 'dataset', None),
                                  getattr(a, 'revision', None))
        config = Path('config') / (a.config+'.yaml')
        if variants == 'CD' and a.action == 'run':
            expected = {'avia-quick-shack': AVIA_CONFIG,
                        'ouster-nc-quad-easy': '4ce3eca9ebf9fb1115882c710cdd3b472331ff25007ccf304c073a55ac642026'}
            if hashlib.sha256((folder/config).read_bytes()).hexdigest() != expected[a.sensor]:
                raise ValueError('unexpected development config')
        if (folder / config).read_bytes() != (a.root / variants[0] / config).read_bytes():
            raise ValueError(f'configuration mismatch: {v}')
    (a.out/'cpu.txt').write_bytes(subprocess.check_output(['lscpu']))
    return entry.split()[0]


def main():
    parser = argparse.ArgumentParser()
    sub = parser.add_subparsers(dest='action', required=True)
    sub.add_parser('summary').add_argument('out', type=Path)
    for action in ('run', 'external'):
        run = sub.add_parser(action)
        run.add_argument('cpu', type=int)
        run.add_argument('root', type=Path)
        if action == 'external':
            run.add_argument('dataset', choices=EXTERNAL)
        else:
            run.add_argument('sensor', choices=['avia-quick-shack', 'ouster-nc-quad-easy'])
        run.add_argument('out', type=Path)
        modes = ['fixed', 'variable', 'pilot']
        run.add_argument('mode', choices=modes + (['check'] if action == 'external' else []))
    a = parser.parse_args()
    if a.action == 'summary':
        print(json.dumps(replay(a.out), sort_keys=True, allow_nan=False))
        return
    run_comparison(a)


def run_comparison(a):
    variants = getattr(a, 'variants', 'ABC')
    select_input(a)
    a.out = a.out.resolve()
    if Path.cwd() in (a.out, *a.out.parents) or a.out.exists():
        raise ValueError('expected a new external output directory')
    a.out.mkdir()
    info = dict(sensor=a.sensor, cpu=a.cpu, mode=a.mode, status='checking')
    if a.action == 'external':
        info.update(dataset=a.dataset, config=a.config, free_bytes=shutil.disk_usage(a.out).free)
    try:
        initial = controls(a.cpu)
        info['controls'] = initial
        check(a.mode, initial, initial)
        input_hash = preflight(a)
        if a.action == 'external' or variants == 'CD':
            info.update(input_sha256=input_hash, image=a.image)
            if a.cpu not in os.sched_getaffinity(0):
                raise ValueError('selected CPU unavailable')
            actual = subprocess.check_output(
                ['docker', 'image', 'inspect', a.image, '--format', '{{.Id}}'], text=True)
            if actual.strip() != a.image:
                raise ValueError('unexpected Docker image')
        available = os.sched_getaffinity(0) - cpu_ids(initial['siblings'])
        if not available:
            raise ValueError('no separate CPU available for monitoring')
        monitor = min(available)
        os.sched_setaffinity(0, {monitor})
        info.update(status='ok', monitor_cpu=monitor)
    except BaseException as exc:
        info.update(status='failed', reason=repr(exc))
        raise
    finally:
        dump(a.out / 'preflight.json', info)
    temp = next((p for p in Path('/sys/class/hwmon').glob('hwmon*/temp*_input')
                 if read(p.parent/'name') == 'k10temp' and
                 read(p.with_name(p.name.replace('_input', '_label'))) == 'Tctl'), None)
    env = dict(mode=a.mode, cpu=a.cpu, monitor_cpu=monitor, policy=initial, sensor=a.sensor,
               temp_sensor=str(temp) if temp else None, temp_label='k10temp/Tctl',
               image=a.image, python=platform.python_version(), host=platform.uname(),
               input_sha256=input_hash, flags=a.flags,
               builds={v: [(a.root/v/file).read_text() for file in ('build.meta', 'build.sha256')]
                       for v in variants},
               source=subprocess.check_output(['git', 'rev-parse', 'HEAD'], text=True).strip(),
               scripts={str(p): hashlib.sha256(p.read_bytes()).hexdigest()
                        for p in map(Path, ('eval/phase4_clock.py', 'eval/profile_offline.py',
                                            'eval/run_phase4_profile.sh'))})
    if a.action == 'external':
        env.update(dataset=a.dataset, config=a.config, free_bytes=info['free_bytes'])
    if variants == 'CD':
        env.update(variants=variants, revision=a.revision)
        env['scripts']['eval/phase5.py'] = hashlib.sha256(Path('eval/phase5.py').read_bytes()).hexdigest()
        env['config_sha256'] = hashlib.sha256(
            (a.root/'C'/'config'/(a.config+'.yaml')).read_bytes()).hexdigest()
    dump(a.out / 'environment.json', env)
    if a.mode == 'check':
        return
    try:
        for i, (g, v) in enumerate(schedule(a.mode, variants)):
            execute(a, initial, temp, g, v, i % len(variants) + 1)
            if variants == 'CD' and not g and v == 'D' and not check_outputs(a.out, save=True):
                raise ValueError('C/D baseline output mismatch')
    finally:
        dump(a.out / 'summary.json', replay(a.out))


if __name__ == '__main__':
    main()
