"""Development-only native experiments. Every stage has a fresh output directory."""
import argparse
import json
import math
import os
from pathlib import Path
import platform
import random
import re
import shutil
from statistics import median
import struct
import subprocess as sp
import time
from types import SimpleNamespace

import phase4_clock as clock
from native_build import check_flags, CONFIG, D, HOST, IMAGE, external, hashes, sha, validate, verify_variant
from profile_offline import frame_summary

# Match the fixed Python 3.8 parent's fork/exec. With vfork the Python
# interpreter's RSS can dominate RUSAGE_CHILDREN for small Avia runs.
PARENT = ['python3','-S','-B','-c',
          'import subprocess,sys; subprocess._USE_VFORK=False; '
          'sys.path.insert(0,"eval"); import profile_offline; profile_offline.main()']
FILES = ('traj.tum', 'odom.bin', 'cloud.bin', 'cloud_frames.txt')
KEYS = ('wall_s', *clock.METRICS)
DATA = Path.home()/'data/slamrun-input'


def load(path):
    return json.loads(path.read_text())


def orders(variants):
    rows = [variants[i:] + variants[:i] for i in range(len(variants))]
    return rows + [row[::-1] for row in rows]


def check_order(actual, expected):
    if actual != expected:
        raise ValueError('invalid order or incomplete series')


def outputs(folder):
    return hashes(folder, FILES)


def compare(folder, expected):
    for name, digest in expected.items():
        if sha(folder/name) != digest:
            raise ValueError(f'output mismatch: {folder/name}')


def monitor(path, start=None, end=None):
    times = []
    for line in path.read_text().splitlines():
        sample = json.loads(line)
        ticks = sample.get('ticks_total_idle',{})
        if set(ticks) != {'cpu2','cpu14'} or not all(
                len(pair)==2 and all(type(n) is int and n>=0 for n in pair) for pair in ticks.values()):
            raise ValueError('missing CPU counter')
        for key in ('khz','temp_mC','loadavg'):
            if not math.isfinite(float(str(sample.get(key)).split()[0])):
                raise ValueError('missing sensor')
        times.append(sample['time_ns'])
    if (len(times)<2 or any(not 0<b-a<1.8e9 for a,b in zip(times,times[1:]))
            or start is not None and not (0<=times[0]-start<1.8e9 and 0<=end-times[-1]<1.8e9)):
        raise ValueError('incomplete trial monitoring')
    report = clock.monitor_summary(path)
    if (report['samples'] < 2 or any(report[k]['missing'] for k in ('khz','temp_mC','loadavg'))
            or set(report['busy_percent']) != {'cpu2','cpu14'}
            or None in report['busy_percent'].values()):
        raise ValueError(f'missing monitor data: {path}')
    return report


def choose(ratios):
    if len(ratios) != len(CONFIG) or any(set(row) != set(HOST) for row in ratios):
        raise ValueError('incomplete development series')
    return min(('N','L','T','TL'), key=lambda v: max(row[v] for row in ratios))


def interval(wall):
    rng = random.Random(20261231)
    samples = sorted(median(rng.choices(wall, k=10)) for _ in range(10000))
    return [clock.quantile(samples,p) for p in (.025,.975)]


def accept(wall, p95, rss):
    return (all(len(seq) == 10 and all(math.isfinite(x) and x>0 for x in seq)
                for seq in (wall,p95,rss)) and median(wall) <= .95 and interval(wall)[1] < 1
            and max(median(wall[::2]), median(wall[1::2])) < 1
            and max(median(p95),median(rss)) <= 1.05)


def dataset(name):
    a = SimpleNamespace(action='external' if name in clock.EXTERNAL else 'run',
                        dataset=name, sensor=name)
    a.input = DATA/clock.select_input(a)
    return a


def command(root, sensor, variant, timed, out, policy):
    folder = root/('P' if variant == 'H' else variant)
    a = dataset(sensor)
    data, sensor = a.input, a.sensor
    if variant in ('D0','P'):
        a.cpu, a.root, a.image, a.mode = 2, root, IMAGE, 'variable'
        # D selects the Rust CLI. Only the directory of the mounted executables differs.
        cmd = clock.command(a, out, 'D', int(timed), policy)
        cmd[cmd.index(f'{root}/D:/binset:ro')] = f'{folder}:/binset:ro'
        return cmd
    cmd = ['taskset','-c','2','env','-i','PATH=/usr/bin:/bin','OMP_NUM_THREADS=1',
           f'NATIVE_INPUT={data}',f'NATIVE_OUTPUT={out}']
    if timed:
        return cmd + PARENT + ['measure',str(folder/'timed'),
                      str(data),str(root/'D0/config'/(a.config+'.yaml')),str(out),'--mode','variable',
                      '--min-khz',str(policy['low']),'--max-khz',str(policy['high']),
                      '--rust-sensor',sensor,'--track-child']
    return cmd + [str(folder/'baseline'),sensor,'off','0']


def measure(root, stage, sensor, v, group, pos, policy, temp):
    out = stage/f'{group}-{v}'
    if not group or v in ('D0','P'):
        out.mkdir()
    cmd = command(root,sensor,v,bool(group),out,policy)
    trace = out.with_suffix('.jsonl')
    meta = out.with_suffix('.json')
    row = dict(variant=v, sensor=sensor, group=group, pos=pos, command=cmd,
               start=time.time_ns(), before=clock.controls(2))
    clock.dump(meta,row)
    clock.check('variable',policy,row['before'])
    with out.with_suffix('.log').open('wb') as log, trace.open('x') as monitor_log:
        with sp.Popen(cmd, stdout=log, stderr=sp.STDOUT) as proc:
            while True:
                print(json.dumps(clock.sample(2,{'cpu2','cpu14'},temp)),file=monitor_log,flush=True)
                if proc.poll() is not None:
                    break
                try:
                    proc.wait(timeout=1)
                except sp.TimeoutExpired:
                    pass
    row.update(end=time.time_ns(), exit=proc.returncode, after=clock.controls(2))
    clock.dump(meta,row)
    clock.check('variable',policy,row['after'])
    proc_code = row['exit']
    if proc_code:
        raise RuntimeError(f'{out}: exit {proc_code}')
    row['monitor'] = monitor(trace)
    row['hashes'] = outputs(out)
    clock.dump(meta,row)
    print(out, flush=True)


def validate_reference(folder):
    """Check the reference itself before relying on byte identity for other runs."""
    poses = (folder/'traj.tum').read_text().splitlines()
    frames = (folder/'cloud_frames.txt').read_text().splitlines()
    if not poses or len(poses) != len(frames):
        raise ValueError('missing output frame')
    points = 0
    for pose, frame in zip(poses,frames):
        fields = pose.split()
        if len(fields) != 8 or not all(map(math.isfinite,map(float,fields))):
            raise ValueError('invalid pose')
        sec, ns, count = map(int,frame.split())
        if sec < 0 or not 0 <= ns < 10**9 or count < 0:
            raise ValueError('invalid point count or timestamp')
        points += count
    cloud = folder/'cloud.bin'
    if not points or cloud.stat().st_size != points*32:
        raise ValueError('point count mismatch')
    with cloud.open('rb') as f:
        while chunk := f.read(1<<20):
            if not all(map(math.isfinite,memoryview(chunk).cast('f'))):
                raise ValueError('nonfinite point')
    return dict(poses=len(poses),points=points)


def verify_row(root, stage, sensor, v, group, pos, policy, expected):
    out = stage/f'{group}-{v}'
    row = load(out.with_suffix('.json'))
    if ([row[k] for k in ('variant','sensor','group','pos','exit')] != [v,sensor,group,pos,0]
            or row['before'] != policy or row['after'] != policy or row['hashes'] != expected
            or row['command'] != command(root,sensor,v,bool(group),out,policy)
            or monitor(out.with_suffix('.jsonl'),row['start'],row['end']) != row['monitor']):
        raise ValueError(f'bad trial: {out}')
    compare(out,expected)
    odom = (out/'odom.bin').read_bytes()
    count = len((out/'traj.tum').read_text().splitlines())
    if (not count or len(odom) != 352*count or clock.jumped(out/'odom.bin')
            or not all(math.isfinite(x) for r in struct.iter_unpack('<II7d36d',odom) for x in r)):
        raise ValueError(f'invalid odometry: {out}')
    if group:
        clock.recover(out,row)
        metrics = load(out/'performance.json')
        logged = json.loads(out.with_suffix('.log').read_text().splitlines()[-1])
        if (metrics != logged or metrics['mode'] != 'variable'
                or (metrics['min_khz'],metrics['max_khz']) != (policy['low'],policy['high'])):
            raise ValueError('performance record does not match trial log')
        frames = frame_summary(out/'profile-frames.tsv',count)
        if (row['outcome'] != 'finished' or any(metrics[k]!=x for k,x in frames.items())
                or not all(math.isfinite(metrics[k]) and metrics[k]>0 for k in KEYS)):
            raise ValueError(f'invalid measurement: {out}')
        row['metrics'] = metrics
    return row


def identities(paths):
    # Exclude atime: reads are expected. Include ctime to detect an in-place
    # overwrite even when a writer restores the previous mtime and size.
    result = {}
    for name in paths:
        p = Path(name)
        stat = p.stat()
        result[str(p)] = [stat.st_dev,stat.st_ino,stat.st_size,stat.st_mtime_ns,stat.st_ctime_ns]
    return result


def check_files(fixed):
    if not fixed or identities(fixed) != fixed:
        raise ValueError('experiment files changed after preflight')


def guarded_measure(fixed, *args):
    check_files(fixed)
    try:
        measure(*args)
    finally:
        check_files(fixed)


def series(root, folder, sensor, variants, sequence, policy, temp, reference, replay=False, fixed=None):
    if not replay:
        folder.mkdir()
    schedule = [variants, *sequence]
    result = []
    counts = None
    observed = []
    for group, order in enumerate(schedule):
        for pos, v in enumerate(order):
            if not replay:
                guarded_measure(fixed,root,folder,sensor,v,group,pos,policy,temp)
            if reference is None:
                counts = validate_reference(folder/'0-D0')
                reference = outputs(folder/'0-D0')
            row = verify_row(root,folder,sensor,v,group,pos,policy,reference)
            if counts is not None:
                row['counts'] = counts
            result.append(row)
            observed.append((group,v))
    check_order([(r['group'],r['variant']) for r in sorted(result,key=lambda r:r['start'])],observed)
    return result


def ratio(rows, v, ref):
    trials = {(r['group'],r['variant']):r['metrics'] for r in rows if r['group']}
    groups = sorted({g for g,_ in trials})
    return {key:[trials[g,v][key]/trials[g,ref][key] for g in groups] for key in KEYS}


def linkers(files):
    comments = {str(p):sp.check_output(['readelf','-p','.comment',p],text=True)
                for p in files if p.name in ('baseline','timed')}
    if not all('Linker: LLD' in text for text in comments.values()):
        raise ValueError('unidentified linker')
    return comments


def preflight(root):
    files = [root/'builds.json', Path('eval/profile_offline.py'),Path('eval/phase4.sha256')]
    for sensor in CONFIG:
        files.extend([DATA/(sensor+'.plin'),root/'D0/config'/(sensor+'.yaml')])
    for variant in ('D0','P',*HOST):
        files.extend(root/variant/k for k in ('baseline','timed','build.log'))
    fixed = identities(files)
    builds = load(root/'builds.json')
    if set(builds) != {'D0','P',*HOST}:
        raise ValueError('missing build')
    clock.verify_build(root/'D0','D',IMAGE,None,D)
    for v,manifest in builds.items():
        verify_variant(root/v,v,manifest)
        if v!='D0':
            check_flags(v,(root/v/'build.log').read_text())
    data = {s:validate(s, DATA/(s+'.plin'), root/'D0/config'/(s+'.yaml')) for s in CONFIG}
    policy = clock.controls(2)
    if clock.cpu_ids(policy['siblings']) != {2,14} or not {0,2} <= os.sched_getaffinity(0):
        raise ValueError('unexpected CPU topology')
    comments = linkers(files)
    cargo = sp.check_output(['docker','run','--rm','--network','none',IMAGE,'cargo','-V'],text=True)
    check_files(fixed)
    return dict(files=fixed, linker=comments, docker_cargo=cargo,
                libraries=libraries(root),inputs=data, configs=CONFIG, builds=builds, controls=policy,
                kernel=platform.uname().release, os=Path('/etc/os-release').read_text(),
                cpu=sp.check_output(['env','LC_ALL=C','lscpu'],text=True).split('CPU(s) scaling MHz')[0],
                flags=next(s for s in Path('/proc/cpuinfo').read_text().splitlines() if s.startswith('flags')),
                libc=os.confstr('CS_GNU_LIBC_VERSION'), image=IMAGE, commit=D,
                scripts=hashes(Path('eval'),['native_perf.py','profile_offline.py','phase4_clock.py']))


def libraries(root, variants=('D0','P','H',*HOST)):
    result = {}
    for v in variants:
        for kind in ('baseline','timed'):
            key = v+'-'+kind
            if v in ('D0','P'):
                cmd = ['docker','run','--rm','--network','none','--user',f'{os.getuid()}:{os.getgid()}',
                       '-v',f'{root/v}:/binset:ro',IMAGE,'bash','-ec',
                       '. /opt/ros/noetic/setup.sh; . /ws/devel/setup.sh; ldd /binset/'+kind]
            else:
                cmd = ['env','-i','PATH=/usr/bin:/bin','ldd',root/('P' if v=='H' else v)/kind]
            p = sp.run(cmd,capture_output=True,text=True)
            lines = re.sub(r' \(0x[0-9a-f]+\)', '', p.stdout+p.stderr)
            if v=='H' and 'not found' in lines:
                result[key] = dict(unavailable=lines)
                continue
            if p.returncode or 'not found' in lines or 'libm.so' not in lines:
                raise ValueError('cannot resolve libraries: '+lines)
            # The pinned image identifies the container files. Host paths are mutable.
            result[key] = dict(resolved=lines)
            if v not in ('D0','P'):
                result[key]['files'] = {t:sha(Path(t)) for t in lines.split() if t.startswith('/')}
    return result


def run(root, mode, replay=False, env=None):
    folder = root/mode
    if not replay:
        folder.mkdir()
    if env is None:
        env = preflight(root)
        os.sched_setaffinity(0,{0})
    policy = env['controls']
    temp = next(p for p in Path('/sys/class/hwmon').glob('hwmon*/temp*_input')
                if clock.read(p.parent/'name') == 'k10temp' and
                clock.read(p.with_name(p.name.replace('_input','_label'))) == 'Tctl')
    env['H'] = not any('unavailable' in env['libraries']['H-'+k] for k in ('baseline','timed'))
    if replay and env != load(folder/'environment.json'):
        raise ValueError('experiment environment changed')
    if not replay:
        clock.dump(folder/'environment.json',env)
    if mode != 'pilot':
        if mode=='confirm':
            selected = run(root,'explore',True,env)['selected']
            pilot = load(root/'pilot/result.json')
        else:
            pilot = run(root,'pilot',True,env)
        if not replay and shutil.disk_usage(root).free < pilot['estimate'][mode]['bytes']:
            raise ValueError('insufficient space')
    environments = ('D0','P','H','N') if env['H'] else ('D0','P','N')
    report = {}
    scores = []
    size = duration = 0
    for sensor in CONFIG:
        dest = folder/sensor
        if not replay:
            dest.mkdir()
        ref = None if mode=='pilot' else pilot[sensor]['reference']
        def collect(label, variants, schedule):
            return series(root,dest/label,sensor,variants,schedule,policy,temp,ref,replay,env['files'])
        if mode=='pilot':
            variants = environments + HOST[1:]
            rows = collect('pilot',variants,[variants])
            size += max(sum(p.stat().st_blocks*512 for p in (dest/'pilot'/f'1-{v}').iterdir()) +
                        sum(p.stat().st_blocks*512 for p in (dest/'pilot').glob(f'1-{v}.*'))
                        for v in variants)
            duration += max(r['end']-r['start'] for r in rows)/1e9
            report[sensor] = dict(reference=rows[0]['hashes'],rows=rows)
        elif mode=='explore':
            first = collect('environment',environments,orders(environments))
            second = collect('optimization',HOST,orders(HOST))
            comparisons = {f'{v}/{u}':ratio(first,v,u) for u,v in zip(environments,environments[1:])}
            comparisons.update({f'{v}/N':ratio(second,v,'N') for v in HOST})
            comparisons.update({f'TL/{v}':ratio(second,'TL',v) for v in ('T','L')})
            scores.append({v:median(comparisons[v+'/N']['wall_s']) for v in HOST})
            report[sensor] = dict(ratios=comparisons,rows=first+second)
        else:
            v = selected
            if v not in HOST:
                raise ValueError('invalid candidate')
            pair = ('D0',v)
            rows = collect('confirm',pair,[pair,pair[::-1]]*5)
            ratios = ratio(rows,v,'D0')
            wall = ratios['wall_s']
            report[sensor] = dict(candidate=v,rows=rows,ratios=ratios,interval=interval(wall),
                medians={k:median(xs) for k,xs in ratios.items()},
                by_leader={'D0':median(wall[::2]),v:median(wall[1::2])},
                numerical_screen=accept(wall,ratios['frame_ms_p95'],ratios['max_rss_kib']))
    if mode=='pilot':
        report['estimate'] = {key:dict(bytes=math.ceil(size*n*1.25)+2**30,
                                       seconds=math.ceil(duration*n*1.25))
                              for key,n in [('explore',72),('confirm',22)]}
    if scores:
        report['selected'] = choose(scores)
    check_files(env['files'])
    if replay:
        if report != load(folder/'result.json'):
            raise ValueError('summary differs')
    else:
        clock.dump(folder/'result.json',report)
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode',choices=('pilot','explore','confirm'))
    parser.add_argument('root',type=Path)
    parser.add_argument('--replay',action='store_true')
    args = parser.parse_args()
    run(external(args.root),args.mode,args.replay)
