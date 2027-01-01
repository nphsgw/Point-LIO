"""Confirm the frozen TL choice on the nine external inputs."""
import argparse
import os
from pathlib import Path
import shutil
from statistics import median
import subprocess as sp

import native_build as build
import native_perf as perf
import phase4_clock as clock

PAIR = ('D0', 'TL')
DEV_HASH = 'ec0516b37076f422fb16671bfd7169116ee6d7e7121db4435da8f889f4f9c085'


def source(dev, root, name):
    return root if name == clock.MATHS else dev


def math_linkers(root):
    return perf.linkers(root/v/k for v in PAIR for k in ('baseline', 'timed'))


def screen(ratios):
    wall = ratios['wall_s']
    return (all(median(ratios[k]) <= 1.05 for k in ('wall_s', 'frame_ms_p95', 'max_rss_kib'))
            and (median(wall[::2])-1)*(median(wall[1::2])-1) >= 0)


def prepare(root):
    build.new_output(root)
    sp.run(['bash', 'eval/build_phase4.sh', 'D@'+build.D, root/'D0', clock.MATHS], check=True)
    clock.verify_build(root/'D0', 'D', build.IMAGE, clock.MATHS, build.D)
    builds = {'D0': build.hashes(root/'D0', ['build.sha256','baseline','timed']),
              'TL': build.build(root, 'TL', maths=True)}
    clock.dump(root/'builds.json', builds)


def preflight(dev, root):
    paths = [root/'builds.json', dev/'builds.json']
    for base in (dev, root):
        for v in PAIR:
            paths.extend(base/v/name for name in ('baseline','timed','build.log'))
    for name in clock.EXTERNAL:
        a = perf.dataset(name)
        paths.append(a.input)
        base = source(dev, root, name)
        paths.append(base/'D0/config'/(a.config+'.yaml'))
    paths.extend([root/'TL/config/ncd-maths-hard.yaml', root/'TL/calibration.patch'])
    paths.extend(Path('eval')/p for p in ['native_external.py','native_perf.py','native_checks.py'])
    fixed = perf.identities(paths)
    build.verify(dev, {'builds.json': DEV_HASH})
    env = perf.preflight(dev)
    env['files'].update(fixed)
    env['scripts'].update(build.hashes(Path('eval'), ['native_external.py','native_checks.py']))
    manifests = perf.load(root/'builds.json')
    if set(manifests) != set(PAIR):
        raise ValueError('expected only D0 and TL')
    clock.verify_build(root/'D0','D',build.IMAGE,clock.MATHS,build.D)
    for v in PAIR:
        build.verify_variant(root/v,v,manifests[v])
        build.verify(root/v, {'config/ncd-maths-hard.yaml': clock.MATHS_CONFIG,
                              'calibration.patch': clock.RUST_PATCH})
    build.check_flags('TL',(root/'TL/build.log').read_text())
    env['maths'] = dict(builds=manifests, linker=math_linkers(root), libraries=perf.libraries(root,PAIR),
                        patch=clock.RUST_PATCH)
    env['inputs'], env['configs'] = {}, {}
    for name in clock.EXTERNAL:
        a = perf.dataset(name)
        digest, = [s.split()[0] for s in Path('eval/phase4.sha256').read_text().splitlines()
                   if s.endswith('  '+str(a.input.relative_to(perf.DATA)))]
        build.verify(perf.DATA, {a.input.relative_to(perf.DATA): digest})
        env['inputs'][name] = digest
        env['configs'][name] = clock.MATHS_CONFIG if name == clock.MATHS else clock.AVIA_CONFIG
    perf.check_files(env['files'])
    return env


def inspect(base, dest, name, env, manifest, reference):
    import native_checks as checks
    dest.mkdir()
    results = []
    for v in PAIR:
        perf.check_files(env['files'])
        results.append(checks.trace(base, v, name, perf.dataset(name).input, env['inputs'][name],
                                    dest/v, None, manifest=manifest, config=env['configs'][name]))
        perf.check_files(env['files'])
        perf.compare(dest/v, reference)
    checks.equal_coverage(*results)
    return results


def run(dev, root, mode):
    env = preflight(dev,root)
    os.sched_setaffinity(0,{0})
    folder = root/'confirm'
    manifest = folder/'environment.json'
    if mode == 'confirm':
        if shutil.disk_usage(root).free < 100*2**30:
            raise ValueError('insufficient space')
        folder.mkdir()
        clock.dump(manifest,env)
    elif env != perf.load(manifest):
        raise ValueError('environment changed')
    temp = next(p for p in Path('/sys/class/hwmon').glob('hwmon*/temp*_input')
                if clock.read(p.parent/'name') == 'k10temp' and
                clock.read(p.with_name(p.name.replace('_input','_label'))) == 'Tctl')
    result = folder/'result.json'
    if mode == 'checks':
        checks = build.new_output(root/'checks')
        confirmed = perf.load(result)
    report = {}
    for name in clock.EXTERNAL:
        base = source(dev, root, name)
        if mode == 'checks':
            report[name] = inspect(base, checks/name, name, env, manifest,
                                   confirmed[name]['rows'][0]['hashes'])
            print(name, flush=True)
            continue
        rows = perf.series(base,folder/name,name,PAIR,[PAIR,PAIR[::-1]]*5,env['controls'],
                           temp,None,mode=='replay',env['files'])
        ratios = perf.ratio(rows,'TL','D0')
        wall = ratios['wall_s']
        report[name] = dict(rows=rows, ratios=ratios, interval=perf.interval(wall),
                            medians={k:median(xs) for k,xs in ratios.items()},
                            by_leader=dict(D0=median(wall[::2]),TL=median(wall[1::2])),
                            numerical_screen=screen(ratios))
    perf.check_files(env['files'])
    if mode == 'checks':
        clock.dump(checks/'summary.json',report)
    elif mode == 'confirm':
        clock.dump(result,report)
    elif report != perf.load(result):
        raise ValueError('summary differs')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=['build','confirm','replay','checks'])
    parser.add_argument('dev', type=Path)
    parser.add_argument('root', type=Path)
    args = parser.parse_args()
    dev = build.external(args.dev)
    root = build.external(args.root)
    build.verify(dev, {'builds.json': DEV_HASH})
    if args.mode == 'build':
        prepare(root)
    else:
        run(dev, root, args.mode)
