"""Run post-selection safety checks, separate from the development timings."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import resource
import subprocess as sp
import sys

from native_build import CONFIG, D, FLAGS, HOST, IMAGE, ROOT, environment, external, isolated, new_output, sha
from native_perf import dataset, DATA, check_files, command, compare, load, outputs, run
from phase4_clock import dump, jumped
from phase4_safety import CORPUS, SENSOR, check_stress, generate

sys.path.insert(0, str(ROOT/'tests/trace'))
from trace_format import read_header
sys.path.pop(0)


def origin(variant, manifest):
    if variant == 'D0':
        return dict(kind='docker-image', image_field=IMAGE)
    if variant not in HOST:
        raise ValueError('unknown variant')
    return dict(kind='host-environment', source=str(manifest), image_field='sha256:'+sha(manifest))


def equal_coverage(reference, candidate):
    for field in ('exit','poses'):
        if reference.get(field) != candidate.get(field):
            raise ValueError('coverage mismatch')
    if not reference['exit']:
        if reference['trace']['records_checked'] != candidate['trace']['records_checked']:
            raise ValueError('trace count mismatch')


def check_corpus(inputs, extra):
    if hashlib.sha256(json.dumps(inputs, sort_keys=True).encode()).hexdigest() != CORPUS[extra]:
        raise ValueError('stress corpus mismatch')


def limits():
    resource.setrlimit(resource.RLIMIT_CORE,(0,0))
    resource.setrlimit(resource.RLIMIT_AS,(2**31,2**31))


def inspect_trace(dest, result):
    check = sp.run(['python3','-B','tests/trace/compare_trace.py','j5',dest/'trace.bin'],
                   capture_output=True,text=True)
    result.update(j5_exit=check.returncode,j5_stdout=check.stdout,j5_stderr=check.stderr)
    dump(dest/'result.json',result)
    if check.returncode:
        raise ValueError(f'J5 failed: {dest}')
    result['trace'] = json.loads(check.stdout)


def trace(root, variant, sensor, data, digest, dest, timeout, *, manifest=None, config=None):
    dest.mkdir()
    if sha(data) != digest:
        raise ValueError('input mismatch')
    env = manifest or root/'confirm/environment.json'
    config = config or CONFIG[sensor]
    original = dataset(sensor).input
    info = origin(variant,env)
    build = root/variant
    native = variant != 'D0'
    with (build/'build.log').open() as f:
        compiler = f.readline().strip()
    cpu = next(line.split(':',1)[1].strip() for line in Path('/proc/cpuinfo').read_text().splitlines()
               if line.startswith('model name'))
    cmd = command(root,sensor,variant,False,dest,None)[:-2]
    if native:
        cmd[cmd.index(f'NATIVE_INPUT={original}')] = f'NATIVE_INPUT={data}'
    else:
        mount = cmd.index(f'{original}:/input:ro')
        cmd[mount] = f'{data}:/input:ro'
    if timeout:
        if not native:
            cmd[2:2] = ['--memory=2g','--ulimit','core=0']
        cmd[-2:-2] = ['timeout',str(timeout)]
    cmd += ['divergence','0',D,str(int(native)),compiler,info['image_field'],cpu,config,digest]
    info.update(input_sha256=digest, config_sha256=config, executable=sha(build/'baseline'),
                variant=variant, command=cmd)
    dump(dest/'provenance.json',info)
    with (dest/'run.log').open('wb') as f:
        code = sp.run(cmd,stdout=f,stderr=sp.STDOUT,
                      preexec_fn=limits if native and timeout else None).returncode
    result = dict(exit=code)
    if not code:
        lines = (dest/'traj.tum').read_text().splitlines()
        with (dest/'trace.bin').open('rb') as stream:
            h = read_header(stream)
        if (h['image'],h['input_sha256'],h['config_sha256'],h['mode'],h['writer'],h['commit'],
                h['dirty']) != (info['image_field'],digest,config,1,1,D,int(native)):
            raise ValueError('wrong trace provenance')
        result.update(poses=len(lines),jump=jumped(dest/'odom.bin'),
                      nonfinite=sum(not all(map(math.isfinite,map(float,s.split()))) for s in lines))
        inspect_trace(dest,result)
    dump(dest/'result.json',result)
    check_stress(data.stem, result, (dest/'run.log').read_text())
    return result


def capacity(folder, variant):
    with (folder/'capacity.log').open('wb') as log:
        sp.run(['bash','tests/ivox/run_capacity.sh',D],stdout=log,stderr=sp.STDOUT,check=True)
        work = new_output(folder/'capacity')
        sp.run(['tar','-xf','-','-C',work],input=sp.check_output(['git','archive',D,'rust']),check=True)
        script = Path('tests/ivox/run_capacity.sh').read_text()
        sample = script.split('examples/capacity.rs <<EOF\n')[1].split('\nEOF')[0]
        example = work/'rust/pointlio-ivox/examples/capacity.rs'
        example.parent.mkdir(exist_ok=True)
        example.write_text(sample.replace('$1',variant))
        isolated(work/'rust')
        sp.run(['cargo','run',*FLAGS,'-p','pointlio-ivox','--example','capacity'],
               cwd=work/'rust',env=environment(work,variant),stdout=log,stderr=sp.STDOUT,check=True)


def checks(root):
    confirmed = run(root,'confirm',replay=True)
    [candidate] = {r['candidate'] for r in confirmed.values()}
    env = load(root/'confirm/environment.json')
    folder = new_output(root/'checks')
    summary = {}

    def pair(dest, sensor, data, digest, timeout=None):
        dest.mkdir()
        results = []
        for v in ('D0',candidate):
            check_files(env['files'])
            results.append(trace(root,v,sensor,data,digest,dest/v,timeout))
            check_files(env['files'])
        equal_coverage(*results)
        compare(dest/candidate,outputs(dest/'D0'))
        if not timeout:
            compare(dest/'D0',confirmed[sensor]['rows'][0]['hashes'])
        summary[str(dest.relative_to(folder))] = results[0]
        print(dest,results[0]['exit'],results[0].get('poses'),flush=True)

    for sensor in CONFIG:
        pair(folder/sensor,sensor,DATA/(sensor+'.plin'),env['inputs'][sensor])
    for extra in (False,True):
        batch = new_output(folder/('extra' if extra else 'stress'))
        inputs = generate(DATA/(SENSOR+'.plin'),batch/'inputs',extra)
        check_corpus(inputs,extra)
        dump(batch/'manifest.json',inputs)
        for name,digest in inputs.items():
            data = batch/'inputs'/name
            pair(batch/data.stem,SENSOR,data,digest,180 if extra else 30)
    if len(summary)!=36 or sum(row['exit']==1 for row in summary.values())!=4:
        raise ValueError('incomplete coverage')
    capacity(folder,candidate)
    dump(folder/'summary.json',summary)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root',type=Path)
    checks(external(parser.parse_args().root))
