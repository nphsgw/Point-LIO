"""Deterministic Avia stress inputs for separate, non-scoring diagnostics."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import struct
import subprocess
import sys
from types import SimpleNamespace

from phase4_clock import command, dump, jumped, preflight
from phase4_internal import trace_command

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tests/trace'))
from make_trace_inputs import cut, mutate
sys.path.pop(0)

SENSOR = 'avia-quick-shack'
LI, IM = 237, 225  # 11th scan, and one IMU sample after initialization
NS = 10**9


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def records(path):
    data = path.read_bytes()
    pos = 16
    while pos < len(data):
        end = pos + 24 + struct.unpack_from('<I', data, pos+20)[0]
        if end > len(data):
            raise ValueError('truncated record')
        yield bytearray(data[pos:end])
        pos = end


def stamp(r):
    sec, ns = struct.unpack_from('<II', r, 12)
    return sec*NS+ns


def start(r):
    return 24+16+struct.unpack_from('<I', r, 36)[0]


def retime(r, ns):
    for pos in (12, 28):
        struct.pack_into('<II', r, pos, *divmod(ns, NS))
    if r[0] == 3:
        struct.pack_into('<Q', r, start(r), ns)


def points(r, data):
    p = start(r)
    assert r[0] == 3 and len(data) % 19 == 0
    r[p+20:] = data
    for offset in (8, 16):
        struct.pack_into('<I', r, p+offset, len(data)//19)
    struct.pack_into('<I', r, 20, len(r)-24)


def scene(rows, motion):
    # Fixed landmarks. Body is at rest until t0, then constant yaw rate or
    # constant world x acceleration. Samples within each scan are simultaneous.
    t0 = stamp(rows[LI])
    for r in rows:
        t = (stamp(r)-t0)/NS
        omega = .25 if motion == 'yaw' else 0.
        acc = .5 if motion == 'translation' else 0.
        if r[0] == 1:
            struct.pack_into('<3d', r, start(r)+104, 0., 0., omega if t >= 0 else 0.)
            struct.pack_into('<3d', r, start(r)+200, acc/9.81 if t >= 0 else 0., 0., 1.)
            continue
        t = max(0., t)
        c, s = math.cos(omega*t), math.sin(omega*t)
        data = bytearray()
        for i in range(24):
            for j in range(15):
                x, y, z = 4., (i-12)*.16, (j-7)*.16
                if motion != 'wall':
                    if i < 6:
                        x, y = 3+i*.16, -2.
                    elif j < 4:
                        x, z = 3+j*.16, -1.3
                x -= acc*t*t/2
                data.extend(struct.pack('<IfffBBB', 0, c*x+s*y-.04165,
                                        c*y-s*x-.02326, z+.0284, 20, 16, i%6))
        points(r, data)


def long_stationary(rows):
    scene(rows, 'stationary')
    imu = rows[IM]
    scan = rows[LI]
    for i in range(120_001):
        ns = 400*NS + i*5_000_000
        for sample in ([imu, scan] if i % 20 == 0 else [imu]):
            r = sample.copy()
            retime(r, ns)
            struct.pack_into('<II', r, 4, *divmod(ns, NS))
            struct.pack_into('<I', r, 24, i if r[0] == 1 else i//20)
            yield r


def generate(src, dest, extra=False):
    dest.mkdir()
    control = dest/'control.plin'
    cut(src, control, 24)
    rows = list(records(control))
    assert rows[LI][0] == 3 and rows[IM][0] == 1
    header = control.read_bytes()[:16]

    def save(name, seq):
        with (dest/(name+'.plin')).open('xb') as out:
            out.write(header)
            out.writelines(seq)

    def change(name, i, r):
        save(name, rows[:i]+[r]+rows[i+1:])

    if extra:
        r = rows[LI].copy()
        struct.pack_into('<fff', r, start(r)+20+19+4, 2500., 0., 0.)
        change('outlier', LI, r)
        save('long-stationary', long_stationary(rows))
        return {f.name: digest(f) for f in sorted(dest.glob('*.plin'))}

    for op in ('drop-imu', 'duplicate-imu', 'stationary-imu', 'fuzz-imu', 'reverse', 'blind'):
        mutate(control, dest/(op+'.plin'), LI if op == 'blind' else IM, op, seed=20261231)
    for name in ('stationary', 'wall', 'translation', 'yaw'):
        seq = [row.copy() for row in rows]
        scene(seq, name)
        save(name, seq)
    for axis, offset, limit in [('gyro', 104, 35.), ('acc', 200, 3.)]:
        threshold = .99*limit
        for side, x in [('below', math.nextafter(threshold, 0.)), ('at', threshold),
                        ('above', math.nextafter(threshold, math.inf))]:
            r = rows[IM].copy()
            struct.pack_into('<d', r, start(r)+offset, x)
            change(axis+'-'+side, IM, r)
    for shift in (-20, 20):
        seq = [r.copy() for r in rows]
        for r in seq:
            if r[0] == 1:
                retime(r, stamp(r)+shift*10**6)
        save(f'offset{shift:+}', seq)
    prev = next(r for r in reversed(rows[:LI]) if r[0] == 3)
    for name, diff in [('equal-lidar', 0), ('reverse-lidar', -10**6)]:
        r = rows[LI].copy()
        retime(r, stamp(prev)+diff)
        change(name, LI, r)
    raw = rows[LI][start(rows[LI])+20:]
    for name, data in [('drop-half', raw[:len(raw)//2]), ('duplicate-point', raw[:19]+raw),
                       ('empty', b'')]:
        r = rows[LI].copy()
        points(r, data)
        change(name, LI, r)
    save('eof-initializing', rows[:22])
    save('eof-before-scan', rows[:LI])
    save('eof-after-scan', rows[:LI+1])
    for name in ('bad-kind', 'short-payload', 'bad-nsec'):
        r = rows[IM].copy()
        if name == 'bad-kind':
            r[0] = 0
        elif name == 'bad-nsec':
            struct.pack_into('<I', r, 16, NS)
        else:
            r = r[:-1]
            struct.pack_into('<I', r, 20, len(r)-24)
        change(name, IM, r)
    save('truncated', rows[:-1]+[rows[-1][:-1]])
    return {f.name: digest(f) for f in sorted(dest.glob('*.plin'))}


# Input digests from the two phase 4 manifests, independent of the generator.
CORPUS = {
    False: 'ae40ec41d1820c1202a1de9f66a383d9d42d07ea87df1ed89c751161f724be8c',
    True: 'efe932e0a70bc787369a96064a7e05193b2abba84429e66aeee9700c50c637bb',
}
REJECTIONS = {
    'bad-kind': 'bad PLIN record kind/reserved: 0',
    'bad-nsec': 'record stamp differs from payload header',
    'short-payload': 'truncated ROS1 payload',
    'truncated': 'truncated PLIN payload',
}


def check_stress(name, result, log):
    if name in REJECTIONS:
        if result['exit'] != 1 or log.strip() != 'invalid format: ' + REJECTIONS[name]:
            raise ValueError(f'unexpected rejection: {name}')
        return
    if result['exit'] or result['jump'] or result['nonfinite']:
        raise ValueError(f'abnormal run: {name}')
    trace = result['trace']
    if (trace['diverged'] or trace['trace_error'] or trace['nonfinite_records']
            or trace['abnormal_end'] or trace['terminal_reason'] != 0):
        raise ValueError(f'invalid trace: {name}')
    empty = name == 'eof-initializing'
    if (result['poses'] == 0) != empty or (trace['records_checked'] == 0) != empty:
        raise ValueError(f'unexpected coverage: {name}')


def run(root, out, extra=False, revision=None):
    out.mkdir()
    a = SimpleNamespace(action='run', sensor=SENSOR, root=root, out=out, cpu=2, dataset=None)
    a.variants = 'CD' if revision else 'ABC'
    a.revision = revision
    source = preflight(a)
    hashes = generate(a.input, out/'inputs', extra)
    if revision and hashlib.sha256(json.dumps(hashes, sort_keys=True).encode()).hexdigest() != CORPUS[extra]:
        raise ValueError('phase 4 input set mismatch')
    dump(out/'manifest.json', dict(source=source, inputs=hashes, image=a.image,
                                   builds={v:(root/v/'build.sha256').read_text() for v in a.variants}))
    for name, sha in hashes.items():
        a.input = out/'inputs'/name
        if digest(a.input) != sha:
            raise ValueError('input mismatch')
        folder = out/a.input.stem
        folder.mkdir()
        for v in a.variants:
            target = folder/v
            target.mkdir()
            cmd = (command(a, target, v, 0, None) if v == 'A' else
                   trace_command(a, dict(input_sha256=sha), target, v))
            cmd[2:2] = ['--memory=2g', '--ulimit', 'core=0']
            cmd[cmd.index('/binset/baseline'):cmd.index('/binset/baseline')] = ['timeout', '180s' if extra else '30s']
            with (target/'run.log').open('wb') as log:
                code = subprocess.run(cmd, stdout=log, stderr=subprocess.STDOUT).returncode
            result = dict(exit=code, command=cmd)
            if code in (124,125,126,127,137):
                raise RuntimeError(f'check {target}: {code}')
            if code == 0:
                lines = (target/'traj.tum').read_text().splitlines()
                result.update(poses=len(lines), jump=jumped(target/'odom.bin'),
                              nonfinite=sum(not all(map(math.isfinite,map(float,l.split()))) for l in lines),
                              trajectory=digest(target/'traj.tum'))
                if v != 'A':
                    check = subprocess.run(['python3','-B','tests/trace/compare_trace.py','j5',
                                            str(target/'trace.bin')], capture_output=True,text=True)
                    result['trace'] = json.loads(check.stdout)
            dump(target/'result.json',result)
            print(name,v,code,result.get('poses'),flush=True)
            if revision:
                check_stress(folder.name, result, (target/'run.log').read_text())
        if revision:
            for file in ('traj.tum', 'odom.bin', 'cloud.bin', 'cloud_frames.txt'):
                subprocess.run(['cmp', folder/'C'/file, folder/'D'/file], check=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('build',type=Path)
    parser.add_argument('out',type=Path)
    parser.add_argument('--extra', action='store_true', help='outlier and 600 s stationary scene')
    parser.add_argument('--d-commit', help='compare C-v1 and the specified D commit only')
    args = parser.parse_args()
    if args.d_commit is not None and not args.d_commit:
        parser.error('expected D commit')
    if Path.cwd() in args.out.resolve().parents:
        parser.error('output must be external')
    run(args.build.resolve(), args.out.resolve(), args.extra, args.d_commit)
