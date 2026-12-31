"""Verify the saved phase 4 diagnostic trials and summarize paired differences."""
import argparse
import hashlib
import json
import math
from pathlib import Path
from statistics import median
import subprocess


def require(ok, path):
    if not ok:
        raise ValueError(str(path))


def safety(root):
    unique = set()
    for suite, count in [('stress', 31), ('extra', 3)]:
        folder = root/suite
        inputs = json.loads((folder/'manifest.json').read_text())['inputs']
        require(len(inputs) == count, folder)
        unique.update(inputs.values())
        for name, digest in inputs.items():
            case = folder/Path(name).stem
            require(hashlib.sha256((folder/'inputs'/name).read_bytes()).hexdigest() == digest, case)
            rc = int(case.name in {'bad-kind', 'bad-nsec', 'short-payload', 'truncated'})
            for v in 'ABC':
                path = case/v
                r = json.loads((path/'result.json').read_text())
                require(r['exit'] == rc, path)
                if v != 'C':
                    san = root/('asan-'+suite)/(case.name+'-'+v)
                    require(int((san/'exit').read_text()) == rc, san)
                    log = (san/'run.log').read_bytes()
                    require(b'Sanitizer' not in log and b'runtime error:' not in log, san)
                if rc:
                    continue
                require(not r['nonfinite'] and not r['jump'], path)
                require(hashlib.sha256((path/'traj.tum').read_bytes()).hexdigest() == r['trajectory'], path)
                if v != 'A':
                    t = r['trace']
                    require(not any(t[k] for k in ('diverged', 'abnormal_end', 'trace_error',
                                                   'nonfinite_records', 'terminal_reason')), path)
                    if v == 'B':
                        baseline = r['trajectory']
                    else:
                        require(baseline == r['trajectory'], path)
    print('unique inputs', len(unique))


def profile(path):
    lines = path.read_text().splitlines()
    values = [list(map(float, line.split())) for line in lines[1:]]
    require(all(len(r) == 4 and all(math.isfinite(x) and x >= 0 for x in r) for r in values), path)
    return values


def groups(path, frames):
    rows = [line.split()[1:] for line in path.read_text().splitlines() if line.startswith('GROUP ')]
    require(len(rows) == len(frames), path)
    results = []
    for row, frame in zip(rows, frames):
        n, a, b = map(float, row)
        require(all(math.isfinite(x) and x > 0 for x in (n, a, b)) and n.is_integer(), path)
        if frame[0] > 10:
            results.append((n, a*1000, b*1000))
    return results


def report(root, ref):
    safety(root)
    for folder in ('groups', 'flags'):
        subprocess.run(['sha256sum', '--strict', '--quiet', '-c', 'results.sha256'],
                       cwd=root/folder, check=True)
    for v, counts in [('B', [1, 2, 1]), ('C', [1, 1, 1])]:
        patch = (root/'groups'/(v+'.patch')).read_text()
        require([patch.count(s) for s in ('+before+=', '+after+=', 'GROUP ')] == counts, v)
    print('id prep sync core | prediction lidar | flags_ms flags_% min_% max_%')
    for i in range(1, 9):
        name = f'glim-flatwall-{i:02}'
        diffs = []
        for trial in range(1, 11):
            b, c = [profile(ref/name/f'{v}-{trial}'/'profile-frames.tsv') for v in 'BC']
            require([r[0] for r in b] == [r[0] for r in c], name)
            diffs.append([median(1000*(y[j]-x[j]) for x, y in zip(b,c) if x[0]>10) for j in (1,2,3)])
        data = [groups(root/'groups'/f'{j}-{v}-{i:02}.log', b) for j,v in enumerate('BCBCCB')]
        stages = []
        for x,y in [(data[2],data[3]), (data[5],data[4])]:
            require([r[0] for r in x] == [r[0] for r in y], name)
            stages.append([median(q[j]-p[j] for p,q in zip(x,y)) for j in (1,2)])
        times = []
        for j, arm in enumerate('bssbsbbs', 1):
            path = root/'flags'/f'{name}-{j}-{"base" if arm=="b" else "skip"}.tsv'
            rows = profile(path)
            require([r[0] for r in rows] == [r[0] for r in b], path)
            times.append(median(1000*math.fsum(r[1:]) for r in rows if r[0]>10))
        pairs = [(times[a],times[b]) for a,b in [(0,1),(3,2),(5,4),(6,7)]]
        rates = [100*(y/x-1) for x,y in pairs]
        results = [*map(median,zip(*diffs)), *map(median,zip(*stages)),
                   median(y-x for x,y in pairs), median(rates), min(rates), max(rates)]
        print(name, *(round(x,4) for x in results))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('reference', type=Path)
    args = parser.parse_args()
    report(args.root, args.reference)
