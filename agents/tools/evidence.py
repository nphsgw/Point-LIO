"""Record one command per fresh evidence directory, or verify its checksums."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import time
from session_start import ROOT, snapshot


def sums(dest):
    rows = []
    for p in sorted(dest.rglob('*')):
        if p.is_file() and p != dest/'SHA256SUMS':
            with p.open('rb') as f:
                rows.append(hashlib.file_digest(f, 'sha256').hexdigest()+'  '+str(p.relative_to(dest)))
    return '\n'.join(rows)+'\n'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--verify', action='store_true')
    parser.add_argument('--image', action='append', default=[])
    parser.add_argument('--input', type=Path, action='append', default=[])
    parser.add_argument('--unverified', action='append', default=[])
    parser.add_argument('directory', type=Path)
    parser.add_argument('command', nargs=argparse.REMAINDER)
    args = parser.parse_args()
    dest = args.directory.resolve()
    if args.verify:
        required = ['manifest.json', 'commands.jsonl', 'results.json', 'logs/command.log']
        return int(not all((dest/p).is_file() for p in required)
                   or (dest/'SHA256SUMS').read_text() != sums(dest))
    if not args.command or dest == ROOT or ROOT in dest.parents:
        parser.error('command and new external directory required')
    meta = snapshot()
    meta.update({k: os.environ[k] for k in ['AI_TOOL', 'AI_MODEL', 'AI_ROLE']})
    meta['env'] = {k: os.getenv(k) for k in ['OMP_NUM_THREADS', 'EXTRA_CXX_FLAGS', 'RUSTFLAGS']}
    meta['images'] = {i: subprocess.check_output(
        ['docker', 'image', 'inspect', '--format={{.Id}}', i], text=True).strip() for i in args.image}
    meta['inputs'] = {}
    for p in args.input:
        with p.open('rb') as f:
            meta['inputs'][str(p.resolve())] = hashlib.file_digest(f, 'sha256').hexdigest()
    dest.mkdir(mode=0o700)
    (dest/'logs').mkdir()
    (dest/'manifest.json').write_text(json.dumps(meta, indent=2))
    start = time.time()
    with (dest/'logs/command.log').open('wb') as log:
        try:
            code = subprocess.call(args.command, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
        except OSError as exc:
            log.write(str(exc).encode())
            code = 127
    event = dict(command=args.command, start=start, seconds=time.time()-start, exit_code=code)
    (dest/'commands.jsonl').write_text(json.dumps(event)+'\n')
    (dest/'results.json').write_text(json.dumps(dict(exit_code=code, unverified=args.unverified,
                                                  after=snapshot()), indent=2))
    (dest/'SHA256SUMS').write_text(sums(dest))
    print(dest, 'exit', code)
    return code if code >= 0 else 128-code


if __name__ == '__main__':
    raise SystemExit(main())
