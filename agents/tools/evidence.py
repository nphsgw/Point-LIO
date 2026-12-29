"""Record one command per fresh evidence directory, or verify its checksums."""
import argparse
from collections import deque
import hashlib
import json
import os
from pathlib import Path
import re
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


def show_summary(path, code):
    """Preview diagnostic lines only. The exit status and saved log are authoritative."""
    summaries = deque(maxlen=8)
    failure = []
    warnings = 0
    with path.open(errors='replace') as f:
        while raw := f.readline(4096):
            line = re.sub(r'\x1b\[[0-9;]*m', '', raw[:512]).strip()
            line = ''.join(c if c.isprintable() else ' ' for c in line)
            while raw and not raw.endswith('\n'):
                raw = f.readline(4096)
            warnings += bool(re.search(r'\bwarning:', line, re.I))
            if code and len(failure) < 4 and (failure or re.search(
                    r'\b(error|fatal|failure|panicked)\b|^FAIL\b|\[ *FAILED *\]|\.\.\. FAILED', line, re.I)):
                failure.append(line[:240])
            elif re.match(r'PASS |FAIL |test result:|Ran \d+ tests?|\[ *(?:PASSED|FAILED) *\]|checked \d+ documents', line):
                summaries.append(line[:200])
    print(path, f'warning lines={warnings}')
    for line in (*failure, *summaries):
        print(line)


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
    show_summary(dest/'logs/command.log', code)
    return code if code >= 0 else 128-code


if __name__ == '__main__':
    raise SystemExit(main())
