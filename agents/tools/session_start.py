"""Read-only diagnosis, or save a resumable note outside the repository."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[2]


def git(*args):
    return subprocess.check_output(['git', *args], cwd=ROOT).decode().strip('\n')


def snapshot():
    digest = hashlib.sha256()
    for args in [('diff', '--binary', '--no-ext-diff', 'HEAD'),
                 ('diff', '--cached', '--binary', '--no-ext-diff', 'HEAD')]:
        digest.update(subprocess.check_output(['git', *args], cwd=ROOT))
        digest.update(b'\0')
    for name in git('ls-files', '--others', '--exclude-standard', '-z').split('\0'):
        if name:
            p = ROOT / name
            digest.update(name.encode() + b'\0' + str(p.lstat().st_mode).encode())
            data = str(p.readlink()).encode() if p.is_symlink() else p.read_bytes()
            digest.update(hashlib.sha256(data).digest())
    return dict(root=str(ROOT), branch=git('branch', '--show-current'),
                head=git('rev-parse', 'HEAD'), changes=digest.hexdigest())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--save', type=Path)
    mode.add_argument('--resume', type=Path)
    args = parser.parse_args()
    if args.save:
        dest = args.save.resolve()
        if dest == ROOT or ROOT in dest.parents:
            sys.exit('use a new directory outside the repository')
        note = sys.stdin.read().strip()
        if not note:
            sys.exit('missing handoff note on stdin')
        record = dict(state=snapshot(), saved=time.time(), note=note)
        dest.mkdir(mode=0o700)
        (dest/'session.json').write_text(json.dumps(record, ensure_ascii=False, indent=2))
        return

    print(git('status', '--short', '--branch'), git('worktree', 'list'), sep='\n')
    for ref in ['dev', 'origin/dev', 'origin/HEAD']:
        if subprocess.run(
                ['git', 'rev-parse', '--verify', '--quiet', ref], cwd=ROOT,
                stdout=subprocess.DEVNULL).returncode == 0:
            print(ref, 'behind/ahead', git('rev-list', '--left-right', '--count', ref+'...HEAD'))
        elif ref == 'dev':
            sys.exit('missing local dev')
    print('hooks:', subprocess.run(['git', 'config', '--get', 'core.hooksPath'],
                                   cwd=ROOT, capture_output=True, text=True).stdout.strip() or 'default')
    hub = ROOT/'docs/README.md'
    tasks = hub.read_text().partition('## 2. ')[2].partition('## 3. ')[0] if hub.is_file() else ''
    print(tasks or 'WARN: check docs/README.md section 2 before editing', flush=True)
    subprocess.run([sys.executable, '-B', 'tests/docs/check_workspace.py'], cwd=ROOT, check=True)
    if not git('branch', '--show-current') or git('rev-list', '--count', 'HEAD..dev') != '0':
        sys.exit('detached or behind dev: verify base before editing')
    if args.resume:
        record = json.loads((args.resume/'session.json').read_text())
        if record['state'] != snapshot() or not 0 <= time.time()-record['saved'] <= 7*86400:
            sys.exit('stale handoff: reconcile HEAD, branch, worktree, changes and age')
        print(record['note'])


if __name__ == '__main__':
    main()
