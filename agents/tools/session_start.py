"""Read-only diagnosis, or save a resumable note outside the repository."""
import argparse
import hashlib
import json
from pathlib import Path
import re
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


def bug_row(bug):
    ledger = ROOT/'docs/bug-ledger.md'
    rows = [(n, row) for n, row in enumerate(ledger.read_text().splitlines(), 1)
            if row.startswith(f'| {bug} |')]
    if not re.fullmatch(r'BL-\d+', bug) or len(rows) != 1:
        sys.exit('expected one matching ID in docs/bug-ledger.md')
    number, row = rows[0]
    return f'docs/bug-ledger.md:{number}\n{row}'


def scope_plan(scope):
    plan = ROOT/'agents/plans'/f'{scope}.md'
    if (not re.fullmatch(r'[a-z0-9_-]+', scope) or scope == 'template'
            or not plan.is_file()):
        sys.exit('unknown scope: use the file stem under agents/plans/')
    return plan


def show_scope(plan, hub):
    # Use plan links and the progress table; never maintain a second status list.
    scope = plan.stem
    text = plan.read_text()
    state = next((s for s in text.splitlines() if s.startswith('状態:')), '状態不明')
    print(plan.relative_to(ROOT), state.partition('(')[0][:60])
    table = hub.partition('### 移植の範囲ごと')[2].partition('### ゲート')[0]
    names = {scope}
    for row in table.splitlines():
        if row.startswith('| ') and (row.split('|')[1].strip().casefold() == scope
                                      or f'../agents/plans/{scope}.md)' in row):
            names.add(row.split('|')[1].strip().casefold())
            print('docs/README.md §1', row)
    refs = re.findall(r'\]\(\.\./\.\./docs/([a-z0-9_-]+-(?:definition|format)\.md)[#)]',
                      text.partition('\n## ')[0])
    for ref in dict.fromkeys(refs):
        print('docs/'+ref)
        definition = ROOT/'docs'/ref
        if ref == scope+'-definition.md' and definition.is_file():
            text += '\n' + definition.read_text()
    bugs = sorted(set(re.findall(r'BL-\d+', text)))
    if bugs:
        print('docs/bug-ledger.md', *bugs)
    for kind in ('start', 'complete'):
        gates = sorted((ROOT/'docs/gates').glob(f'????-??-??-{scope}-{kind}.md'))
        if gates:
            gate = gates[-1]
            status = next((s for s in gate.read_text().splitlines() if s.startswith('状態:')), '状態不明')
            print(gate.relative_to(ROOT), status)
    pending = hub.partition('### 人の判断を待っているもの')[2].partition('\n## ')[0]
    for item in pending.splitlines():
        if item.startswith('- ') and any(name in item.casefold() for name in names):
            print('判断待ち', item[2:])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--save', type=Path)
    mode.add_argument('--resume', type=Path)
    focus = parser.add_mutually_exclusive_group()
    focus.add_argument('--scope', type=str.casefold, help='plan file stem, e.g. ivox')
    focus.add_argument('--bug', help='exact ledger ID, e.g. BL-021')
    args = parser.parse_args()
    if args.resume:
        record = json.loads((args.resume/'session.json').read_text())
        if record['state'] != snapshot() or not 0 <= time.time()-record['saved'] <= 7*86400:
            sys.exit('stale handoff: reconcile HEAD, branch, worktree, changes and age')
        if args.scope is None and args.bug is None:
            args.scope, args.bug = record.get('scope'), record.get('bug')
    plan = scope_plan(args.scope) if args.scope is not None else None
    row = bug_row(args.bug) if args.bug is not None else None
    focused = plan is not None or row is not None
    if args.save:
        dest = args.save.resolve()
        if dest == ROOT or ROOT in dest.parents:
            sys.exit('use a new directory outside the repository')
        note = sys.stdin.read().strip()
        if not note:
            sys.exit('missing handoff note on stdin')
        record = dict(state=snapshot(), saved=time.time(), note=note)
        if focused:
            record.update(scope=args.scope, bug=args.bug)
        dest.mkdir(mode=0o700)
        (dest/'session.json').write_text(json.dumps(record, ensure_ascii=False, indent=2))
        return

    if focused:
        changes = git('status', '--porcelain').splitlines()
        print(ROOT, git('branch', '--show-current'), git('rev-parse', '--short', 'HEAD'),
              f'changed={len(changes)}')
    else:
        print(git('status', '--short', '--branch'), git('worktree', 'list'), sep='\n')
    for ref in (['dev'] if focused else ['dev', 'origin/dev', 'origin/HEAD']):
        if subprocess.run(
                ['git', 'rev-parse', '--verify', '--quiet', ref], cwd=ROOT,
                stdout=subprocess.DEVNULL).returncode == 0:
            print(ref, 'behind/ahead', git('rev-list', '--left-right', '--count', ref+'...HEAD'))
        elif ref == 'dev':
            sys.exit('missing local dev')
    print('hooks:', subprocess.run(['git', 'config', '--get', 'core.hooksPath'],
                                   cwd=ROOT, capture_output=True, text=True).stdout.strip() or 'default')
    if not git('branch', '--show-current') or git('rev-list', '--count', 'HEAD..dev') != '0':
        sys.exit('detached or behind dev: verify base before editing')
    hub = ROOT/'docs/README.md'
    if plan:
        show_scope(plan, hub.read_text())
    elif row:
        print(row)
    else:
        tasks = hub.read_text().partition('## 2. ')[2].partition('## 3. ')[0] if hub.is_file() else ''
        print(tasks or 'WARN: check docs/README.md section 2 before editing', flush=True)
        subprocess.run([sys.executable, '-B', 'tests/docs/check_workspace.py'], cwd=ROOT, check=True)
    if args.resume:
        print(record['note'])


if __name__ == '__main__':
    main()
