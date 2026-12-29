"""Check the full change scope and document consistency before handoff."""
import argparse
import subprocess
import sys
from session_start import ROOT, git


def extra(base, allowed):
    base = git('rev-parse', '--verify', '--end-of-options', base+'^{commit}')
    paths = set()
    for args in [('diff', '--name-only', '--no-renames', '-z', base),
                 ('diff', '--cached', '--name-only', '--no-renames', '-z', base),
                 ('ls-files', '--others', '--exclude-standard', '-z')]:
        paths.update(filter(None, git(*args).split('\0')))
    return paths.difference(allowed)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('base')
    parser.add_argument('allowed', nargs='*')
    args = parser.parse_args()
    unexpected = extra(args.base, args.allowed)
    for path in sorted(unexpected):
        print('out of scope:', repr(path))
    checks = [[sys.executable, '-B', 'tests/docs/'+s+'.py']
              for s in ['check_docs', 'check_agent_config']]
    codes = [subprocess.call(c, cwd=ROOT) for c in checks]
    raise SystemExit(int(bool(unexpected) or any(codes)))
