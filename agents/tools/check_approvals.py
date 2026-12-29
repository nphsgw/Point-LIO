"""Conservative screening of recorded decisions. Never grants authorization."""
import argparse
import re
from session_start import ROOT


def approved(action, target, root=ROOT):
    if not re.fullmatch(r'[a-zA-Z0-9_-]+', target):
        return False
    if action == 'fix':
        rows = [s for s in (root/'docs/bug-ledger.md').read_text().splitlines()
                if s.startswith('| '+target+' |')]
        if len(rows) != 1 or not re.fullmatch(r'BL-\d+', target):
            return False
        cells = rows[0].strip('|').split(' | ')
        return (len(cells) == 6 and cells[1] in ('分類済み', '再現済み')
                and cells[-1].strip() == 'B で直す')
    suffix = 'c-complete' if action == 'final' else target+'-start'
    gates = sorted((root/'docs/gates').glob('????-??-??-'+suffix+'.md'))
    if not gates or (action == 'final' and target != 'C'):
        return False
    gate = gates[-1].read_text()
    decision = gate.partition('## 8. 判定\n')[2]
    if action in ('golden', 'tolerance'):
        return f"人の承認 {action} {target}" in decision.splitlines()
    if not re.search(r'^状態: 判定済み\(', gate, re.M):
        return False
    if action == 'final':
        return '人の判定 C 完成・封印解除' in decision.splitlines()
    plan = root/'agents/plans'/(target+'.md')
    return (action == 'port' and '人の判定 着手通過 '+target in decision.splitlines()
            and plan.exists() and bool(re.search(r'^状態: 承認済み(?:\(|$)', plan.read_text(), re.M)))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['port', 'fix', 'golden', 'tolerance', 'final'])
    parser.add_argument('target')
    args = parser.parse_args()
    ok = approved(args.action, args.target)
    print('record found; verify scope' if ok else 'pending or unsupported record: review source')
    raise SystemExit(0 if ok else 1)
