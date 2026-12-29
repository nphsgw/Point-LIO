"""Locate historical decision evidence. A match never authorizes new work."""
import argparse
import re
from session_start import ROOT


def approved(action, target, root=ROOT):
    """Screen only the decision field or section, never proposals or test results."""
    if not re.fullmatch(r'[a-zA-Z0-9_-]+', target):
        return False
    if action == 'fix':
        ledger = root/'docs/bug-ledger.md'
        rows = [s.strip('|').split(' | ') for s in ledger.read_text().splitlines()
                if s.startswith('| '+target+' |')]
        if (not re.fullmatch(r'BL-\d+', target) or len(rows) != 1 or len(rows[0]) != 6
                or rows[0][1] not in ('分類済み', '再現済み')):
            return False
        decision = rows[0][-1].strip()
        if re.search('保留|撤回|仕様として固定|見送り', decision):
            return False
        return bool(re.search(r'(?:^|。)B で直す(?:$|。|[（(]\d{4}-\d\d-\d\d、人の判断)', decision)
                    or re.search(r'再現したら B で直す。修正は `[0-9a-f]+`', decision))

    suffix = 'c-complete' if action == 'final' else target+'-start'
    gates = sorted((root/'docs/gates').glob('????-??-??-'+suffix+'.md'))
    if not gates or (action == 'final' and target != 'C'):
        return False
    gate = gates[-1].read_text()
    decision = gate.partition('## 8. 判定\n')[2].split('\n## ')[0]
    if not decision.strip() or re.search('判定待ち|保留|却下|撤回|未承認|承認待ち|見送り|不通過', decision):
        return False
    # Older explicit per-item decisions can precede passage of the full gate.
    if action in ('golden', 'tolerance') and f'人の承認 {action} {target}' in decision.splitlines():
        return True
    if not re.search(r'^状態: 判定済み[（(]', gate, re.M) or not ('人の判定' in decision or '人の条件付き承認を確定した' in decision):
        return False
    if action == 'final':
        return ('人の判定 C 完成・封印解除' in decision.splitlines()
                or ('C の完成ゲートを通過。' in decision and '封印を解く。' in decision))
    if action in ('golden', 'tolerance'):
        # A decision on another item in the same gate is insufficient.
        item = f'golden/{target}/' if action == 'golden' else '(a, r)'
        verb = '正式書き出し' if action == 'golden' else '登録'
        return any(item in part and verb in part and
                   ('すべて承認' in decision or part.rstrip().endswith('承認'))
                   for part in re.split('[。\n]', decision))
    plan = root/'agents/plans'/(target+'.md')
    passed = ('人の判定 着手通過 '+target in decision.splitlines()
              or re.search(r'着手ゲート[をは]通過(?:\*\*)?(?:。|$)', decision))
    return (action == 'port' and bool(passed) and plan.is_file()
            and bool(re.search(r'^状態: (承認済み|完了)(?:[（(]|$)', plan.read_text(), re.M)))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['port', 'fix', 'golden', 'tolerance', 'final'])
    parser.add_argument('target')
    args = parser.parse_args()
    ok = approved(args.action, args.target)
    print('記録あり。実施済みか、今回の対象と条件に合うかを原文で確認してください。' if ok
          else '判定待ち、対象外または未対応の書式です。原文を確認してください。')
    raise SystemExit(0 if ok else 1)
