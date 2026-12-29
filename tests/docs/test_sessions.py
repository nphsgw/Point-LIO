import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
TOOLS = ROOT/'agents/tools'
sys.path[:0] = [str(TOOLS), str(ROOT/'tests/docs')]
from check_approvals import approved
from check_agent_config import check
from session_end import extra
from review import create


class Sessions(unittest.TestCase):
    def test_metrics(self):
        log = self.root/'dispatch-log.tsv'
        log.write_text('日付\t役割\t依頼書の行数\t所要時間\tトークン\t範囲外の読み\t聞き返し・やり直し\n'
                       '2026-11-18\treviewer\t10\t約2分14秒\t約3.6万\tなし\tなし\n'
                       '2026-11-19\treviewer\t12\t—\t-\tなし\t再開1回\n'
                       '2026-11-20\tlocator\t8\t90\t56,851\tなし\tなし\n')
        original = log.read_bytes()
        cmd = [sys.executable, '-B', TOOLS/'metrics.py', log]
        output = subprocess.check_output(cmd, text=True)
        self.assertIn('reviewer\t2\t134.00(1)\t36000.00(1)', output)
        self.assertIn('locator\t1\t90.00(1)\t56851.00(1)', output)
        self.assertEqual(original, log.read_bytes())
        log.write_text('invalid header\n')
        self.assertNotEqual(subprocess.run(cmd, capture_output=True).returncode, 0)

    def test_draft_handoff(self):
        repo, handoff = self.root/'repo', self.root/'handoff'
        subprocess.run(['git', 'clone', '--quiet', '--shared', ROOT, repo], check=True)
        subprocess.run(['git', 'switch', '-qC', 'dev'], cwd=repo, check=True)
        for path in ('agents/tools/session_start.py', 'agents/tools/session_end.py',
                     'tests/docs/check_agent_config.py', '.githooks/pre-commit'):
            shutil.copy(ROOT/path, repo/path)
        for folder in ('.claude', '.codex', '.agents'):
            shutil.copytree(ROOT/folder/'agents', repo/folder/'agents', dirs_exist_ok=True)
        draft = repo/'docs/draft.md'
        draft.write_text('# unfinished')
        def run(tool, *args):
            return subprocess.run([sys.executable, '-B', tool, *args], cwd=repo,
                                  input='resume this', text=True, capture_output=True)
        start = 'agents/tools/session_start.py'
        result = run(start, '--save', handoff)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn('resume this', run(start, '--resume', handoff).stdout)
        self.assertNotIn('checked ', run(start).stderr)
        self.assertNotEqual(run(start, '--save', handoff).returncode, 0)
        draft.write_text('changed')
        self.assertNotEqual(run(start, '--resume', handoff).returncode, 0)
        end = run('agents/tools/session_end.py', 'HEAD')
        self.assertIn('out of scope:', end.stdout)
        self.assertEqual(end.returncode, 1)
        self.assertNotIn('checked ', end.stderr)
        subprocess.run(['git', 'add', 'docs/draft.md'], cwd=repo, check=True)
        hook = subprocess.run(['bash', '.githooks/pre-commit'], cwd=repo, text=True, capture_output=True)
        self.assertEqual(hook.returncode, 1)
        self.assertIn('[D3]', hook.stdout)
        self.assertEqual(hook.stderr.count('checked '), 1)

    def test_focused_start(self):
        repo = self.root/'repo'
        subprocess.run(['git', 'init', '-qb', 'dev', repo], check=True)
        (repo/'agents/tools').mkdir(parents=True)
        (repo/'agents/plans').mkdir()
        (repo/'docs/gates').mkdir(parents=True)
        shutil.copy(TOOLS/'session_start.py', repo/'agents/tools')
        (repo/'docs/README.md').write_text(
            '### 移植の範囲ごと\n| Sensor | — | 未着手 |\n### ゲート\n'
            '[sensor](gates/2026-01-01-sensor-start.md)\n'
            '## 2. 次の作業\nunrelated work\n### 人の判断を待っているもの\n'
            '- [sensor](gates/2026-01-01-sensor-start.md) 許容誤差\n## 3. 文書\n')
        (repo/'docs/gates/2026-01-01-sensor-start.md').write_text('状態: 下書き\n')
        (repo/'agents/plans/sensor.md').write_text(
            '状態: 草案\n元資料: [spec](../../docs/sensor-definition.md)\n## 2. 背景\nBL-123')
        (repo/'docs/sensor-definition.md').write_text('BL-345')
        ledger = repo/'docs/bug-ledger.md'
        row = '| BL-123 | 仮説 | (a) | 測定 | 根拠 | — |'
        ledger.write_text(row+'\n| BL-1234 | unrelated |\n')
        subprocess.run(['git', '-c', 'user.name=test', '-c', 'user.email=a@example.org',
                        'commit', '--allow-empty', '-qm', 'fixture'], cwd=repo, check=True)

        def start(*args):
            return subprocess.run([sys.executable, '-B', 'agents/tools/session_start.py', *args],
                                  cwd=repo, input='resume', text=True, capture_output=True)
        result = start('--scope', 'sensor')
        self.assertEqual(result.returncode, 0, result.stderr)
        for text in ['agents/plans/sensor.md', '未着手', '草案', 'docs/sensor-definition.md',
                     'docs/gates/2026-01-01-sensor-start.md', '下書き', '許容誤差', 'BL-123', 'BL-345']:
            self.assertIn(text, result.stdout)
        self.assertNotIn('unrelated', result.stdout)
        result = start('--bug', 'BL-123')
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn(row, result.stdout)
        self.assertNotIn('unrelated', result.stdout)
        for args in [('--scope', '../docs'), ('--scope', 'absent'), ('--bug', 'BL-99'),
                     ('--bug', 'BL-123', '--scope', 'sensor')]:
            self.assertNotEqual(start(*args).returncode, 0)
        handoff = self.root/'note'
        self.assertEqual(start('--save', handoff).returncode, 0)
        resumed = start('--resume', handoff, '--scope', 'sensor')
        self.assertEqual(resumed.returncode, 0, resumed.stderr)
        self.assertIn('BL-345', resumed.stdout)
        self.assertNotIn('unrelated', resumed.stdout)
        scoped = self.root/'scoped'
        self.assertEqual(start('--scope', 'sensor', '--save', scoped).returncode, 0)
        resumed = start('--resume', scoped)
        self.assertEqual(resumed.returncode, 0, resumed.stderr)
        self.assertIn('BL-345', resumed.stdout)
        self.assertIn('resume', resumed.stdout)
        self.assertNotIn('unrelated', resumed.stdout)
        self.assertNotIn('unrelated', (scoped/'session.json').read_text())
        by_id = self.root/'by-id'
        self.assertEqual(start('--bug', 'BL-123', '--save', by_id).returncode, 0)
        self.assertIn(row, start('--resume', by_id).stdout)
        self.assertNotIn(row, start('--resume', by_id, '--scope', 'sensor').stdout)
        self.assertNotEqual(start('--bug', 'BL-999', '--save', self.root/'missing').returncode, 0)
        ledger.write_text(row+'\n'+row)
        self.assertNotEqual(start('--bug', 'BL-123').returncode, 0)
        subprocess.run(['git', 'switch', '-q', '--detach'], cwd=repo, check=True)
        self.assertNotEqual(start('--scope', 'sensor').returncode, 0)

    def test_real_decisions(self):
        for action in ('port', 'golden', 'tolerance'):
            self.assertTrue(approved(action, 'preprocess'), action)
            self.assertTrue(approved(action, 'estimator'), action)
        self.assertTrue(approved('fix', 'BL-015'))
        self.assertTrue(approved('fix', 'BL-006'))
        self.assertTrue(approved('fix', 'BL-002'))
        self.assertFalse(approved('fix', 'BL-003'))

    def test_review_scope(self):
        import session_start
        import review
        from unittest.mock import patch
        repo = self.root/'repo'
        repo.mkdir()
        def git(*args):
            subprocess.run(['git', *args], cwd=repo, check=True, capture_output=True)
        git('init')
        (repo/'file').write_text('base')
        git('add', 'file')
        git('-c', 'user.name=test', '-c', 'user.email=a@example.org', 'commit', '-m', 'hidden')
        (repo/'file').write_text('edit')
        (repo/'new').write_text('added')
        dest = self.root/'review'
        with patch.object(session_start, 'ROOT', repo), patch.object(review, 'ROOT', repo):
            self.assertEqual(extra('HEAD', ['file']), {'new'})
            create('HEAD', dest, 'spec', 'safety')
        diff = (dest/'changes.patch').read_text()
        self.assertIn('+added', diff)
        self.assertIn('+edit', diff)
        self.assertNotIn('hidden', diff)

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)

    def test_roles(self):
        self.assertEqual(check(), [])
        for folder in ('.agents', '.claude', '.codex'):
            shutil.copytree(ROOT/folder/'agents', self.root/folder/'agents')
        (self.root/'AGENTS.md').touch()
        (self.root/'CLAUDE.md').symlink_to('AGENTS.md')
        self.assertFalse(check(self.root))
        (self.root/'.agents/agents/reviewer.md').unlink()
        self.assertTrue(check(self.root))
        self.assertFalse(check(self.root, sync=True))
        source = self.root/'.claude/agents/locator.md'
        source.write_text(source.read_text().replace('description: ', 'description: 改訂 '))
        self.assertTrue(check(self.root))
        self.assertFalse(check(self.root, sync=True))
        for dest in ['.codex/agents/locator.toml', '.agents/agents/locator.md']:
            self.assertIn('改訂 ', (self.root/dest).read_text())
        self.assertFalse(check(self.root))

    def test_gate(self):
        gates = self.root/'docs/gates'
        gates.mkdir(parents=True)
        gate = gates/'2026-01-01-x-start.md'
        gate.write_text('状態: 下書き\n## 8. 判定\n人の承認 golden x\n')
        self.assertTrue(approved('golden', 'x', self.root))
        self.assertFalse(approved('port', 'x', self.root))
        plan = self.root/'agents/plans/x.md'
        plan.parent.mkdir(parents=True)
        plan.write_text('状態: 承認済み\n')
        gate.write_text('状態: 判定済み(日付)\n## 8. 判定\n人の判定 着手通過 x\n')
        self.assertTrue(approved('port', 'x', self.root))
        gate.write_text('状態: 判定済み(日付)\n## 8. 判定\n人の判定: 着手ゲートを通過。\n')
        self.assertTrue(approved('port', 'x', self.root))
        self.assertFalse(approved('golden', 'x', self.root))
        gate.write_text('状態: 判定済み(日付)\n## 8. 判定\n人の条件付き承認を確定した。**対象の着手ゲートは通過。**\n')
        self.assertTrue(approved('port', 'x', self.root))
        gate.write_text('状態: 下書き\n## 8. 判定\n人の条件付き承認を確定した。**対象の着手ゲートは通過。**\n')
        self.assertFalse(approved('port', 'x', self.root))
        gate.write_text('状態: 判定済み(日付)\n## 8. 判定\n人の条件付き承認を確定した。判定待ち。\n')
        self.assertFalse(approved('port', 'x', self.root))
        gate.write_text('状態: 判定済み(日付)\n## 8. 判定\n人の条件付き承認を確定した。着手ゲートは不通過。\n')
        self.assertFalse(approved('port', 'x', self.root))
        gate.write_text('状態: 下書き\n## 8. 判定\n判定待ち。\n')
        self.assertFalse(approved('port', 'x', self.root))
        gate = gates/'2026-02-02-c-complete.md'
        gate.write_text('状態: 判定済み(日付)\n## 8. 判定\n人の判定: C の完成ゲートを通過。最終評価データの封印を解く。\n')
        self.assertTrue(approved('final', 'C', self.root))
        gate.write_text('状態: 判定済み(日付)\n## 8. 判定\n人の判定: C の完成を保留。\n')
        self.assertFalse(approved('final', 'C', self.root))

    def test_ledger(self):
        (self.root/'docs').mkdir()
        ledger = self.root/'docs/bug-ledger.md'
        for state, result in [('仮説', False), ('分類済み', True)]:
            ledger.write_text(f'| BL-123 | {state} | (a) | 内容 | 根拠 | B で直す |\n')
            self.assertEqual(approved('fix', 'BL-123', self.root), result)

        for text in ['保留(B で直すかの最終判断は別途)', 'B で直すか未定', 'B で直す。撤回し保留']:
            ledger.write_text(f'| BL-123 | 分類済み | (a) | 内容 | 根拠 | {text} |\n')
            self.assertFalse(approved('fix', 'BL-123', self.root))

    def test_short_output_preserves_evidence(self):
        env = dict(os.environ, AI_TOOL='test', AI_MODEL='test', AI_ROLE='test')
        for status in (0, 1):
            dest = self.root/str(status)
            quiet = "print('noise' * 5000)"
            message = ("PASS ivox_add: 0/32 records differ" if not status else
                       "ERROR: case 7\nexpected: 1\nactual: 2")
            program = f"{quiet}; print({message!r}); {quiet}; print('test.c: warning: unused'); exit({status})"
            run = subprocess.run([sys.executable, '-B', TOOLS/'evidence.py', dest,
                                  sys.executable, '-c', program], env=env, capture_output=True, text=True)
            self.assertEqual(run.returncode, status, run.stderr)
            self.assertIn(message, run.stdout)
            self.assertIn('warning lines=1', run.stdout)
            self.assertLess(len(run.stdout), 2000)
            self.assertEqual((dest/'logs/command.log').read_text().count('noise'), 10000)

    def test_record(self):
        dest = self.root/'record'
        cmd = [sys.executable, '-B', str(TOOLS/'evidence.py')]
        env = dict(os.environ, AI_TOOL='test', AI_MODEL='test', AI_ROLE='test')
        self.assertEqual(subprocess.call(cmd+[dest, sys.executable, '-c', 'exit(3)'], env=env), 3)
        self.assertEqual(subprocess.call(cmd+['--verify', dest]), 0)
        (dest/'results.json').write_text('changed')
        self.assertEqual(subprocess.call(cmd+['--verify', dest]), 1)


if __name__ == '__main__':
    unittest.main()
