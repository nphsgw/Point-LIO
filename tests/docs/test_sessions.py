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


class Sessions(unittest.TestCase):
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

    def test_ledger(self):
        (self.root/'docs').mkdir()
        ledger = self.root/'docs/bug-ledger.md'
        for state, result in [('仮説', False), ('分類済み', True)]:
            ledger.write_text(f'| BL-123 | {state} | (a) | 内容 | 根拠 | B で直す |\n')
            self.assertEqual(approved('fix', 'BL-123', self.root), result)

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
