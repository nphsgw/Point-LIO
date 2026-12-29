#!/usr/bin/env python3
"""Contract tests for check_workspace.py and .githooks/pre-commit."""
from datetime import date
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

import check_workspace

REPO_ROOT = Path(__file__).resolve().parents[2]


class CheckWorkspaceTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.write("docs/README.md",
                   "# hub\n\n"
                   "台帳1件(分類済み1)\n\n"
                   "### ゲート\n\n"
                   "| ゲート | 開くきっかけ | 判定の基準 | 記録 |\n"
                   "| --- | --- | --- | --- |\n"
                   "| フェーズ0の終了 | 揃ったとき | 基準 | [2026-12-28(通過・終了)](gates/2026-12-28-p0.md) |\n\n"
                   "**フェーズ0**\n\n"
                   "- [x] item ([spec](spec.md))\n\n"
                   "- [ledger](bug-ledger.md) [prereg](metrics-preregistration.md)\n")
        self.write("docs/gates/2026-12-28-p0.md", "# p0\n\n状態: 判定済み(2026-12-28)\n")
        self.write("docs/spec.md", "# spec\n")
        self.write("docs/bug-ledger.md",
                   "| ID | 状態 | 分類案 | 内容 | 証拠 | 決定 |\n"
                   "| --- | --- | --- | --- | --- | --- |\n"
                   "| BL-001 | 分類済み | (a) | x | 2026-10-01 | 保留 |\n")
        self.write("docs/metrics-preregistration.md",
                   "# prereg\n\n状態: 承認済み。1回改訂\n\n## 改訂履歴\n\n- 2026-10-26(1回目): a\n")
        self.git("init", "-q", "-b", "dev")
        self.git("add", ".")
        self.git("-c", "user.name=t", "-c", "user.email=t@t", "commit", "-q", "-m", "init")

    def git(self, *args, check=True):
        return subprocess.run(["git", "-C", str(self.root), *args],
                              capture_output=True, text=True, check=check)

    def write(self, path, text):
        p = self.root / path
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(text, encoding="utf-8")

    def test_clean_repo_passes_strict(self):
        warnings, infos = check_workspace.run(self.root, today=date(2026, 12, 28))
        self.assertEqual(warnings, [])
        self.assertEqual(infos, [])

    def test_unmerged_branch_touching_readme_and_gitignore_warns(self):
        self.git("checkout", "-q", "-b", "feat/x")
        self.write(".gitignore", "/target/\n")
        with (self.root / "docs/README.md").open("a", encoding="utf-8") as f:
            f.write("\nchange\n")
        self.git("add", ".")
        self.git("-c", "user.name=t", "-c", "user.email=t@t", "commit", "-q", "-m", "x")
        self.git("checkout", "-q", "dev")
        warnings, _ = check_workspace.run(self.root, today=date(2026, 12, 28))
        self.assertEqual(len(warnings), 1)
        self.assertIn("feat/x", warnings[0])
        self.assertIn(".gitignore", warnings[0])
        self.assertIn("docs/README.md", warnings[0])

    def test_merged_stale_branch_is_info_not_warning(self):
        self.git("branch", "old-merged")
        warnings, infos = check_workspace.run(self.root, today=date(2026, 12, 28))
        self.assertEqual(warnings, [])
        self.assertEqual(len(infos), 1)
        self.assertIn("old-merged", infos[0])

    def test_draft_gate_warns(self):
        self.write("docs/gates/2026-12-20-prep.md", "# prep\n\n状態: 下書き\n")
        self.git("add", ".")
        self.git("-c", "user.name=t", "-c", "user.email=t@t", "commit", "-q", "-m", "draft")
        warnings, _ = check_workspace.run(self.root, today=date(2026, 12, 28))
        self.assertTrue(any("2026-12-20-prep.md" in w and "8d old" in w for w in warnings))

    def test_stale_hypothesis_warns(self):
        with (self.root / "docs/bug-ledger.md").open("a", encoding="utf-8") as f:
            f.write("| BL-002 | 仮説 | (b) | y | 2026-11-01 | — |\n")
        self.git("add", ".")
        self.git("-c", "user.name=t", "-c", "user.email=t@t", "commit", "-q", "-m", "hyp")
        warnings, _ = check_workspace.run(self.root, stale_days=30, today=date(2026, 12, 28))
        self.assertTrue(any("1/1 stale 仮説" in w and "oldest=57d" in w for w in warnings))

    def test_phase_complete_without_exit_gate_warns(self):
        text = (self.root / "docs/README.md").read_text(encoding="utf-8")
        self.write("docs/README.md", text.replace("2026-12-28(通過・終了)", "2026-12-28(一部判定済み)"))
        self.git("add", ".")
        self.git("-c", "user.name=t", "-c", "user.email=t@t", "commit", "-q", "-m", "nogate")
        warnings, _ = check_workspace.run(self.root, today=date(2026, 12, 28))
        self.assertTrue(any("Phase 0" in w for w in warnings))

    def test_phase_table_done_without_exit_gate_warns(self):
        self.write("docs/README.md",
                   "# hub\n\n"
                   "台帳1件(分類済み1)\n\n"
                   "### フェーズごとの定義と進捗\n\n"
                   "| フェーズ | 実施時期・並行関係 | 何をするか | 完了条件 | 状態・根拠 |\n"
                   "| --- | --- | --- | --- | --- |\n"
                   "| **フェーズ0: 土台づくり** | 最初 | a | b | **終了**(根拠) |\n\n"
                   "### ゲート\n\n"
                   "| ゲート | 開くきっかけ | 判定の基準 | 記録 |\n"
                   "| --- | --- | --- | --- |\n"
                   "| フェーズ0の終了 | 揃ったとき | 基準 | [2026-12-28(一部判定済み)](gates/2026-12-28-p0.md) |\n\n"
                   "- [spec](spec.md) [ledger](bug-ledger.md) [prereg](metrics-preregistration.md)\n")
        self.git("add", ".")
        self.git("-c", "user.name=t", "-c", "user.email=t@t", "commit", "-q", "-m", "table-nogate")
        warnings, _ = check_workspace.run(self.root, today=date(2026, 12, 28))
        self.assertTrue(any("Phase 0" in w for w in warnings))

    def test_pre_commit_hook_blocks_broken_doc_and_allows_clean(self):
        shutil.copytree(REPO_ROOT / "tests" / "docs", self.root / "tests" / "docs",
                        ignore=shutil.ignore_patterns("__pycache__"))
        hook_dir = self.root / ".githooks"
        hook_dir.mkdir()
        hook = hook_dir / "pre-commit"
        shutil.copy2(REPO_ROOT / ".githooks" / "pre-commit", hook)
        hook.chmod(0o755)
        self.git("config", "core.hooksPath", ".githooks")

        # Broken doc link should be blocked by pre-commit hook
        self.write("docs/spec.md", "[broken](missing.md)\n")
        self.git("add", "docs/spec.md")
        bad = self.git("-c", "user.name=t", "-c", "user.email=t@t", "commit", "-m", "bad", check=False)
        self.assertNotEqual(bad.returncode, 0)
        self.assertIn("[D1]", bad.stdout + bad.stderr)

        # Clean doc should pass pre-commit hook
        self.write("docs/spec.md", "# spec\n\nupdated\n")
        self.git("add", "docs/spec.md")
        good = self.git("-c", "user.name=t", "-c", "user.email=t@t", "commit", "-m", "good", check=False)
        self.assertEqual(good.returncode, 0, good.stderr)


if __name__ == "__main__":
    unittest.main()
