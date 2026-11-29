# 共通の subagent 設定の検証記録

## 2026-11-30 共通設定の動作確認

対象は `71962f2` を基点とした `chore/shared-agent-config` の作業ツリー。共通設定の文書3件と、Codex の未追跡の登録5件を含めた。Codex CLI は 0.172.0、Claude Code は 2.1.294 を使った。

| 確認したこと | 結果 |
| --- | --- |
| 5役の登録 | Codex の TOML を読み込み、両ツールの名前と `description`、Codex から共通の Markdown 本文を参照するパスの一致を確認した |
| Codex CLI の `doc-auditor` | 登録名で3観点の依頼を並列に実行した。3件が完了し、それぞれの出力先に `audit.md` ができた |
| Claude Code の `doc-auditor` | Agent ツールで登録名を指定し、読み手の観点を1件実行した。subagent の完了イベントと `audit.md` を確認した。許可リスト外の Bash コマンドは拒否され、許可された手段で監査が完了した |
| 文書検査 | `python3 -B tests/docs/check_docs.py` は33文書で指摘0件。`python3 -B tests/docs/test_check_docs.py` は13件通過 |
| 監査による変更 | Git の差分と未追跡の登録5件の SHA256 が実行前後で一致した。依頼ログに4件を記録した |

監査した4件を集約し、検証状態の記録1件と手順・文書の修正候補12件を報告した。個別の `audit.md` と統合結果の保存先は `/tmp/pointlio-agent-smoke.pqiELn/`。

未確認の範囲は `investigator`・`locator`・`reviewer`・`verifier` の実起動、実際の `investigator` での worktree の作成と後始末、Claude Code の `SubagentStop` からの削除フックの起動。

## 2026-11-30 監査指摘の修正後の確認

- 5役の TOML を再度読み込み、名前・`description` と共通本文への参照が一致し、各登録が `AGENTS.md` の読み込みを指示することを確認した。
- `/tmp` のテスト用 Git リポジトリで、Codex 手順の detached worktree を作成した。指定した HEAD と一致し、作業ツリーがクリーンで、HEAD のコミットをブランチから辿れることを確認してから削除した。
- 同じリポジトリに削除フックを写し、JSON を標準入力に渡して直接実行した。クリーンな worktree は削除され、未追跡ファイルがあるものと、その worktree のブランチにだけコミットがあるものは残った。Git の無視ファイルは `git status --porcelain --untracked-files=all` に表示されなかった。
- 文書検査は34文書で指摘0件、契約テストは13件通過した。

worktree とフックはテスト用リポジトリで確認した。修正後の登録は静的に検査した。実起動の結果は上の「共通設定の動作確認」の時点のもの。

## Claude Code の既存の確認記録

- 2026-11-17 に、`CLAUDE.md` の指示が subagent に読み込まれることを確認した。隔離した `investigator` が Bash の heredoc で worktree の外に書く操作は拒否された。
- 2026-11-18 に、隔離した `investigator` 3件の `report.md` への Write は拒否された。試したソース・スクリプト・ログは同じ出力先に保存できた。隔離しない `reviewer` は `review.md` を書けた(6件)。
