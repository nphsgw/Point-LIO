# 開発ルールと手順

交代と役割の割り当ては[共通手順](handoff/workflow.md)を使う。
作業内容に合うルールを読み、変更ごとの設計と検証条件は plans/ へ記録する。

## 作業前に読むルール

複数の領域を変更する場合は、該当するルールをすべて読む。

| 作業 | ルール |
| --- | --- |
| テスト・ゴールデン出力・許容誤差を扱う | [testing.md](rules/testing.md) |
| C++ を Rust へ移植する、数値の等価性を扱う、unsafe を書く | [rust-port.md](rules/rust-port.md) |
| B のバグ修正・挙動を変えない改造・Rust 移植を実装する | [codex-handoff.md](codex-handoff.md)(製品名は共通手順の担当に読み替える) |
| subagent に作業を頼む | [subagent-brief.md](handoff/subagent-brief.md) |

## ルールを足す・変える

仕組み（機能・ルール・手順・検査・記録など）を追加する前に、同じ目的を既存の仕組みで満たせるか、今回の追加で廃止・統合・簡略化できるものがあるかを確認する。追加案に、減らせるものと影響、または減らせない理由を一言添える。依頼範囲外の削減は提案にとどめる。

- 新しいルールは、次の3つをすべて満たすものだけ足す
  1. 自明でない: 慣れた人でも、書かれていなければ間違える
  2. 繰り返す: 同じ間違いが2回以上起きた
  3. 具体的: 守り方が1つに決まる指示である
- 構造の説明(ディレクトリの中身、データの流れ)は書かない。書くのは避けるべき罠である
- エージェントは通常の作業中にルールを書き換えない。追加案は報告に書き、足すかは人が決める。足すときは、理由を添えて専用のコミットにする
- 既存ルールの言い換えや明確化はいつでも歓迎する

## 移植を進める

1. 範囲の着手のゲートを開く([docs/README.md](../docs/README.md) 5節「ゲートの手順」)
2. [プランのひな形](plans/template.md)をコピーし、モジュール名がわかる名前で plans/ に保存する(例: `plans/ivox.md`)。docs/README.md 3節の一覧に足す(足すまで検査 D3 が指摘する)
3. プランを、実装とは別のセッションでレビューする
4. 「新規テストケース」を先にテストへ落とし、Red(失敗)を確認してから実装する
5. 実装後、別セッションで差分をレビューする。渡すのは差分と、判定の基準(プラン・ルール)だけで、実装の経緯は渡さない
6. 完了時にプランの状態・検証結果・未検証の範囲を更新する。範囲の完了のゲートを開き、docs/README.md の1〜2節を同じコミットで直す

## Claude Code と Codex の subagent

Antigravity を含む3ツールで `doc-auditor`・`investigator`・`locator`・`reviewer`・`verifier` を同じ名前で呼べる。共通の作業ルールは `AGENTS.md` にあり、Claude Code は `CLAUDE.md` のリンクから読む。

役割の指示は [`.claude/agents/`](../.claude/agents/) の Markdown 本文に置く。Claude Code は本文を直接読み、Codex の [`.codex/agents/`](../.codex/agents/) と Antigravity の `.agents/agents/` は同じ本文を読むよう指示する。役割の `description` の正本は `.claude/agents/<役割>.md` の YAML ヘッダーとし、変更時は Codex の登録にも同じ文を入れる。

Claude Code は各定義の `model` と `tools` を使う。Codex のモデルと権限は依頼元のセッションの設定に従い、役割ごとの読み書きの範囲は共通の本文と依頼書で指定する。起動と調査専用 worktree の手順は [subagent-brief.md](handoff/subagent-brief.md)、確認した範囲は [設定の検証記録](records/shared-agent-config.md) を見る。

## バグ台帳

疑いは [docs/bug-ledger.md](../docs/bug-ledger.md) で管理する。状態・分類・決定の定義は台帳の冒頭にある。テスト化してよいのは再現済みのものだけ。
