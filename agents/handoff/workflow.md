# 共通の作業手順

Codex・Claude Code・Antigravity の担当を依頼ごとに決める。検証ログの欠落と重複作業を防ぐため、引き継ぎ・実装・レビューを共通化した。コマンドはリポジトリ直下で実行する。

## 開始・中断・再開

対象に応じて1つ選ぶ。特定の作業では全体の進捗と無関係なブランチ情報を省く。

```sh
python3 -B agents/tools/session_start.py --scope ivox
python3 -B agents/tools/session_start.py --bug BL-021
python3 -B agents/tools/session_start.py
```

- `--scope` はプランのファイル名（拡張子なし）。範囲表、プラン冒頭の仕様リンク、プラン・同名の定義文書に現れる台帳 ID、最新の着手・完了ゲートと判断待ちを案内する。実装の可否は原文で確認する。
- `--bug` は台帳の該当行を行番号付きで表示する。
- 引数なしは全体の棚卸し。別 worktree・リモート追跡参照・全体の判断待ちも確認できる。

どの開始方法でも作業場所・基点・hook を確認し、変更があれば `git status --short` で対象を確かめる。スクリプトがない環境でも作業場所と基点を照合する。編集は同じ worktree に同時に1人。調査専用 worktree と独立レビューは[依頼書](subagent-brief.md)の範囲に従う。R3 には診断・引き継ぎを渡さない。

### セッションを切り替える目安

- 同じ手順の実装・デバッグは続ける。手順完了や調査から実装への移行時に、古い差分・仮説が判断を妨げるなら区切る。試行錯誤が続くときは残る仮説と反証を整理して再開する。使用率が分かれば参考にする。
- モジュール変更時は新規セッションで正本から始める。独立レビューは毎回新規とし、実装者のメモは渡さない。
- AI の交代などで未完了の作業を渡すときだけ、[メモ](session-template.md)の必要な項目を外部の NOTE に書く。会話・コード・ログ全文、解決済みの経緯は省き、正本と証拠にはパスと該当箇所で案内する。

HANDOFF は双方から読める新しい外部ディレクトリ。保存時に任意で `--scope` または `--bug` を付けると、再開時に同じ対象を正本から引き直す。対象が未確定なら指定を省く。対象外の下書きや文書検査の失敗は保存を妨げない。再開時に明示した対象を優先する。

```sh
python3 -B agents/tools/session_start.py --save "$HANDOFF" --scope ivox < "$NOTE"
python3 -B agents/tools/session_start.py --resume "$HANDOFF"
```

7日超または場所・ブランチ・HEAD・差分に変更があれば session.json と現物を照合し直す。終了時に必要な事実をプラン・実施記録に移す。メモを承認の根拠にしない。

## 実装を依頼できる条件

| 作業 | Planner が確認する根拠と依頼単位 |
| --- | --- |
| Rust 移植(C) | [着手ゲート](../../docs/README.md#ゲート)通過と承認済みプランの6節の1項目 |
| B のバグ修正 | [台帳](../../docs/bug-ledger.md)で人が B で直すと決めた1件 |
| B の挙動を変えない改造 | 承認済みプランの1項目。無効時の出力が改造前とビット一致することを確認する |

プラン、許容誤差、ゴールデン、評価データ、バグの扱い、ゲートは人が決める。対象・日付・条件はゲート8節、台帳の決定欄またはプランに記録する。未反映なら人の明示的回答を確認する。判定済みのゲートは書き換えない。

必要な項目だけ記録を検索できる。専用の承認行は不要。終了0は過去の記録の検出を示す。実行前に対象・条件・実施済みかを原文で確認する。未判定・記述が曖昧・未対応書式なら原文に戻り、判断がなければ止める。

```sh
python3 -B agents/tools/check_approvals.py port ivox
python3 -B agents/tools/check_approvals.py fix BL-021
python3 -B agents/tools/check_approvals.py tolerance ivox
python3 -B agents/tools/check_approvals.py golden ivox
python3 -B agents/tools/check_approvals.py final C
```

## 実装と検証

1. Planner は[移植の手順](../README.md#移植を進める)と上の条件に沿って[指示書](brief-template.md)をリポジトリ外で埋める。`git status --short` が空であることを確認し、HEAD を控える。
2. Implementer は指示書の範囲でテスト、Red、実装、検証の順に進め、[報告形式](report.schema.json)で返す。コミットしない。Codex CLI の起動・再開は[専用手順](../codex-handoff.md)を使う。
3. 直接依頼では Red と実装後の検証を別々に保存する。検証の出力は指示書の許可範囲に置き、依頼元が双方から読めるリポジトリ外の永続領域に保管する。

```sh
export AI_TOOL AI_MODEL AI_ROLE
python3 -B agents/tools/evidence.py "$RUN" python3 -B tests/docs/test_sessions.py
python3 -B agents/tools/evidence.py --verify "$RUN"
```

ホストの Python 3.11 以上を使い、ツール名・モデル・役割を設定してから上の例を実行する。RUN は1コマンドごとに新規指定する。RUN の前に `--image タグ`、`--input パス`、`--unverified 未検証事項` を必要なだけ指定する。入力は正準値と事前照合する。終了コードと完全なログを残し、画面にはログの場所、警告行数、拾えたテスト集計・部品別結果（末尾8行まで）、失敗時の最初の異常付近（4行まで）を表示する。抜粋で判断できなければ logs/command.log の該当箇所を読む。秘密を引数・ログに含めない。成果物は RUN/outputs に出力できる。保存物の SHA256 を検証し、差分・入力・条件が違えば再検証する。

## レビューと記録

実装者自身で最終レビューを完結させない。Integrator はレビュー中に実装を直さず、通過まで次の実装を依頼しない。R2 と R3 は実装者と別の担当が行う。

1. **R1 範囲**　開始コミット BASE と指示書の許可ファイル全件で下の終了検査を行う。`git diff --stat` と `git status --short`、HEAD が不変であること、禁止事項、[bag・入力ファイルの SHA256](../../docs/evaluation-data.md) を確認し、不一致なら差し戻す。
2. **R2 報告の照合**　Verifier が報告の commands と実行ログを突き合わせ、テスト編集→Red→実装の順を確認する。検証を独立に再実行し、終了コード・結果・Red の落ち方を照合する。報告に対応するコマンドがない、順序が逆、結果の相違、Red の再現失敗は差し戻す。直接依頼で編集履歴を取得できないなど欠けた証拠は未確認と明記し、再現結果と区別する。
3. **R3 独立レビュー**　会話を引き継がない reviewer に固定差分と基準（プランまたは台帳の行、関係するルール）だけを渡す。実装指示書・報告・経緯は渡さない。演算順・分岐・境界・unsafe など正しさの指摘が残れば通さない。
4. **R4 判定**　Integrator が実測可能な指摘を検証し、基準に照らして対応の要否と理由を記録する。

Red の再現には基点の一時コピーにテストだけを重ねる。変更後の作業ツリーを丸ごと使うと実装が混入する。変種にも `git show <基点>:<実装ファイル>` を使う。

R3 の差分は R1 確認後に新しい外部ディレクトリへ固定する。未追跡も含むため、brief.md と changes.patch に範囲外の変更・機密・経緯がないか確認する。修正後は新しい差分で再レビューする。

```sh
python3 -B agents/tools/review.py "$BASE" "$REVIEW" "$CRITERIA" "演算順と分岐"
```

- **通過**　差分・検証結果・未検証範囲を人に示し、承認後に Integrator がコミットする。移植・改造はプランに根拠のコミット、実装での決定、次への引き継ぎを残し、実行結果と R1〜R4 は agents/records/ の同名文書に記録する。状態変更は[更新手順](../../docs/README.md#日々の更新)に従う。
- **B の修正**　修正を単独コミット後、開発用2本で `eval/run_offline.sh` を実行する。修正前の B と OMP_NUM_THREADS を揃え（双方未設定も可）、meta.txt の値と traj.tum・odom.bin・cloud.bin・cloud_frames.txt・params.txt のバイト一致または差を台帳に記録する。記録は別コミットにし、本文に R1〜R4 を残す（`86911cb` と `96c2ca8`）。
- **差し戻し**　元の指示書2〜7節を維持し、ファイル・行・期待・変えないもの・再検証を指定して再開する。Red を取り直さない場合も red の記入内容を指定する。3回目の差し戻しが必要なら人に相談する。
- **停止**　指示書6節の停止条件や人の判断に関わる指摘は人に戻す。ledger_candidates は人が起票を決めてから台帳に書く。

## 終了検査

```sh
python3 -B agents/tools/session_end.py "$BASE" path/to/test path/to/implementation
```

未追跡・ステージ済み・コミット済みを含む変更範囲と3ツールの登録を確認する。文書整合性は[文書コミット時](../../docs/README.md#検査スクリプト)に検査する。subagent の依頼結果は[既存の依頼ログ](subagent-brief.md#改善の記録)に一度だけ記録する。
