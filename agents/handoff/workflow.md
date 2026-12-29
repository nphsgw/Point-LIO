# ツール交代の手順

2026-12-29 承認。直接依頼で専用ログの照合ができず、環境交代で検証証拠も欠けたため、担当と再開方法を共通化する。

通常の作業はリポジトリ直下で次を実行する。スクリプトがない場合も作業場所と対象コミットを依頼と照合する。

```sh
python3 -B agents/tools/session_start.py
```

ローカルの参照を使う。dev との差、他の worktree、未追跡を含む差分、判断待ち、hook を確認する。別の担当の変更を上書きしない。編集担当は worktree ごとに同時に1人。調査専用の detached worktree は依頼書の基点で照合する。R3 は経緯を含む診断・引き継ぎを読まない。

中断時は[ひな形](session-template.md)をリポジトリ外で埋め、双方から読める保存先を指定する。保存先は新規。終了時はプラン・実施記録に必要な事実を残し、メモの利用を終える。

```sh
python3 -B agents/tools/session_start.py --save "$HANDOFF" < "$NOTE"
python3 -B agents/tools/session_start.py --resume "$HANDOFF"
```

7日経過、基点・場所・差分の変更で自動再開を拒否する。session.json と現物を照合し直す。メモは承認の根拠にしない。人の判定は対象・日付・内容をゲート8節、台帳、または対象プランに記録する。未反映なら当人の明示的回答を確認する。

## 分担

Codex・Claude Code・Antigravity のいずれでも依頼単位で担当を指定する。[従来の手順](../codex-handoff.md)の製品固定の分担を以下に読み替える。旧手順の対象条件・禁止事項・R1〜R4 は維持する。

- Planner が設計・指示書を準備する。人がプラン、許容誤差、ゴールデン、評価データ、バグの扱い、ゲートを決める。
- Implementer が Red、実装、検証を担当する。コミットしない。
- Verifier が独立に再実行する。Reviewer は別セッションで差分と基準だけを受け取る。
- Integrator が指摘を裁定し、修正は差し戻す。人の承認後に記録・コミット・統合する。実装者自身で最終レビューを完結させない。

Codex の起動例は旧手順3節。直接依頼も同じ指示書と報告形式を使う。Antigravity は agy agents で登録を確認し、別セッションに共通依頼書を渡す。役割の本文は .claude/agents に置き、権限と隔離は起動側で確認する。

## 承認・証拠・終了の検査

以下の補助ツールはホストの Python 3.11 以上を使う。承認検査は記録の有無を調べる。人の判断を代行せず、未対応の旧書式は原文を確認する。過去の判定済み記録は変更しない。

```sh
python3 -B agents/tools/check_approvals.py port ivox
python3 -B agents/tools/check_approvals.py fix BL-021
python3 -B agents/tools/check_approvals.py tolerance ivox
python3 -B agents/tools/check_approvals.py golden ivox
python3 -B agents/tools/check_approvals.py final C
```

今後は人の明示的回答を記録する際、対象の最新着手ゲート8節に該当する行だけを独立行で記す。例は `人の承認 tolerance ivox`、`人の承認 golden ivox`、`人の判定 着手通過 ivox`。着手には判定済み状態と承認済みプランも照合する。C 完成ゲートは日付の後に -c-complete.md を使い、判定済みの8節に `人の判定 C 完成・封印解除` と記す。修正は台帳の分類済み・再現済みの決定欄が「B で直す」の場合だけ自動認識する。実行前に対象と条件を原文で照合する。

```sh
export AI_TOOL AI_MODEL AI_ROLE
python3 -B agents/tools/evidence.py "$RUN" python3 -B tests/docs/check_docs.py
python3 -B agents/tools/evidence.py --verify "$RUN"
python3 -B agents/tools/session_end.py "$BASE" path/to/test path/to/implementation
python3 -B tests/docs/test_sessions.py
```

担当・モデル・役割を設定し、RUN は双方から見えるリポジトリ外の永続領域で1コマンドごとに新規指定する。RUN の前に対象ごとの `--image タグ`、`--input パス`、`--unverified 未検証事項` を繰り返せる。入力の正準値は別途照合する。コマンドはルートで実行し終了コードを返す。秘密を引数やログに含めない。成果物はコマンドの出力先に RUN/outputs を指定できる。ログ・環境・結果・成果物の SHA256 を検証し、差分・入力・実行条件が違えば再検証する。証拠の欠落は未確認として残す。直接依頼では Red 直後と実装後に別々に保存し、編集順のイベントが取れなければその旨を書き、再現結果と区別する。

終了検査は開始コミット BASE と指示書の許可ファイル全件を指定する。未追跡・ステージ済み・コミット済みを含む差分、文書、3ツールの登録を検査する。状態変化の反映、R1 の HEAD 一致とデータ照合は別途確認する。

## 独立レビューと次回の担当選び

Integrator が R1 で範囲を確認後、新しい外部ディレクトリ REVIEW に基点からの差分を固定する。ステージ前の変更と未追跡も含むため、無関係の変更・機密・経緯を記したファイルが混ざらない作業ツリーで使う。基準には文書と節だけを指定する。

```sh
python3 -B agents/tools/review.py "$BASE" "$REVIEW" "$CRITERIA" "演算順と分岐"
```

渡す前に brief.md と changes.patch の対象を確認する。実装者とは別の新規セッションにこの2点と指定基準だけを渡す。共通 reviewer 本文と[依頼手順](subagent-brief.md)に従う。必要に応じて等価性、安全性、試験の検出力、研究条件を分担する。修正後は新しい差分で再レビューする。

依頼元が既存 dispatch-log.tsv の行と対応する一意な依頼 ID（例は日付と行番号）で、判定後に1回だけ集計用の別表に追記する。既存ログの列は変えない。複数担当からの集計は Integrator が順に記録する。

```sh
METRICS=~/data/slamrun-runs/dispatch-metrics.tsv
python3 -B agents/tools/metrics.py "$METRICS" --add "$ID" "$TASK" "$DIFFICULTY" "$ROLE" "$TOOL" "$MODEL" "$PASS" "$REQUIRED" "$RETURNS" "$REPRODUCED" "$SECONDS_USED" "$TOKENS" "$REWORK"
python3 -B agents/tools/metrics.py "$METRICS"
```

種別・難易度は依頼前に揃える。初回通過と交代起因のやり直しは 1/0。必須指摘数・差し戻し回数・再現件数・所要秒・トークンは整数。測れない値や対象外はハイフン。指摘の種類・根拠は実施記録に残す。結果は種別・難易度・役割・ツール・モデル別の平均（有効件数）。同条件の群で初回通過率、必須指摘、再作業、コストを比較し、次の依頼での担当選択の理由を依頼元が記す。少数例や未測定から順位を決めない。独立性と必要な実行環境を優先する。
