# ゲート: iVox の範囲の完了(2026-12-29)

状態: 判定済み(2026-12-29)
判定の基準: [計画書](../rust-reimplementation-verification-plan.md) フェーズ3の完了条件(範囲ごと: iVox)
対象のコミット: 本記録と同じ `feat/pointlio-ivox` の移植コミット(土台 `dev` の `eacf466`)

手順は [docs/README.md](../README.md) の5節「ゲートの手順」。判定の後は書き換えない。

## 1. 検査スクリプト

`python3 -B tests/docs/check_docs.py`: 終了 0(`checked 54 documents, 0 findings`)。`python3 -B tests/docs/test_check_docs.py`: 終了 0(`Ran 22 tests`, `OK`)。`python3 -B tests/docs/check_agent_config.py`: 終了 0(`agent configuration: OK`)。

## 2. 判定の基準ごとの状況

| 基準 | 状況 | 根拠 |
| --- | --- | --- |
| L1 テストを満たす | 満たす | `rust/pointlio-ivox/tests/ivox_l1.rs` 16/16 PASS(`pointlio-math` 24/24・`pointlio-preprocess` 12/12 と併せて全 52 件通過)。実装前 L1 Red(終了 101、`1 passed; 15 failed`)も確認済み([実施記録](../../agents/records/ivox.md)) |
| L2 部品ゴールデン(5 部品)を通る | 満たす | `golden/ivox/`(`e62e05e`)に対し `rust/run_ivox_golden.sh` 終了 0(`ivox_add_lru 0/33`, `ivox_knn 0/36`, `point_body_to_world 0/32`, `s3c_init_map 0/24`, `s8_map_incremental 0/33`)。Red(`nan` 終了 2、`zero` 終了 1 全 5 部品 FAIL)確認済み |
| L2 開発用 2 本の実トレース(S3c・S7 近傍・S8)を通る | 満たす | `rust/run_ivox_trace_replay.sh` で `avia-quick-shack`(2,477,386 レコード、S3c 1 回、S7 400,712 回・401,504 点、S8 487 回)と `ouster-nc-quad-easy`(28,661,844 レコード、S3c 1 回、S7 4,751,156 回・12,804,405 点、S8 1,985 回)がともに不一致 0 件。段階別 Red(`s3c`/`s7`/`s8` すべて終了 1、該当段階のみ不一致 1 件)確認済み |
| 移植規約(`unsafe`・外部依存・再現性・最適化不変性) | 満たす | `#![deny(unsafe_code)]`・`[lints.rust] unsafe_code = "deny"` で `unsafe` 0 件・0 行、外部依存クレートなし(`pointlio-math` のみ)、debug/release 5 ファイル `cmp` バイト一致、`clippy -D warnings` 0 警告、`fmt --check` 通過。再現環境は `point-lio-rust`、土台 `point-lio-noetic:pinned`、`rustc 1.99.0`、`OMP_NUM_THREADS=1`、AMD Ryzen 9 9900X 12-Core Processor。`rust/Cargo.lock` の SHA256 は `9e14c9e6de288fa7e31f8119701df0cf7044d39b4d8d440a521bfc75cc84b671`。詳細は[実施記録](../../agents/records/ivox.md) |

## 3. 実績

- `rust/pointlio-ivox` クレート(`IVox`・`pointBodyToWorld`・S3c `init_map_frame`・S8 `MapIncremental`・`xxHash64`・`PLIVXG01` v1 デコーダ/エンコーダ)および実行スクリプト(`rust/run_ivox_golden.sh`、`rust/run_ivox_trace_replay.sh`)を実装した。
- L1 Red・部品ゴールデン Red(`nan`/`zero`)・3 段階実トレースリプレイ Red(`s3c`/`s7`/`s8`)を確認した。
- 最終検証で L1(16/16 + 24/24 + 12/12)、5 部品ゴールデンと開発用 2 本の実トレース(不一致 0 件)、debug/release の 5 ファイルのバイト一致、`clippy -D warnings` 0 警告、`fmt --check` 通過、`unsafe` 0 件・0 行を確認した([実施記録](../../agents/records/ivox.md))。

## 4. 見通し

- この判定に伴う文書の更新は [docs/README.md のゲートの手順](../README.md#ゲートの手順) 6 に従う。
- 主なリスク: 本範囲単独の検証は完了。推定器・イベントループ結合時には、S7 全体の平面フィット・残差・更新分岐・`h_model_output` への接続、および連続フレームでの `init_map` 状態遷移を結合トレースで再確認する。

## 5. 判断待ち

判断待ちは解消した。完了ゲートと `dev` 統合、文書監査、R3 修正差分の再レビューに関する決定は [§8](#8-判定) を参照。

## 6. 台帳の滞留と持ち越した未検証事項

仮説のままの項目(起票日から 2026-12-29 までの日数、計 6 件):

| 項目 | 起票 | 日数 | 決定 |
| --- | --- | --- | --- |
| BL-014・016・019・023・025・027(計 6 件) | 2026-11-01 | 58 | なし |

持ち越した未検証事項:

- 範囲外のモード・経路は [iVox の定義 §1.2](../ivox-definition.md#12-範囲外の経路) を参照。
- B の変種(V1〜V4)どうしの本範囲の 1 ステップの差。
- 実データでの `CENTER`・`NEARBY18`・`NEARBY26` および大規模 `capacity` 退避(正準設定は `NEARBY6`、`capacity = 1000000`)。
- 他 CPU・他コンパイラ環境での再現確認。
- 推定器・イベントループ結合後の全体挙動、性能計測。

BL-021 の `curvature`・法線は未使用と仕様に固定した([着手ゲート §8](2026-12-29-ivox-start.md#8-判定))。

## 7. レビュー

### 7.1 完了前差分レビュー(R3、2026-12-29)

文脈を持たない独立 subagent(`reviewer`、`iVox R3 Diff Reviewer`)が `eacf466` からの固定差分をレビューし、**必須 1 件・推奨 2 件・軽微 5 件**を指摘した。F-01〜F-04 の修正と再検証は[実施記録](../../agents/records/ivox.md#r3-独立差分レビューと修正)、再レビューの判断は [§8](#8-判定) に記録した。

| ID | 区分 | 要旨 | 対応 |
| --- | --- | --- | --- |
| F-01 | 必須 | `ivox_trace_replay.rs` に非有限値(`NaN`/`Inf`)の終了 2 検査が欠落 | `S3c OUT`・`S7 OUT` の期待/算出浮動小数点へ `is_finite()` 検査(終了 2)を追加 |
| F-02 | 推奨 | `skip_string_stream` / `S3c` / `ivox_golden.rs` の事前確保前バイト長検証不足 | `file_len`・64 KiB 上限と残りバイト長検証を追加 |
| F-03 | 推奨 | `S7` IN/OUT の `selected` 一致・全 `pending_*` 排他・EOF 時バッファ空検証不足 | 3 点すべて追加 |
| F-04 | 軽微 | `cargo build` 失敗終了コード `1` が不一致と重複 | `run_ivox_golden.sh`・`run_ivox_trace_replay.sh` を `exit 2` に変更 |
| F-05 | 軽微 | `--stub s3c\|s7\|s8` は比較直前ローカル値摂動(波及テストではない) | 記録へ注記(設計妥当) |
| F-06 | 軽微 | 整数専用 2 部品の単体指定 + `POINTLIO_IVOX_STUB=nan` は終了 1 | [主要コマンド](../../agents/commands.md) に注記(7.2 節 N12) |
| F-07 | 軽微 | 簡易 YAML パーサはインラインコメント・多段ネスト非対応 | 前提として許容(将来必要なら改善) |
| F-08 | 軽微 | L1 境界テスト余白(複数点セル退避、`capacity = 0`、API 経由 `PidRangeError` 等) | 持ち越し改善候補 |

### 7.2 文書の監査(`doc-auditor` 3 並列、2026-12-29)

`doc-auditor` 3 観点(`事実との一致`: 要判断 1・非判断 6、`文書どうし`: 要判断 2・非判断 11、`読み手`: 要判断 0・非判断 13)を並列実行し、`feat/pointlio-ivox` で追加・更新した 5 文書を監査した。重複を整理した指摘は**要判断 2 件(J1〜J2)・非判断 23 件(N1〜N23)**。指摘は下書き時点の行番号で示し、対応は [§8](#8-判定) に記録する。

**要判断(J1〜J2)**

| 番号 | 対象 | 内容・選択肢 | 推奨 |
| --- | --- | --- | --- |
| J1 | `docs/README.md:30`(フェーズ 3 行) | `③iVox〜⑤イベントループ 未着手` が `最終更新`・ゲート表・判断待ちと矛盾。(a) `③iVox 実装済・完了ゲート判定待ち、④推定器・⑤イベントループ 未着手` / (b) `③iVox 着手可(完了ゲート判定待ち)、④推定器・⑤イベントループ 未着手` | (b)(J2 と合わせゲート通過まで状態語彙を据え置き) |
| J2 | `docs/README.md:42`(`移植(フェーズ3)` 列 iVox 行) | 現在は `着手可`。(a) `完了ゲート判定待ち` の語彙を新設して更新 / (b) 完了ゲート通過までは `着手可` のまま据え置き、判定待ちはゲート表と §2 だけで管理 | (b)(既存の状態語彙を維持) |

**非判断(N1〜N23)**

- **N1** (`docs/README.md:64`): 「次の作業」1 番を `手順 7(R3 レビュー・文書監査・人の判定・dev へマージ)` に更新。推奨: 反映。
- **N2** (`agents/plans/ivox.md:8, 70`): 「承認後に正式書き出し」「承認後の `golden/ivox/`」を `e62e05e` で正式書き出し済み・承認済みに更新。推奨: 反映。
- **N3** (`agents/records/ivox.md:75`, `docs/gates/2026-12-29-ivox-complete.md:47`): 範囲外の列挙を `docs/ivox-definition.md` §1.2 リンク主へ揃え、`BL-021` は「仕様として固定(未使用)」へ分離。推奨: 反映。
- **N4** (`agents/plans/ivox.md:121`): 「比較式の詳細は `records/ivox.md` を参照」を `docs/ivox-definition.md` / `rust/pointlio-ivox/src/bin/ivox_trace_replay.rs` へ修正。推奨: 反映。
- **N5** (`agents/plans/ivox.md:109`): `unsafe` 期待出力を `` `unsafe_code = "deny"`・`#![deny(unsafe_code)]`・ドキュメントコメントのみ(実コード 0 件・0 行) `` に修正。推奨: 反映。
- **N6** (`agents/plans/ivox.md:107`): 実トレース前提条件へ `` `~/data/slamrun-input/<ID>.plin`(SHA256 一致) `` を追記。推奨: 反映。
- **N7** (`agents/plans/ivox.md:66`): 「追加・更新先」一覧に `docs/README.md`・`docs/gates/2026-12-29-ivox-complete.md` を追記。推奨: 反映。
- **N8** (`agents/plans/ivox.md:99, 125`, `docs/gates/2026-12-29-ivox-complete.md:30`): 確定時更新先を `docs/README.md` 5 節「ゲートの手順」6 へ統一し、手順 7 の実施済み/残作業を書き分け。推奨: 反映。
- **N9** (`agents/plans/ivox.md:108`): `(diff -rq 0 差)` を削除し、5 つの `.bin` ファイル名・`cmp` 比較・`golden/ivox/SHA256SUMS` 一致に統一。推奨: 反映。
- **N10** (`agents/plans/ivox.md:97`): メタデータ欄で `comparison-exit.txt` ではなくリプレイ側の `replay-exit.txt` 出力(または省略理由)を明記。推奨: 反映。
- **N11** (`agents/commands.md:22`): `iVox L1` 重複記載を共通行(`agents/commands.md:19`)委譲へ統一(または各範囲行の `-p <crate>` 方針を統一)。推奨: 反映。
- **N12** (`agents/commands.md:22`): `POINTLIO_IVOX_STUB=nan` は整数専用 2 部品(`ivox_add_lru`・`s8_map_incremental`)の単独指定では `zero` フォールバックで終了 1 になる旨を注記(7.1 節 F-06 と同じ)。推奨: 反映。
- **N13** (`agents/plans/ivox.md:40`): LRU 最大保持 `capacity - 1` に `capacity >= 1` 条件を明記。推奨: 反映。
- **N14** (`agents/records/ivox.md:24`, `agents/plans/ivox.md:95`): `cargo generate-lockfile --offline` に `--network none --user "$(id -u):$(id -g)"` と `:rw` マウント対象を明記。推奨: 反映。
- **N15** (`agents/records/ivox.md`, `agents/plans/ivox.md`): 未追跡ファイルは `source-diff.patch` に含まれず `source-SHA256SUMS` のみハッシュ記録される(確定コミット後の再実行で完全再現)旨を注記。推奨: 反映。
- **N16** (`agents/records/ivox.md:20, 29`): `.../scratch/ivox-impl/` を完全パスへ記載し、`step5-red-nan-v2` の再実行時点を注記。推奨: 反映。
- **N17** (`agents/commands.md:22`, `agents/plans/ivox.md:106`): `golden/ivox/README.md` リンク/5 部品名一覧、debug/release の別ディレクトリ `cmp` 手順、Red 終了コード(`nan`: 2 / `zero`: 1)を追記。推奨: 反映。
- **N18** (`agents/commands.md:22`, `agents/plans/ivox.md:107`, `agents/records/ivox.md`): `<Bトレース出力先>` を `<Bトレース出力ディレクトリ>` に明確化し、`records/ivox.md` へ実コマンド例を追記。推奨: 反映。
- **N19** (`docs/gates/2026-12-29-ivox-complete.md:19`): `S7=400712/401504点`・`S7=4751156/12804405点` を `回・点` 表記へ修正。推奨: 反映。
- **N20** (`docs/gates/2026-12-29-ivox-complete.md:20`): §2 に再現環境の要点(`point-lio-rust`・`point-lio-noetic:pinned`・`rustc 1.99.0`・`rust/Cargo.lock` SHA256・`OMP_NUM_THREADS=1`・CPU)を要約記載。推奨: 反映。
- **N21** (`agents/plans/ivox.md:4`): `[iVox の基準](../../docs/ivox-tolerance-proposal.md)` を正本 `[事前登録](../../docs/metrics-preregistration.md)` + 導出/履歴 `ivox-tolerance-proposal.md` へ修正。推奨: 反映。
- **N22** (`agents/records/ivox.md:15, 52, 63`, `agents/plans/ivox.md:120`): `rust/pointlio-ivox/Cargo.toml` パス、`--stub` と `POINTLIO_IVOX_REPLAY_STUB` の対応、`cargo fmt` の Docker 実行形式を明記。推奨: 反映。
- **N23** (`agents/records/ivox.md:37`, `docs/README.md:194`, `docs/gates/2026-12-29-ivox-complete.md:26`): `free list`/`free_list`、`BL-021/BL-026`/`BL-021・026`、`clippy`/`fmt`/`unsafe` 0 件の表記揺れ統一。推奨: 反映。

## 8. 判定

2026-12-29、人の判定で **iVox の範囲(`IVox`・`pointBodyToWorld`・S3c・S8)の完了ゲートを通過**とし、`feat/pointlio-ivox` の `dev` への統合を承認した。

- J1・J2 はともに (b) を採用した。判定前の状態語彙を維持し、通過と同時に [docs/README.md](../README.md) のフェーズ 3 を `3/5 範囲完了`、iVox の移植欄を `完了` に更新した。
- N1〜N23 は全件反映した。N1 は手順 7 を [プラン](../../agents/plans/ivox.md#6-実装順) の完了記録に残し、[次の作業](../README.md#2-次の作業) を推定器の着手準備に進めた。
- R3 修正差分 F-01〜F-04 の独立再レビューは不要と判定した。
