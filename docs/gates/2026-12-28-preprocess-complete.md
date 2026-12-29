# ゲート: 前処理の範囲の完了(2026-12-28)

状態: 判定済み(2026-12-29)
判定の基準: [計画書](../rust-reimplementation-verification-plan.md) フェーズ3の完了条件(範囲ごと: 前処理)
対象のコミット: `dev` の `4b77f1e`(土台 `56af7b7`、記録 `3eabc08`、文書整理 `d8f40d3`、事前登録 CPU・表記更新 `e4592ca`)

手順は [docs/README.md](../README.md) の5節「ゲートの手順」。判定の後は書き換えない。

## 1. 検査スクリプト

`python3 -B tests/docs/check_docs.py`: 終了 0(`checked 44 documents, 0 findings`)。`python3 -B tests/docs/test_check_docs.py`: 終了 0(`Ran 22 tests`, `OK`)。

## 2. 判定の基準ごとの状況

| 基準 | 状況 | 根拠 |
| --- | --- | --- |
| L1 テストを満たす | 満たす | `rust/pointlio-preprocess/tests/preprocess_l1.rs` 12/12 PASS(`pointlio-math` 24/24 PASS と併せて全件通過)。実装前の L1 Red(0 passed, 9 failed)も確認済み([実施記録](../../agents/records/preprocess.md)) |
| L2 部品ゴールデン(5 部品)を通る | 満たす | `golden/preprocess/`(`f196e5e`)に対し `rust/run_preprocess_golden.sh` 終了 0(`s2a_avia 0/32`, `s2a_ouster 0/33`, `s2b_downsample 0/32`, `s3a_imu_init 0/32`, `s3b_init_attitude 0/42`)。Red(`nan` 終了 2、`zero` 終了 1 全 5 部品 FAIL)確認済み |
| L2 開発用 2 本の実トレース(S2a〜S3b)を通る | 満たす | `rust/run_preprocess_trace_replay.sh` で `avia-quick-shack`(`s1a_imu=9953, s2a=491, s2b=490, s3a=3, s3b=1`)と `ouster-nc-quad-easy`(`s1a_imu=19902, s2a=1991, s2b=1991, s3a=5, s3b=1`)の全件一致・照合器 `0 differ`。4 段階リプレイ Red(`s2a`/`s2b`/`s3a`/`s3b` すべて終了 1)確認済み |
| 移植規約(`unsafe`・外部依存・再現性・最適化不変性) | 満たす | `#![deny(unsafe_code)]` で `unsafe` 0 件・0 行、外部依存クレートなし(`pointlio-math` のみ)、debug/release 5 ファイル `cmp` バイト一致、`clippy -D warnings` 0 警告、`fmt --check` 通過、`src/`・`include/`・`golden/`・`rust/pointlio-math/` 非変更。再現環境: `point-lio-rust`(`sha256:1aec8ce20e45…`)、土台 `point-lio-noetic:pinned`(`sha256:4ffccd04…`)、`rustc 1.99.0`、`Cargo.lock`(`4b77f1e`)、`OMP_NUM_THREADS=1`、`AMD Ryzen 9 9900X 12-Core Processor`([実施記録](../../agents/records/preprocess.md)) |

## 3. 実績

- `rust/pointlio-preprocess` クレート(S2a・S2b・S3a・S3b、PLIN/ROS1 デコーダ)および実行スクリプト(`rust/run_preprocess_golden.sh`、`rust/run_preprocess_trace_replay.sh`)を実装した(`4b77f1e`)。
- L1 Red・部品ゴールデン Red(`nan`/`zero`)・4 段階実トレースリプレイ Red(`s2a`/`s2b`/`s3a`/`s3b`)を確認した。
- 最終検証で L1(12/12 + 24/24)、5 部品ゴールデン(全 0 differ)、開発用 2 本実トレース(全件一致・照合器 0 differ)、debug/release バイト一致、`clippy`/`fmt`/`unsafe` 0 件を確認した([実施記録](../../agents/records/preprocess.md))。

## 4. 見通し

- 本ゲート通過後、[preprocess.md](../../agents/plans/preprocess.md) を `完了` とし、[docs/README.md](../README.md) の前処理の移植欄を `完了` に更新して、次の範囲 `iVox` の着手準備へ進む。
- 主なリスク: 本範囲単独の検証は完了。イベントループ結合時に、`restore_initialization` を挟まない複数フレーム連続の `ImuProcess` 状態遷移(BL-013 の蓄積・`after_imu_init` 遷移を含む)、`PointCloud2` の非正準レイアウト経路、および S3b の状態全体・`cov` を通した不変性を結合トレースで再確認する。

## 5. 判断事項(確定済み)

2026-12-29、人の判断で以下を承認・確定した:

1. **前処理の範囲の完了ゲート通過判定**: 上記 2 節の実績および 7 節の独立レビュー(必須 0 件)・文書監査結果をもって前処理の範囲(S2a・S2b・S3a・S3b)の完了ゲートを**通過**とし、[preprocess.md](../../agents/plans/preprocess.md) を `完了`、[docs/README.md](../README.md) の前処理の移植欄を `完了` とした。
2. **文書監査の要判断 8 件(J1〜J8)と非判断 12 件(N1〜N12)**: すべて推奨案どおり実施した(事前登録の CPU 比較境界・表記更新は専用コミット `e4592ca`、方針決定は[計画書の決定事項(2026-12-29)](../rust-reimplementation-verification-plan.md#決定事項2026-12-29人の判断)に記録)。

## 6. 台帳の滞留と持ち越した未検証事項

仮説のままの項目(起票日から 2026-12-29 までの日数、計 8 件。BL-005 は 2026-12-29 に範囲外保留の運用統一で `分類済み` へ変更):

| 項目 | 起票 | 日数 | 決定 |
| --- | --- | --- | --- |
| BL-014・016・019・021・023・025・026・027(計 8 件) | 2026-11-01 | 58 | なし |

持ち越した未検証事項・改善候補:

- 範囲外のセンサ/モード(`VELO16`・`HESAIxt32`・`cut_frame`・`con_frame`・`space_down_sample: false`・`imu_en: false`・`extrinsic_est_en: true`・big-endian `PointCloud2`)。
- B の変種(V1〜V4)どうしの本範囲の 1 ステップの差。
- 他 CPU・他コンパイラ環境での再現(2026-10 の Ryzen 7 7700X 測定とは別機体。最終比較・変種測定は同一機体で実施)。
- イベントループ結合後の全体挙動(連続 `ImuProcess` 状態遷移・非正準 `PointCloud2`・S3b 状態全体/`cov` 不変性)。
- 独立レビューのコード／スクリプト側改善候補(イベントループ／ファズ対応時へ持ち越し): `run_preprocess_trace_replay.sh` の再現性メタデータ(`source-diff.patch`・`source-SHA256SUMS`・`python-version.txt`・`stub.txt`・`comparison-exit.txt`・`omp-num-threads.txt`)、`PlinReader::next_record` の `payload_len` OOM 防御、軽微 4 件(`xxhash64` 32B 以上テストベクトル、S1a/S1b 検証強化、`assign_nan` アサート、簡易 YAML パーサ/`git diff HEAD --binary`、`leaf_size <= 0` フォールバック記述)。

## 7. レビューと文書の監査

### 7.1 実装時の差分レビュー(2026-12-28)
文脈を持たない独立 subagent(`Preprocess Diff Reviewer`、`research` 役割)が `rust/pointlio-preprocess` と実行スクリプトを実コード・仕様・ルールと照合レビューした。必須 4 件・推奨 5 件・軽微 4 件が指摘され、すべて修正して全検証を再通過した(`4b77f1e`。一覧と対応は [実施記録](../../agents/records/preprocess.md#独立レビューpreprocess-diff-reviewerと対応))。

### 7.2 完了ゲート独立レビュー(2026-12-29、手順 5)
文脈を持たない独立 subagent(`Preprocess Gate Reviewer`、`research` 役割)が本ゲート記録と `4b77f1e` 最終版・スクリプト・仕様・基準を照合レビューした。**必須 0 件**・推奨 3 件・軽微 4 件:

| 区分 | 内容 | 対応 |
| --- | --- | --- |
| 推奨 1 | `run_preprocess_trace_replay.sh` の再現性メタデータ欠落と、本ゲート §2 の再現環境根拠不足 | 本ゲート §2 に再現環境を追記。スクリプト側の記録追加は §6 持ち越しに記載 |
| 推奨 2 | 本ゲート §4「主なリスク」の表現が実トレース未確認境界と曖昧 | 本ゲート §4 および [preprocess.md](../../agents/plans/preprocess.md) 引き継ぎ欄を具体化 |
| 推奨 3 | `PlinReader::next_record` の `payload_len` 無検査確保(ファズ時 OOM 懸念) | §6 および [preprocess.md](../../agents/plans/preprocess.md) の次回改修(イベントループ／ファズ対応時)へ持ち越し |
| 軽微 1〜4 | `xxhash64` 自己検査ベクトル、S1a/S1b 検査、stub 表示、`assign_nan` アサート、簡易 YAML パーサ、非正 `leaf_size` 分岐 | 同上(§6 持ち越し) |

### 7.3 文書の監査(2026-12-29、手順 5)
`doc-auditor` 3 観点(`事実との一致`・`文書どうし`・`読み手`)を並列実行し、フェーズ0終了ゲート(`f22c2fe`)以降に変更された 14 文書を監査した(要判断 J1〜J8、非判断 N1〜N12。なお `effct_feat_num`/`effect_num_k` と `scan_pub_en`/`scan_publish_en` は実コード裏取りで別変数/YAML キーと確認し誤検知として除外)。人の承認のもと全件対応済み:

- **要判断(J1〜J8)**: J1 事前登録 CPU 境界更新(`e4592ca`)、J2 台帳 BL-024 へ C 停止方針追記、J3 BL-005 を `分類済み` へ統一・台帳冒頭に例外注記、J4 計画書 2026-12-28 決定事項の `J1〜J4` 表記衝突解消と 5 番のリンク化、J5 `docs/README.md` 節目表の BL-002 TSan 範囲明記、J6 チェックリスト TSan へ到達姿勢数追記、J7 本節のレビュー・監査記録追記とプラン手順 8 整合、J8 `trace-format.md` へ v6 本文据え置き・現行参照注記。
- **非判断(N1〜N12)**: プラン行番号(`506〜523`)・照合器構成・`blind`/`det_range`・検証手順・未検証範囲の整合、`preprocess-definition.md` の `filter_field_name_` 前提・L1 上限式・`NONE (0xFFFFFFFF)` 表記、`AGENTS.md` の Rust 3 行分割・前提・Red・上書き警告、`golden/preprocess/README.md` の上書き警告・入口コマンド、`records/preprocess.md` の `--stub` 対象・コマンド、`docs/README.md` の判断待ち・正本一元化・ゲート手順補強、`state-definition.md` §9 のリンク化、`preprocess-tolerance-proposal.md`・計画書の履歴表現整備、`CLAUDE.md`→`AGENTS.md`・`サブエージェント`→`subagent`・`b_first_frame_`/`imu_need_init_`・`velody16` への表記統一。

## 8. 判定

2026-12-29、人の判定: **前処理の範囲の完了ゲートを通過**。[preprocess.md](../../agents/plans/preprocess.md) を `完了` とし、[docs/README.md](../README.md) の前処理の移植欄を `完了`・ゲートの表を `通過`・次の作業を iVox の範囲の着手準備へ更新した。あわせて確定した J1〜J8 の決定は[計画書の決定事項(2026-12-29)](../rust-reimplementation-verification-plan.md#決定事項2026-12-29人の判断)に記録した。
