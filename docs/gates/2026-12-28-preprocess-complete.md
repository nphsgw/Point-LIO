# ゲート: 前処理の範囲の完了(2026-12-28)

状態: 下書き
判定の基準: [計画書](../rust-reimplementation-verification-plan.md) フェーズ3の完了条件(範囲ごと: 前処理)
対象のコミット: `feat/rust-preprocess` の `4b77f1e`(土台 `dev` の `56af7b7`)

手順は [docs/README.md](../README.md) の5節「ゲートの手順」。判定の後は書き換えない。

## 1. 検査スクリプト

`python3 -B tests/docs/check_docs.py`: 終了 0(`checked 44 documents, 0 findings`)。`python3 -B tests/docs/test_check_docs.py`: 終了 0(`Ran 22 tests`, `OK`)。

## 2. 判定の基準ごとの状況

| 基準 | 状況 | 根拠 |
| --- | --- | --- |
| L1 テストを満たす | 満たす | `rust/pointlio-preprocess/tests/preprocess_l1.rs` 12/12 PASS(`pointlio-math` 24/24 PASS と併せて全件通過)。実装前の L1 Red(0 passed, 9 failed)も確認済み([実施記録](../../agents/records/preprocess.md)) |
| L2 部品ゴールデン(5 部品)を通る | 満たす | `golden/preprocess/`(`f196e5e`)に対し `rust/run_preprocess_golden.sh` 終了 0(`s2a_avia 0/32`, `s2a_ouster 0/33`, `s2b_downsample 0/32`, `s3a_imu_init 0/32`, `s3b_init_attitude 0/42`)。Red(`nan` 終了 2、`zero` 終了 1 全 5 部品 FAIL)確認済み |
| L2 開発用 2 本の実トレース(S2a〜S3b)を通る | 満たす | `rust/run_preprocess_trace_replay.sh` で `avia-quick-shack`(`s1a_imu=9953, s2a=491, s2b=490, s3a=3, s3b=1`)と `ouster-nc-quad-easy`(`s1a_imu=19902, s2a=1991, s2b=1991, s3a=5, s3b=1`)の全件一致・照合器 `0 differ`。4 段階リプレイ Red(`s2a`/`s2b`/`s3a`/`s3b` すべて終了 1)確認済み |
| 移植規約(`unsafe`・外部依存・再現性・最適化不変性) | 満たす | `#![deny(unsafe_code)]` で `unsafe` 0 件・0 行、外部依存クレートなし(`pointlio-math` のみ)、debug/release 5 ファイル `cmp` バイト一致、`clippy -D warnings` 0 警告、`fmt --check` 通過、`src/`・`include/`・`golden/`・`rust/pointlio-math/` 非変更 |

## 3. 実績

- `rust/pointlio-preprocess` クレート(S2a・S2b・S3a・S3b、PLIN/ROS1 デコーダ)および実行スクリプト(`rust/run_preprocess_golden.sh`、`rust/run_preprocess_trace_replay.sh`)を実装した(`4b77f1e`)。
- L1 Red・部品ゴールデン Red(`nan`/`zero`)・4 段階実トレースリプレイ Red(`s2a`/`s2b`/`s3a`/`s3b`)を確認した。
- 最終検証で L1(12/12 + 24/24)、5 部品ゴールデン(全 0 differ)、開発用 2 本実トレース(全件一致・照合器 0 differ)、debug/release バイト一致、`clippy`/`fmt`/`unsafe` 0 件を確認した([実施記録](../../agents/records/preprocess.md))。

## 4. 見通し

- 本ゲート通過後、[preprocess.md](../../agents/plans/preprocess.md) を `完了` とし、[docs/README.md](../README.md) の前処理の移植欄を `完了` に更新して、次の範囲 `iVox` の着手準備へ進む。
- 主なリスク: なし(本範囲単独の検証は完了)。イベントループ結合時に、`ImuProcess` 初期化前の `S3a IN` や `PointCloud2` デコード経路を結合トレースで再確認する。

## 5. 判断待ち

1. **前処理の範囲の完了ゲート通過判定**: 上記 2 節の実績をもって前処理の範囲(S2a・S2b・S3a・S3b)の完了ゲートを通過とし、[preprocess.md](../../agents/plans/preprocess.md) を `完了`、[docs/README.md](../README.md) の前処理の移植欄を `完了` にしてよいか。

## 6. 台帳の滞留と持ち越した未検証事項

仮説のままの項目(起票日から 2026-12-28 までの日数、計 9 件):

| 項目 | 起票 | 日数 | 決定 |
| --- | --- | --- | --- |
| BL-005 | 2026-10-26 | 63 | 保留(範囲外の設定でだけ起きる) |
| BL-014・016・019・021・023・025・026・027(計 8 件) | 2026-11-01 | 57 | なし |

持ち越した未検証事項:

- 範囲外のセンサ/モード(`VELO16`・`HESAIxt32`・`cut_frame`・`con_frame`・`space_down_sample: false`・`imu_en: false`・`extrinsic_est_en: true`・big-endian `PointCloud2`)。
- B の変種(V1〜V4)どうしの本範囲の 1 ステップの差。
- 他 CPU・他コンパイラ環境での再現。
- イベントループ結合後の全体挙動。

## 7. レビュー

2026-12-28、文脈を持たない独立サブエージェント(`Preprocess Diff Reviewer`、`research` 役割)が `rust/pointlio-preprocess` と実行スクリプトを実コード・仕様・ルールと照合レビューした。必須 4 件・推奨 5 件・軽微 4 件が指摘され、すべて修正して全検証を再通過した(`4b77f1e`。一覧と対応は [実施記録](../../agents/records/preprocess.md#独立レビューpreprocess-diff-reviewerと対応))。修正後の再レビューは未実施(本ゲート判定前の差分確認で実施可)。

## 8. 判定

判定待ち。
