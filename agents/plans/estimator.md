# プラン: 推定器(S4i・S5・S6・S4g・S7)

状態: 完了(2026-12-31、[完了ゲート](../../docs/gates/2026-12-31-estimator-complete.md) 通過、[変種測定後の再判定](../../docs/gates/2026-12-31-c-complete.md#8-判定)で完了維持)
元資料: [範囲定義](../../docs/estimator-definition.md)、[計画書 §6](../../docs/rust-reimplementation-verification-plan.md#6-移植を始める条件移す範囲ごと)、[事前登録](../../docs/metrics-preregistration.md)、[トレース仕様](../../docs/trace-format.md)

## 1. 概要

開発用の正準設定で使う 30 次元の予測、IMU 更新、LiDAR 更新を Rust で実行し、B の部品出力と開発用 2 本の B 完全トレースで一致を判定する。

## 2. 背景

数学・前処理・iVox の公開 API を使う。BL-014・BL-016 の決定と B の正常入力での比較結果は [バグ台帳](../../docs/bug-ledger.md) を参照する。承認された B の入力契約を Rust 側で適用する。

## 3. 詳細設計

| B の対象 | Rust での対応案 | 参照 |
| --- | --- | --- |
| `predict`(S4i・S5・S4g)、`reset_cov_output` | `pointlio-math` の予測を呼び、正準設定の過程雑音と初期共分散を構成する。S4i・S4g は `dt` で状態のみ、S5 は正の `dt_cov` で共分散のみを更新する。 | [予測の定義](../../docs/estimator-definition.md#2-状態予測共分散伝播) |
| `h_model_IMU_output` と `update_iterated_dyn_share_IMU`(S6) | 生の角速度・加速度、重力の大きさ、尺度、飽和閾値、雑音、状態と共分散を受ける。飽和に応じて列・行を残す B の演算と 6×6 逆行列を再現する。 | [IMU 更新の定義](../../docs/estimator-definition.md#3-imu-更新s6) |
| `h_model_output` と `update_iterated_dyn_share_modified`(S7) | iVox の変換・近傍列で平面、残差、観測行列を構成する。S8 へは成功時に更新後の状態で再変換した組全体、失敗時に観測時の世界座標点を渡す。近傍列は両方とも観測時の列を引き継ぎ、棄却点分も含む。 | [LiDAR 更新の定義](../../docs/estimator-definition.md#4-lidar-更新s7) |

固定 Eigen の QR と逆行列の演算経路、退化入力の扱いは[B 側の検証](../records/estimator.md#固定-b-の部品基準と数値の確認)に基づく。推定器はフレーム制御やキュー操作の状態を所有せず、時刻差・計測・組の点列を受け取る。クレート分割は `rust/pointlio-estimator`（`pointlio-math` へのパス依存のみ、外部依存なし）とし、S6・S7 用の行列演算（6×6・可変・30×30 逆行列、5×3 列ピボット QR）は完了済みの `pointlio-math` を再開放せず `pointlio-estimator` 内に配置する（手順 2 で確定）。

## 4. テスト影響範囲

数学の予測、前処理、iVox の既存テストを回帰試験に含める。S7 の J3 は B の挿入列から再現した地図と B の入口状態・点列を用い、全呼び出しで観測モデルを実行する。J4 は B が入口共分散を記録した呼び出しで更新まで実行して比較する。許容誤差と閾値例外の正本は事前登録。

## 5. 新規テストケース

| 要件 | 入力 | 期待結果 | 出典 | 種別 |
| --- | --- | --- | --- | --- |
| S6 飽和と加速度尺度 | Avia・Ouster の尺度、飽和の直前・同値・直後、全軸飽和 | マスク・残差・状態・共分散を照合する | B と [IMU の定義](../../docs/estimator-definition.md#3-imu-更新s6) | 単体・部品照合 |
| S7 平面と採否 | 近傍 4/5 点、退化配置、平面残差と選別閾値付近 | 近傍順・平面の成否・採否・`z`・`h_x` を照合する | B と [LiDAR の定義](../../docs/estimator-definition.md#4-lidar-更新s7) | 単体・部品照合 |
| S7 二つの更新式 | 有効点数 0・29・30 | 更新分岐と状態・共分散を照合する。更新の成否ごとに S8 へ渡る組全体の座標点と、棄却点を含む観測時の近傍列を確かめる。 | B と [LiDAR の定義](../../docs/estimator-definition.md#4-lidar-更新s7) | 単体・部品照合 |
| BL-016 | フレームの観測バッファ点数 100,000・100,001 | 上限は受理し、上限超過は採否配列のアクセス前に停止する | [バグ台帳](../../docs/bug-ledger.md) | 単体 |
| 開発用トレースと合成入力 | 開発用 2 本の予測・S6・S7 と、計画書 §3 の条件表のうち推定器を通る合成入力 | B の各段階の入口から再実行し、離散契約と数値を事前登録の規則で照合する | [トレース仕様](../../docs/trace-format.md)、[計画書 §3](../../docs/rust-reimplementation-verification-plan.md#3-故障の条件から入力を設計する) | 結合 |
| 予測と初期値 | S4i・S4g の `dt` と S5 の `dt_cov`、初期共分散の 21・24 添字境界 | 予測で更新対象外の側は一致し、初期共分散の対角ブロックと他の 0 成分が一致する。 | [予測の定義](../../docs/estimator-definition.md#2-状態予測共分散伝播) | 単体・結合 |

S6 の単体試験には片軸と全軸の飽和を含める。

## 6. 実装順

- [x] 手順1: B の L1/L2・再現条件・登録基準での誤り注入を揃え、着手ゲートの判定を受ける。[着手ゲート](../../docs/gates/2026-12-29-estimator-start.md)、[実施記録](../records/estimator.md)
- [x] 手順2: B を出典とする Rust のテストを先に追加し、Red を確認する。既存予測と初期共分散、BL-016 の点数契約を接続する。[実施記録](../records/estimator.md#手順-2-予測初期共分散bl-016-の-rust-接続2026-12-30)
- [x] 手順3: S6 を移植し、尺度・飽和・更新結果を照合する。[実施記録](../records/estimator.md#手順-3-s6-imu-更新の-rust-移植2026-12-30)
- [x] 手順4: S7 の観測と更新を移植し、部品試験と開発用の段階再実行を通す。[実施記録](../records/estimator.md#手順4と手順5の検証2026-12-31)
- [x] 手順5: 独立レビュー、最終検証と[完了ゲート](../../docs/gates/2026-12-31-estimator-complete.md)の判定を行う。

## 7. コミット前テスト実行

| 検証 | 実行場所 | コマンド | 前提条件 |
| --- | --- | --- | --- |
| B の L1 とトレース契約 | リポジトリ直下(Docker とホスト) | `tests/trace/run_trace_tests.sh` | 固定 noetic イメージ、Avia PLIN の SHA256 一致 |
| C の L1 と品質 | リポジトリ直下(Docker) | `rust/run.sh test --release --locked --offline`、`rust/run.sh clippy --release --locked --offline --all-targets -- -D warnings`、`rust/run.sh fmt --all -- --check` | 固定 Rust イメージ、着手判定済み |
| 推定器 L2 と注入 | リポジトリ直下(Docker とホスト) | B 部品照合 `python3 -B tests/trace/compare_estimator_components.py golden/estimator <候補ディレクトリ>`、固定摂動 `python3 -B tests/trace/test_compare_j3_j4.py`。段階再実行は[着手ゲート](../../docs/gates/2026-12-29-estimator-start.md)参照。 | 承認済みゴールデン、B 完全トレースと PLIN の来歴、事前登録 |

手順4の試験前に、C の部品候補生成と段階再実行のコマンドを[主要コマンド](../commands.md)へ登録する。B の入口状態・地図の挿入列・記録点から候補出力を作り、J3/J4 の対象と回転の比較法を[事前登録](../../docs/metrics-preregistration.md)に合わせる。コンテナには `OMP_NUM_THREADS=1` を明示し、固定 Rust イメージで実行する。C の J3・J4 を使う前に無注入対照の合格を確認する。J3 は離散契約の誤り、J4 は判定 5 節の誤り 5 種類と段階ごとの固定摂動を、それぞれ期待した不一致として検出する。検出できなければ停止して報告し、確認を終えるまで合否を保留する。

事前登録に従い、登録後の V0〜V4 の 1 ステップ差は変種の B に V0 の入口を与えて測る。登録した基準を超える差や J4 の非有限値が出たら、ケースと最初の差を保存して判定に戻す。

手順4の実装は `2ff9bb5` を基点とする。通常依存は数学のみ。照合用の example から iVox を開発依存として呼び、変換と探索を観測関数に渡す。固定外部回転は正準2本の単位行列に限定した。S6 と S7 で LU の解法を共用する。unsafe は 0 件・0 行。後続のイベントループは観測と更新に同じ組と変換を渡し、更新後の世界座標点と観測時の近傍列を S8 に渡す。

## 8. スコープ外

キューと時刻制御、初期化の呼び出し順、S9 出力、積分全体での精度・性能、外部パラメータ推定、演算の最適化。
