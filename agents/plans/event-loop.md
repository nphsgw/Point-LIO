# プラン: イベントループ

状態: 完了(2026-12-31、[完了ゲート](../../docs/gates/2026-12-31-event-loop-complete.md) 通過)
元資料: [計画書 §6](../../docs/rust-reimplementation-verification-plan.md)、[台帳](../../docs/bug-ledger.md)、[判定基準](../../docs/metrics-preregistration.md)、[PLTRACE v6](../../docs/trace-format.md)

## 1. 概要

正準 Avia・Ouster の PLIN を Rust だけで先頭から処理し、軌跡・点群・トレースを出力する。範囲はフェーズ3の最後のモジュール。モード、W・I・L 座標、秒・ミリ秒、状態と右摂動は[状態の定義](../../docs/state-definition.md)、各段階の変換は既存4範囲の定義に従う。

## 2. 背景

[推定器の完了](../../docs/gates/2026-12-31-estimator-complete.md)までの試験は B の入口を使う。ここで段階を接続し、J1 と J2 を自走で検証する。J3・J4 には引き続き B の入口を使う。

## 3. 詳細設計

Rust workspace に pointlio-event-loop を追加する。依存は既存4 crate のみ。単一スレッドで処理し、B で使わない ROS コールバックの並列化は持ち込まない。

| B | Rust の責務 | 境界 |
| --- | --- | --- |
| src/offline_main.cpp、li_initialization.cpp | PLIN を記録順に読み、受信のたび同期できる限り処理する | S1a は時刻逆行を捨て同値は時刻検査を通す。両センサーとも S2a が空なら S1a は 2 で同期対象外。S1b は最大 curvature / 1000 を加えた終了時刻に IMU が届くまで待つ。EOF で未同期のフレームを流さない |
| src/laserMapping.cpp、IMU_Processing.cpp | S1b、S3a・S3b、S2b、S3c | 初期化中の Measures.imu を累積する。初期化中の空入力と処理対象フレームの空入力を分ける。地図作成フレームを更新に再利用しない |
| src/laserMapping.cpp の group_begin、advance_imu_queue、predict_* | S0、S4i、S5、S6、S4g、S7 | 組の末尾の curvature から時刻を作る。初回の時計設定、時刻によるキュー送りを維持。IMU 時刻が組より小さい間、状態を予測し、共分散の dt が正のときだけ S5・S6 を呼ぶ。S4g 後に組単位で観測・更新 |
| src/offline_output.cpp、laserMapping.cpp | S9 と S8 | 終了時刻・姿勢、BL-004 の共分散、更新後の世界点と観測時の近傍を保持し、地図へ挿入する。[出力形式](../../src/offline_output.h)を守る |
| src/trace.cpp | 完全、発散検査、無効 | v6 の記録順・ハッシュ・間引き・終了理由を守る。J1・J2 の比較器は既存のものを使い、S9 数値は B 直前状態を与える専用照合を使う |

## 4. テスト影響範囲

既存の数学・前処理・iVox・推定器の試験と B の記録を維持する。B のソース、評価入力、ゴールデンは変更しない。BL-013・015・017・019・023・024 の範囲は[着手記録](../../docs/gates/2026-12-31-event-loop-start.md)を参照。

## 5. 新規テストケース

| 要件 | 入力・操作 | 期待結果と出典 | 種別 |
| --- | --- | --- | --- |
| S1a・S1b | 時刻逆行、同時刻、終了時刻の直前・同値、EOF | B の同期・破棄・IMU の rec と件数に完全一致。tests/trace/test_trace_replay.py | 単体・結合 |
| 入力の上限 | 受信済み件数から次の LiDAR を処理 | 719,999 件目まで受理可能、720,000 件目の処理前に停止。着手ゲート6節の範囲制限 | 単体 |
| S0 と時計 | 初回、組と IMU の同値、重複、dt_cov が 0 | 呼び出し順、時刻、キューに完全一致。tests/trace/test_trace_replay_prediction.py | 単体・結合 |
| S9・出力 | 秒繰り上がり、姿勢の符号、空出力、非有限 | [事前登録の付録](../../docs/metrics-preregistration.md)の S9 行。tests/trace/test_trace_replay_mapping.py と src/offline_output.cpp | 単体・部品 |
| 全段階 | 開発用2本と B 一括試験の合成7本、異常終了 fixture | v6 の J1・J2、S9 の J4、トレース有無の出力一致・記録反復一致。BL-017 は S0 前に停止。[トレース仕様 §8](../../docs/trace-format.md) | 結合 |

## 6. 実装順

- [x] 手順1: B の条件1〜5と承認を確認した。[着手ゲート](../../docs/gates/2026-12-31-event-loop-start.md)
- [x] 手順2: 同期、時刻、出力と v6 記録のテストを先に追加し Red を保存する。各部品を移植する。[実施記録](../records/event-loop.md)
- [x] 手順3: PLIN 自走と段階の接続を実装する。合成と開発用2本で無注入対照、注入検出、再現性を検証する。[実施記録](../records/event-loop.md)
- [x] 手順4: 独立レビューと最終検証を行う。[実施記録](../records/event-loop.md)

手順4の後に[完了ゲート](../../docs/gates/2026-12-31-event-loop-complete.md)を判定する。

## 7. コミット前テスト実行

リポジトリ直下で[主要コマンド](../commands.md)の固定 Docker、正準入力 SHA256、OMP_NUM_THREADS=1 を使う。B は `tests/trace/run_trace_tests.sh` と `tests/harness/run_cpp_tests.sh`、C は `rust/run.sh test --release --locked --offline`、`rust/run.sh clippy --release --locked --offline --all-targets -- -D warnings`、`rust/run.sh fmt --all -- --check`。C 自走のコマンドは試験前に主要コマンドへ登録する。v6 検証後に `python3 -B tests/trace/compare_trace.py j1 <B> <C>` と `python3 -B tests/trace/compare_trace.py j2 <C> --config <正準YAML>` を行う。S9 は付録の比較法を使う。無注入対照後に時刻・順序・入力の取り違え・q 順序・固定摂動を検出してから判定する。基準超過、注入未検出は保存して判定に戻す。

合成 PLIN の B・C 記録に形式検査と照合を適用し、行列、SO(3) の並び、ハッシュなどを個別に壊し、最初の不一致の段階と call を確認する。xxHash64 は iVox の参照ベクトル試験を再利用する。開発用2本で完全・発散検査を各2回実行し、モード別にヘッダー込みの記録が一致し、各出力が無効時とビット一致することを確認する。

## 8. スコープ外

ROS ノード、正準設定以外の分岐、B のバグ修正、性能最適化、全体の L3・最終評価・D。

## 9. 実装と引き継ぎ

基点は `04e154e`。正準設定は ID で選択し、起動スクリプトで YAML と PLIN を照合する。合成記録は対応する B の間引き間隔を使用する。BL-019 は受信件数で制限した。[実施記録](../records/event-loop.md)と[完了ゲート](../../docs/gates/2026-12-31-event-loop-complete.md)を参照。

### 未検証の範囲

BL-019 の72万件以上の連続走行、BL-023 の仮説の再現、BL-025・027 の配信と PCD 保存、ROS の終了処理は範囲外または未確認。正準設定以外、未使用データ、[推定器から持ち越した変種間測定](../../docs/gates/2026-12-31-estimator-complete.md)、J5・J6 の正式判定と性能・安全性評価は実施していない。B のタグ確定と C 全体の完成判定は別途行う。
