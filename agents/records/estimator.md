# 実施記録: 推定器の着手準備

プラン: [estimator.md](../plans/estimator.md)
基点: `9c7de7c`
証拠の保存先: `~/data/slamrun-runs/estimator-preparation-2026-12-29/`

## B の入力境界

BL-014 は Avia の短縮 PLIN で配列に書く直前の検査を実行し、添字 0、両配列の size 0、capacity 642 を確認した。BL-016 は 100,000 点を受理し、100,001 点のバッファ準備を配列アクセス前に拒否する。いずれも [台帳](../../docs/bug-ledger.md)に人の判断を先に記録した(`16bbeae`)。

| 検証 | 結果 | 証拠ディレクトリ |
| --- | --- | --- |
| BL-014 Red、旧確保方法のサイズ検査 | 1 テストでサイズの検査 4 件に失敗、終了 1 | `bl014-red/` |
| BL-014 Green、本番呼び出しの変異 | 修正後の L1 31 件と短縮 Avia 通過。確保呼び出しを旧方式に戻すと本番のサイズ検査で終了 134 | `bl014-production-regression/` |
| BL-014 の開発用 B 回帰 | 2 本の `traj.tum`・`odom.bin`・`cloud.bin`・`cloud_frames.txt`・`params.txt` が元の B と一致 | `bl014-green/` |
| BL-016 Red、容量境界 | 100,001 点が拒否されないことを検出し終了 1 | `bl016-red/` |
| BL-016 Green と開発用 B 回帰 | L1 32/32。Avia・Ouster の各出力 5 件が BL-014 修正後と一致 | `bl016-green/` |

BL-014 の初回 R3 で本番経路の回帰を検出できない指摘を受け、フレームの配列サイズの不変条件と本番呼び出しだけを戻す変異試験を追加した。再レビューの必須指摘は 0 件。R2 は両入力の出力 10 件を独立に照合した。BL-016 の R3 の必須指摘は 0 件で、観測モデル呼び出し前の停止順を確認した。

## PLIN と RPE の試験

- PLIN の追加契約テストは実装前に終了 1、実装後に 90/90 通過。入力ファイルの同一時刻 IMU、欠落、静止サンプルと有限値の摂動を生成し、出力のレコード数・長さ・変更位置を確認した。`plin-red-contract/` と `plin-green-contract/`。
- RPE 1 s は承認済みの[評価方法](../../docs/metrics-preregistration.md#精度の指標)で集計した。解析解の 4 テストを通過。A の既存軌跡での算出は [A のベースライン](../../docs/history/a-baseline.md)に記録した。`rpe-green/` と `rpe-A-v1/`。

## 固定 B の部品基準と数値の確認

- `eigen-operations/` の固定イメージ内で GCC 9.4.0 の `-O3` と Eigen 3.3.7 を使った。平面フィットの列置換とランク 0 の非有限値、6×6・可変 29×29・30×30 の一般逆行列の特異入力を確認した。[推定器の定義](../../docs/estimator-definition.md#42-フィルタ更新と-s8-への出力)
- 修正後 B の `818a607` に部品試験を重ねた走行で、C++ 29/29 と Python トレース検査 97/97 を含む `tests/trace/run_trace_tests.sh` が終了 0。元の B と修正後 B の部品候補 8 件はバイト一致。結果は `trace-final-B/` と `golden-B-reproduction.log`。人の承認条件を確認して `8d161e5` で正式に書き出した。[部品ゴールデン](../../golden/estimator/README.md)
- S6・S7 の比較基準を `19532a8` で登録した。固定摂動は J4 のトレース契約試験で S6/S7 の `f64` と S7 世界座標の `f32` を確認した。実際の B の部品 8 件では無注入が通り、残差・状態・共分散・LiDAR の Jacobian から選んだ絶対値最大成分への `f64` 相対 `1e-9` の注入がすべて検出された。S6 の飽和マスク反転も全 5 件で検出された。
- 修正後 B の試験用コピーで実装を変異させ、S6 の飽和比較の境界と飽和軸の利得、S7 の 30 点の分岐と Jacobian の符号を変更する 4 ケースが、それぞれ該当する検査で終了 1 になることを確認した。無注入の部品出力は正式基準 8 件と一致した。
- 開発用 2 本について、`pointlio_trace_replay <PLIN> <正準YAML> <B完全トレース> --through-s9` を修正後 B(`818a607`)で実行し終了 0。古い B の完全トレース(`56af7b7`)に対し、Avia の S6 9,873 回・S7 400,712 回、Ouster の S6 19,847 回・S7 4,751,156 回を、間引き区間の共分散連鎖も含めて照合した。根拠は `final-B-full-replay.log`、テストを重ねたときの Git 状態とコマンドは `trace-final-B/manifest.json` と `commands.jsonl`、ビルドと部品出力の場所は `final-trace-dir.txt` に記録した。イメージ ID・PLIN・正準設定は[着手条件の照合](../../docs/estimator-definition.md#6-着手条件-15-の照合2026-12-29)の既存記録に従った。

- B の短縮 PLIN から得た 2 回の完全トレースを `compare_trace.py j3` と `j4` で比較し、それぞれ 7,240 件・14,664 件を照合して差は 0。B のトレース出力の契約試験では S4i・S4g の状態と S5 の共分散への固定摂動も検出した。予測の許容幅を使う部品比較は `tests/math/test_compare_math_golden.py` の実ゴールデンを使う無注入対照と固定摂動で確認した。C の段階 J4 で使う回転の接空間比較は移植時の試験に含める。
- 開発用の B 完全トレースを各比較の両側に与える無注入対照も終了 0。Avia の J3 は 412,058 件、J4 は 439,418 件、Ouster の J3 は 4,776,977 件、J4 は 4,895,276 件で、差はすべて 0。J4 は対象フィールドの非有限値も検査する。集計と終了コードは `reproduction/full-j34/`。修正後 B の再実行との一致は上記の `--through-s9` で確認した。
- [B トレース手順16](trace-b.md#手順16の実装と独立レビュー2026-12-09)の `dt-shift` を修正後 B と Avia 短縮入力で再実行した。無注入は J4 14,664 件一致。時刻差を一つずらすと `call=345 S4i OUT frame=3 group=37: state differs` で終了 1。位置 x 成分の差は `1.996e-7 m` で、登録された `predict_state` の同成分の許容幅 `1.129e-15 m` を超えた。ログは `reproduction/dt-shift/`。

| 注入の対象 | 判定と結果 |
| --- | --- |
| J3 の S6 飽和・S7 更新成否 | [トレース手順16](trace-b.md#手順16の実装と独立レビュー2026-12-09)で `saturation-flip` は S6 の `satu_check`、`valid-flip` は S7 の `valid` で停止した。今回の B 部品試験では飽和境界と 30 点分岐の実装変異を該当する離散契約で検出した。 |
| J4 の移植誤り 5 種 | [トレース手順16](trace-b.md#手順16の実装と独立レビュー2026-12-09)の無注入対照は一致し、`f32-accum` は S3a の平均、`boxplus-left` は S7 の世界座標、`quat-order` は S9 の姿勢、`jacobian-omit` は S5 の共分散、`dt-shift` は S4i の状態で停止した。今回の B 部品試験では、飽和軸の利得を共分散、S7 Jacobian の符号を該当成分で検出した。 |
| S4i・S4g・S5 の固定摂動 | B の実トレースの状態または共分散の最大成分を相対 `1e-9` 変えると、それぞれ S4i の呼び出し 231、S4g の 117、S5 の 233 で J4 が停止した。状態の差 `9.81e-9` は数学の登録幅 `1.39e-13`、共分散の差 `1.36e-11` は登録幅 `2.72e-12` を超えた。無注入の照合は 14,664 件一致。`reproduction/prediction-stage-controls/` |
| S6・S7 の固定摂動 | 実トレースの J4 無注入は 14,664 件一致。数値型ごとの最大絶対値成分への摂動は S6 の状態成分 32 の相対 `1e-9`、S7 の状態成分 35 の相対 `1e-9` と、S7 世界座標点の強度の 4 ulp。J4 が S6 の呼び出し 235 と S7 の 119 で検出した。部品出力 8 件も無注入は正式基準に一致し、最大成分への摂動を検出した。`reproduction/update-stage-controls/` |

## 再現手順

- 全段階再実行は固定 Docker イメージ ID `sha256:4ffccd043d071a088d7b09e80eb78cbef3b61d777e2b4f146768bac3def2dead` に `OMP_NUM_THREADS=1` を渡す。B `818a607` から `catkin_make pointlio_trace_replay --cmake-args -DCATKIN_WHITELIST_PACKAGES=""` でビルドし、開発用 2 本それぞれに `pointlio_trace_replay <PLIN> <正準YAML> <B完全トレース> --through-s9` を実行する。入力は `~/data/slamrun-input/<ID>.plin`、YAML は `eval/config/canonical/<ID>.yaml`、B の記録は[範囲定義 §6](../../docs/estimator-definition.md#6-着手条件-15-の照合2026-12-29) の `trace.bin`。再実行器が入力と設定の SHA256 をトレースのヘッダと照合する。開発用 bag 2 本と PLIN 2 本の正準 SHA256 は別途照合した。
- 最終の一括試験は `trace-final-reviewed/` と `pointlio-trace-tests.y6qpcZ/`。一括試験では部品の無注入対照と実出力への摂動を確認した。一括試験の最初の Docker 呼び出しでは部品試験にホストの OMP 設定を引き継がない。固定イメージと `OMP_NUM_THREADS=1` を指定して採用済みの部品 8 件を照合した無注入対照は、`estimator-implementation-injections/command.sh` を参照。
- 検証用ソースは `reproduction/validation.patch` を B `818a607` に適用して復元できる。部品ゴールデンは `8d161e5` の `golden/estimator/` を使う。差分および `compare_trace.py`・部品照合器・数学照合器の識別には `reproduction/SHA256SUMS` を使う。

## レビュー・監査

B の境界修正の結果は上記を参照。着手ゲートの独立レビュー、受け入れた監査指摘と対応は[ゲート §7](../../docs/gates/2026-12-29-estimator-start.md#7-レビュー)。独立な R2 の実行ログ照合と単体テストの再実行、R3 の固定差分・報告、文書監査 3 件の原文を `review-audit/` に保存した。

## 手順 2: 予測・初期共分散・BL-016 の Rust 接続(2026-12-30)

- ブランチ・基点: `feat/pointlio-estimator`（`dev` の `556a8a3` から作成、人の承認後にコミットして dev へ統合）
- 証拠の保存先: `~/data/slamrun-runs/estimator-step2-2026-12-30/`
- 固定 Rust イメージ: `point-lio-rust`（`sha256:1aec8ce20e45bf85982dc8fd4cbd90e45ee8c58f65d61b6a07f5b6813d79ddb5`）。実行条件は `--network none`、`--locked --offline`、コンテナ内 `-e OMP_NUM_THREADS=1`（現行 `rust/run.sh` は `OMP_NUM_THREADS` を引き渡さないため、`docker run` に直接指定した）。ホストの Cargo は未使用。
- クレート構成の決定（[プラン §3](../plans/estimator.md#3-詳細設計)）: `rust/pointlio-estimator/` を新規ワークスペースメンバーとし、`pointlio-math` へのパス依存のみを持つ（外部依存クレートなし）。手順 3・4 の S6/S7 用行列演算（6×6・可変・30×30 逆行列、5×3 列ピボット QR）は完了済みの `pointlio-math` を再開放せず `pointlio-estimator` 内に置く。
- `rust/Cargo.lock`: 固定 Docker 内の `cargo generate-lockfile --offline` で更新。SHA256 は `73c94d8c8a7fa60cb4429ea1154709ce359063e56ae705dae63670b96cc74a41`。
- `unsafe`: **0 件・0 行**（`rust/pointlio-estimator/Cargo.toml` に `[lints.rust] unsafe_code = "deny"`、`src/lib.rs`・`tests/estimator_l1.rs` に `#![deny(unsafe_code)]`）。
- 入力・ゴールデン照合: 開発用 PLIN 2 本・bag 2 本は[評価データ](../../docs/evaluation-data.md)の正準 SHA256 と一致。`golden/math/SHA256SUMS` と `golden/estimator/SHA256SUMS` も一致。最終評価データは未閲覧・封印維持。

### 実装内容と検証結果

`rust/pointlio-estimator/src/predict.rs` に `ProcessNoiseParams`（正準値 `20, 1000, 500, 0.0001, 0.0001`）・`process_noise_cov_output`（添字 12・15・18・24・27 の 3×3 対角ブロック、0..12 と 21..24 は 0）・`initial_cov_output` / `reset_cov_output`（対角 0..21=`0.01`・21..24=`0.0001`・24..30=`0.001`）・S4i `predict_state_to_imu`・S4g `predict_state_to_group`（`pointlio_math::esekf::predict(..., true, false)` で状態のみ更新）・S5 `predict_cov_to_imu`（`dt_cov > 0.0` のときのみ `predict(..., false, true)` で共分散のみ更新し `true`、非正・`NaN` は無変更で `false`）・`OutputFilter`（フレーム制御やキュー状態を非所有）を実装した。`src/buffers.rs` に `MAX_OBSERVATION_POINTS = 100_000`・`check_observation_point_count`・`ObservationBuffers` を実装し、100,000 点は受理、100,001 点は `point_selected_surf` へのアクセスや配列変更の前に `ObservationCapacityError` で停止させた。

| 検証 | 終了コード | 結果 | 証拠ディレクトリ |
| --- | ---: | --- | --- |
| 初回 Red（スタブ実装 + B 出典テスト 9 件） | 101 | `0 passed; 9 failed` | `red-l1-assertions/` |
| 初回 Green（ワークスペース全テスト・clippy・fmt・数学ゴールデン・J3/J4 契約） | 各 0 | テスト 61/61、clippy 0 警告、fmt 差分 0、数学ゴールデン 13/13 部品 `0 differ`、J3/J4 契約 8/8 | `green-{test,clippy,fmt}-final/`, `green-math-golden/`, `j34-contract-final/` |
| R4 反映後 Red 独立再現（R2 Round 2） | 101 | `0 passed; 10 failed`（テスト追加後の全 10 件失敗） | `r2-verify-r2/red_repro_stub.log` |
| R4 反映後 最終ワークスペーステスト | 0 | **62/62 通過**（`pointlio-estimator` 10、`pointlio-ivox` 16、`pointlio-math` 24、`pointlio-preprocess` 12） | `r4-final-test/` |
| R4 反映後 `clippy --all-targets -- -D warnings` | 0 | 0 警告・0 エラー | `r4-final-clippy/` |
| R4 反映後 `fmt --all -- --check` | 0 | 差分なし | `r4-final-fmt/` |
| R4 反映後 `rust/run_math_golden.sh` 回帰 | 0 | 全 13 部品 `0 differ`（`predict_state` 0/60、`predict_cov` 0/30） | `r4-final-math-golden/`, `r4-final-math-golden-out/` |
| R4 反映後 `tests/trace/test_compare_j3_j4.py` | 0 | 8/8 通過 | `r4-final-j34-contract/` |

最終検証 5 件（`r4-final-*`）の `results.json` はすべて `head=556a8a34b66c62b33905b3137009957912bc4b9d`、`changes=199775ad58b4e7607a8851122026fe0e37e3bbdea91f8933e5cf486151c95547` で一致し、`evidence.py --verify` をすべて終了 0 で通過した。

### R1〜R4 の結果

- **R1（範囲・HEAD・証拠照合）**: 基点 `556a8a3` 不変、許可 7 ファイル（`rust/Cargo.toml`、`rust/Cargo.lock`、`rust/pointlio-estimator/{Cargo.toml,src/{lib,predict,buffers}.rs,tests/estimator_l1.rs}`）以外に変更なし。`session_end.py` 終了 0（`agent configuration: OK`）。
- **R2（独立検証）**: 初回のプロジェクト登録 `verifier` は Antigravity 環境でコマンド実行・書込ツール未付与のため停止（ただし `j34-contract` のスナップショット差分を検出）。実行ツール付き独立サブエージェント `r2-verifier` で Round 1（`r2-verify/`、全 7 検査通過・Red 0/9・Green 61/61）および R4 反映後の Round 2（`r2-verify-r2/`、全 7 検査通過・Red 0/10・Green 62/62・証拠 6 件 `--verify` 通過）を独立再実行した。
- **R3（独立差分レビュー）**:
  - Round 1（固定差分 `r3-review/changes.patch`、SHA256 `4eabaac7379dc255247dfe37dfcf6075d679e787340180f9e62d1238d9648761`）: **必須 0 件・推奨 1 件（S4i・S4g の `dt <= 0.0` 非スキップ試験）・軽微 3 件**（`r3-review/review.md`）。
  - Round 2（R4 反映後の固定差分 `r3-review-r2/changes.patch`、SHA256 `8a23316774d4173e7ddaba4def4125a187f76ec4cd358f3dd583a607c6b4469a`）: **必須 0 件・推奨 1 件・軽微 2 件**（`r3-review-r2/review.md`）。
- **R4（判定）**:
  - Round 1 の推奨 1 件（S4i・S4g の `dt = 0.0, -0.0, -0.005` 非スキップ試験 `s4_predict_state_handles_zero_and_negative_dt_without_modifying_cov` 追加）と軽微 3 件（`omg`/`acc` 3 軸の解析照合と `vel` 増加検証、期待値 `bv.is_finite()` 検査と `SHA256SUMS` 前提コメント、`predict` 署名の意図コメント）をすべて反映し、R1〜R3 Round 2 で再検証した。
  - Round 2 の必須 0 件を確認したうえで、推奨 1 件（`load_math_golden` 内の自前 SHA-256 検証と `record.input` 有限性検査）は実行前の `SHA256SUMS` 照合・`evidence.py --input`・`r4-final-math-golden` で担保済みのため手順 2 ではコード非変更とし手順 4 の試験共通化候補へ持ち越し。軽微 2 件（`OutputFilter` S4i/S4g の `q` 引数、伝播後共分散の半正定値性検査）は前者は `esekf::predict` との対応維持、後者は `pointlio-math` の `predict_covariance_stays_symmetric_positive`（最小固有値 20 ケース、今回 62/62 に含む）で担保済みのため現状維持とした。

### 残項目・未検証事項

- 後続手順: 手順 3（S6 IMU 更新の移植と部品照合）、手順 4（S7 LiDAR 更新の移植、C の候補生成・段階再実行コマンドの[主要コマンド](../commands.md)登録、開発用 2 本の J3/J4 照合と段階別注入確認）、手順 5（最終レビュー・完了ゲート）。
- 今回の範囲外（未実行）: C++ 側 `tests/trace/run_trace_tests.sh` の再実行（`src/`・`include/`・`tests/` は非変更）、S6・S7 の Rust 実装および開発用 B 完全トレースへの段階再実行。
- 共通ツールの気づき（依頼範囲外のため未変更）: `rust/run.sh` はコンテナへ `OMP_NUM_THREADS` を渡さない。また `check_approvals.py port estimator` は確定済みゲート §8 の表現と合わず終了 1 になる（既知）。

## 手順 3: S6 IMU 更新の Rust 移植(2026-12-30)

- ブランチ・基点: `feat/pointlio-estimator-step3`（`dev` の `01c9d4fa07d5a88883d2af942f59ec2e7a3b3d73` から作成、人の承認後にコミットして dev へ統合）
- 先行反映した共通ツール修正: `01c9d4f`（`rust/run.sh` の `OMP_NUM_THREADS` 既定 `1` 引き渡し、`agents/commands.md` 更新、`check_approvals.py` の確定済み推定器ゲート認識、`tests/docs/test_sessions.py` 追加）および手順 2 統合 `9ecc05e`。
- 証拠の保存先: `~/data/slamrun-runs/estimator-step3-2026-12-30/`
- 固定 Rust イメージ: `point-lio-rust`（`sha256:1aec8ce20e45bf85982dc8fd4cbd90e45ee8c58f65d61b6a07f5b6813d79ddb5`）。`bash rust/run.sh` 経由で `--network none`、`--locked --offline`、コンテナ内 `OMP_NUM_THREADS=1` を維持。ホスト Cargo 未使用。
- `unsafe`: **0 件・0 行**（`Cargo.toml` に `[lints.rust] unsafe_code = "deny"`、`src/lib.rs`・`tests/estimator_l1.rs`・`tests/estimator_imu_l1.rs` に `#![deny(unsafe_code)]`）。
- 入力・ゴールデン照合: `golden/estimator/SHA256SUMS`（`imu-0.bin`〜`imu-4.bin` 含む 8 件）と `golden/math/SHA256SUMS` が一致。最終評価データは封印維持。

### 実装内容と検証結果

- `rust/pointlio-estimator/src/linalg.rs`: Eigen 3.3.7 `PartialPivLU::unblocked_lu`（`size = 6 <= 16`）と列指向前進・後退代入による `inverse6`、および S6 用行列積（`mul_30x6_6x6`・`mul_30x6_vec6`・`mul_30x6_6x30`、昇順 `k` 積和・FMA なし・`unsafe` 0 行）。
- `rust/pointlio-estimator/src/imu.rs`: `ImuUpdateParams`（`CANONICAL_AVIA`・`CANONICAL_OUSTER`）・`ImuMeasurement`・`ImuObservation`・`ImuUpdateResult`・`h_model_imu_output`・`update_imu`（`maximum_iter = 1`、生測定の `abs() >= 0.99 * satu_*` 飽和判定、飽和軸の `PHT` 列・`HP` 行を 0 に保ちつつ全 6 軸に `R_IMU` を加算、`P -= K * HP` の後に `x.boxplus(dx, 1.0)`）。
- `rust/pointlio-estimator/src/lib.rs`・`src/predict.rs`: S6 公開シンボルおよび `OutputFilter::update_imu` を接続。
- `rust/pointlio-estimator/tests/estimator_imu_l1.rs`: B 出典テスト 8 件（`golden/estimator/imu-0.bin`〜`imu-4.bin` 各 7,590 B の完全ビット一致、ジャイロ・加速度飽和境界、全軸飽和、密集共分散、`check_satu = false`、`inverse6` 行置換/SPD/特異、`OutputFilter` 一致）。

| 検証 | 終了コード | 結果 | 証拠ディレクトリ |
| --- | ---: | --- | --- |
| 初回 Red（スタブ + B 出典テスト 8 件） | 101 | `0 passed; 8 failed` | `red-s6-l1-assertions/` |
| Red 独立再現（R2） | 101 | `0 passed; 8 failed` | `r2-verify/02-red_repro_stub.log` |
| 最終ワークスペーステスト | 0 | **70/70 通過**（`estimator_imu_l1` 8、`estimator_l1` 10、`ivox` 16、`math` 24、`preprocess` 12） | `final3-test/` |
| `clippy --all-targets -- -D warnings` | 0 | 0 警告・0 エラー（`linalg.rs` の列指向三角代入ループ 1 箇所のみ `#[allow(clippy::needless_range_loop)]`） | `final3-clippy/` |
| `fmt --all -- --check` | 0 | 差分なし | `final3-fmt/` |
| `rust/run_math_golden.sh` 回帰 | 0 | 全 13 部品 `0 differ` | `final3-math-golden/`, `final3-math-golden-out/` |
| `tests/trace/test_compare_j3_j4.py` | 0 | 8/8 通過 | `final3-j34-contract/` |

最終検証 5 件（`final3-*`）の `results.json` はすべて `head=01c9d4fa07d5a88883d2af942f59ec2e7a3b3d73`、`changes=ab5215fed6b5f5d4961c29933938aea7dfd906cc250065b57a1c11484d4bf609` で一致し、`evidence.py --verify` を終了 0 で通過した。

### R1〜R4 の結果

- **R1（範囲・HEAD・証拠照合）**: 基点 `01c9d4fa07d5a88883d2af942f59ec2e7a3b3d73` 不変、許可 5 ファイル（`rust/pointlio-estimator/src/{lib,predict,linalg,imu}.rs`、`tests/estimator_imu_l1.rs`）以外に変更なし。`session_end.py` 終了 0（`agent configuration: OK`）。証拠 6 件の `--verify` すべて終了 0。
- **R2（独立検証）**: 実行ツール付き独立サブエージェント `r2-verifier` が全 7 検査（証拠 6 件 `--verify`、Red `0 passed; 8 failed` 再現、`rust/run.sh test` 70/70、`clippy`、`fmt`、`test_compare_j3_j4.py` 8/8、`golden/estimator/SHA256SUMS` 照合）を通過（`r2-verify/result.json`）。
- **R3（独立差分レビュー）**: 固定差分 `r3-review/changes.patch`（SHA256 `bf3dbfafa6b32cfe6fc4d1d101fcbec672e44f4d3c0dc752344a87e7e9f244ce`）に対し、独立 `reviewer` が **必須 0 件・推奨 2 件・軽微 3 件**を報告（`r3-review/review.md`）。
- **R4（判定）**: 必須 0 件のため手順 3 は合格。
  - 推奨 2（密集 `P` での Eigen 3.3.7 とのビット一致確認）は `imu-0..4.bin` が `P = I` であるため手順 4 の開発用 2 本 B 完全トレース再実行（S6 OUT の `z_IMU`・状態・共分散ビット一致）で必ず確認し、差が出れば基準を緩めず演算順を揃える。
  - 推奨 1（非対称密集行列で消去と行置換を両方起こす `inverse6` 試験）と軽微 1〜3（加速度飽和境界の `(-boundary.next_up(), true)` 対称化、密集 `P` の PSD 検査、`inv*A`・非零特異行列・テスト内 SHA-256 照合）は手順 4 の行列演算拡張・段階再実行試験と合わせて整理する候補として記録した。

### 残項目・未検証事項

- 手順 4: S7 LiDAR 更新（5×3 列ピボット QR、有効点数 0 / 1〜29 / 30 以上の 3 分岐、可変・30×30 逆行列、S8 出力契約）、C 部品候補生成・段階再実行コマンドの[主要コマンド](../commands.md)登録、開発用 2 本の B 完全トレースでの S6（密集 `P` ビット一致含む）・S7 の J3/J4 無注入対照・段階別注入。
- ワークスペース整理の持ち越し: `seasnake` worktree（`/home/yukihasegawa/orca/workspaces/Point-LIO/seasnake`）は `git worktree prune --expire now` でも削除されず、参照中の `nphsgw/refactor-review-and-test` ブランチを含め未変更のまま残している（他 4 本のマージ済みローカルブランチは削除済み）。


## 手順4と手順5の検証(2026-12-31)

基点 `2ff9bb5`。実装の固定差分は `r3c/changes.patch` (SHA256 `e87b4e1529d68660a10008118b5fa010a346b61c4c4c48f93dad74f013b431ab`)、ログの保管先は `~/data/slamrun-runs/estimator-s7-20261231/`。実行方法は[主要コマンド](../commands.md)の C の推定器検証と[プラン §7](../plans/estimator.md)。Docker は Rust `sha256:1aec8ce20e45…`、noetic `sha256:4ffccd043d07…`。Rust release、OMP_NUM_THREADS=1、FMA 指定なし。開発用 bag と PLIN 各2本、部品8件の SHA256 を確認した。

### 実装と検証

- 平面フィットは f32 の列ピボット QR。固定 Eigen で別途照合した合成1万例で係数と成否が一致した。観測行列の最初の差は Avia の call 317。転置した回転と法線の積を全行で左から加算することで解消した。
- 密な共分散での S6 初回差は Avia の call 475。6×6 でも Eigen の逆数乗算と4行単位の三角解法を使い、S7 と共用した。S7 更新の合成密行列は有効点数1〜40の dx と共分散計37,200値を固定 Eigen と照合した。B とゴールデンに変更なし。
- B の `tests/trace/run_trace_tests.sh` は終了0。C++ 29件、Python の fixture 付き97件を含む。J3/J4 の比較器試験は8件。Rust ワークスペース78件、別実行の replay 6件、fmt、Clippy と部品8件を確認した。
- `~/data/slamrun-runs/preprocess-b-trace-{avia,ouster}-20261228` の B 完全トレースは `56af7b7` の V0。修正後 B での再照合は本記録の着手前検証を参照。S2b の点列、S3c・S8 の B 挿入履歴、直前の B 状態から各段階を再実行した。S7 の共分散を省略した組は J3 の対象。累積軌跡の検証は含めない。
- 合成7本は B 一括試験が生成した full-thin、drop-imu、duplicate-imu、stationary-imu、fuzz-imu、modified-full、repeated-full。試験専用のヘッダー、PLIN と YAML のハッシュ、段階別件数を照合した。計画書 §3 の全条件を網羅する安全性評価は別途残る。

| データ | S4i・S5・S6 各回数 | S4g・S7 各回数 | S7 共分散記録あり |
| --- | --- | --- | --- |
| Avia | 9,873 | 400,712 | 7,614 |
| Ouster | 19,847 | 4,751,156 | 78,605 |

### R1〜R4

- R1 で差分範囲とエージェント設定を確認。R2 では平面3件・観測2件・更新3件が stub で失敗し、実装後に通過した。独立検証は基点にテストと stub を置いたコピーと固定差分を適用したコピーを使用。最初の試験の編集順は保存ログによる。直接作業の全編集履歴は未確認。
- R3 初回の必須2件に対し合成入力の経路と回転比較を追加。推奨の近傍順と係数は独立照合した。追加試験で定数項を解析値1と仮置きしたところ失敗し、固定 B の `esti_plane<float>` で直接測定した `0x1.000002p+0` を採用した。既存の期待値に変更なし。
- 再レビューで行列各成分の追加条件が正常な微小回転を棄却し得るとの必須指摘。Ouster の B、C で直交性誤差がともに最大約 2.20e-11 のため、S3b の 1e-12 を一律適用する案を撤回。2026-12-31 の人の回答により、boxminus と数学の predict_state 成分比較を個別に確認し、双方の一致を完了条件とした。非有限の世界座標点も拒否する。
- 最終の R3 は必須0、推奨1。R4 では zip 前の件数検査追加を保留。現実装は点ごとに一度ずつ記録し、更新時の長さ検査と実トレースの比較がある。将来の欠落に備えた明示検査は改善候補。
- 無注入対照と別コピーで Avia に注入。J3 は S6 飽和条件と S7 成否の反転。J4 は f32 累積・左 boxplus・クォータニオン順・Jacobian 欠落・直前の dt 使用、S4i・S5・S6・S4g・S7 の最大成分への相対 1e-9 と S7 世界座標への 4 ulp。対象段階の不一致を個別ログで確認した。判定と持ち越しは[完了ゲート](../../docs/gates/2026-12-31-estimator-complete.md)を参照。
