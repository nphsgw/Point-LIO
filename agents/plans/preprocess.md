# プラン: 前処理(S2a・S2b・S3a・S3b)

状態: 完了(2026-12-29、人の判断。完了ゲート [2026-12-28-preprocess-complete.md](../../docs/gates/2026-12-28-preprocess-complete.md) 通過)
元資料: [計画書](../../docs/rust-reimplementation-verification-plan.md) §6・フェーズ3、[前処理の定義](../../docs/preprocess-definition.md)、[前処理の基準](../../docs/preprocess-tolerance-proposal.md)、[状態の定義](../../docs/state-definition.md)、[内部トレースの仕様](../../docs/trace-format.md)、[入力形式](../../docs/harness-input-format.md)、[台帳](../../docs/bug-ledger.md) BL-003・BL-007・BL-009・BL-013・BL-015・BL-017・BL-020・BL-022・BL-024・BL-029・BL-031

## 1. 概要

前処理の 4 段階(S2a: Avia/Ouster 点群前処理と PLIN の `CustomMsg`/`PointCloud2` デコード、S2b: `StableVoxelGrid`・安定時刻ソート・`time_compressing`、S3a: `ImuProcess::Process`/`IMU_init`、S3b: `init_attitude`/`ImuProcess::Set_init`)を Rust クレート `rust/pointlio-preprocess` へ移し、部品ゴールデン出力(`golden/preprocess/`、`f196e5e` で確定)と、開発用 2 本の B 完全トレース(S2a〜S3b 段階)の双方で事前登録の基準内に一致させる。

完了すると、計画書 §6 の移す順で 2 番目の範囲が完了し、次の iVox・推定器・イベントループがそのまま使える前処理と初期化の型・処理が揃う。

## 2. 背景

- 最初の範囲「数学と状態の表現」([math-state.md](math-state.md))は完了済み(`rust/pointlio-math`)。
- B 側へのトレース実装([trace-b.md](trace-b.md))は手順 17 まで完了し、開発用 2 本の完全トレース取得・形式検証・J1〜J5 照合・再実行の道具が揃っている。
- 前処理に関わる B の修正(BL-007・BL-009・BL-015・BL-029・BL-031)は反映済み。BL-003 は仕様固定済み。BL-013・BL-017・BL-020・BL-022・BL-024 の扱い、`(a, r)` の付録登録(`d2471f1`)、`golden/preprocess/` の正式書き出し(`f196e5e`)、本プランの承認は、2026-12-28 の着手ゲート([2026-12-22-preprocess-start.md](../../docs/gates/2026-12-22-preprocess-start.md))で承認・反映済み。

## 3. 詳細設計

### 3.1 ワークスペースとクレート構成

`rust/Cargo.toml` のワークスペースメンバーに `pointlio-preprocess` を追加する。外部クレート依存は**なし**(`pointlio-math` のみ参照)。クレート全体で `#![deny(unsafe_code)]` とし、`unsafe` は **0 件・0 行**とする。

```
rust/pointlio-preprocess/
  Cargo.toml                     pointlio-math へのパス依存のみ
  src/
    lib.rs                       #![deny(unsafe_code)]、公開 API
    types.rs                     Point5(x, y, z, intensity, curvature: f32)、ImuSample、AviaPoint、OusterPoint
    plin.rs                      PLIN v1(PLIOIN01)リーダ、ROS1 CustomMsg / PointCloud2 / Imu デコーダ
    lidar.rs                     preprocess_avia(S2a)、preprocess_ouster(S2a)
    voxel.rs                     stable_voxel_grid、sort_by_time_and_remap、time_compressing(S2b)
    imu.rs                       ImuProcess(imu_init / process)(S3a)、init_attitude / set_init(S3b)
    golden.rs                    PLPREG01 v1 リーダ・ライタ
    bin/
      preprocess_golden.rs       部品ゴールデン出力生成(`preprocess_golden <base_dir> <out_dir>`)
      preprocess_trace_replay.rs 開発用トレース(S2a〜S3b)再実行と検証用書き出し
  tests/                         L1 単体テスト(C++ tests/preprocess/preprocess_tests.cpp に対応)
```

### 3.2 C++ との対応と注意

| C++ の対象 | Rust の対象 | 差異・注意 |
| --- | --- | --- |
| `src/harness_input.cpp`(PLIN デコード) | `plin.rs` | `PointCloud2` は BL-003 によりフィールド名(`x`, `y`, `z`, `intensity`: FLOAT32、`t`: UINT32)で解釈する。`is_bigendian == true` はエラー。`CustomMsg` で `point_num > points.len()`(BL-022)はエラーで停止する |
| `Preprocess::avia_handler`(`src/preprocess.cpp` 316〜362 行) | `lidar::preprocess_avia` | `i = 1` 開始・`pl_full[i-1]` 比較(BL-020)を再現。距離計算は `f32` の乗算・左結合加算後に `f64` 変換。`curvature = (offset_time as f32) / 1_000_000.0_f32`。`pl_full[i]` は距離判定前に書く |
| `Preprocess::oust64_handler`(`src/preprocess.cpp` 364〜405 行) | `lidar::preprocess_ouster` | `time_unit` 別スケール(`SEC=1e3, MS=1, US=1e-3, NS=1e-6, other=1`)。`curvature = (t as f32) * scale`。`det_range` は `p_pre->det_range = 1000.0`、`blind` は正準設定値(`0.5` / `4.0`) |
| `StableVoxelGrid`・`sort_by_time_and_remap`(`src/point_order.h`) | `voxel::stable_voxel_grid`, `voxel::sort_by_time_and_remap` | BL-007 安定ソート(`slice::sort_by` は安定)、`CentroidPoint` の `f32` 入力順加算 + `f32(count)` 除算。BL-015 空入力、BL-029 全非有限、BL-031 `is_dense` 無視のスキップ、添字オーバーフロー(`dx*dy*dz > i32::MAX`)時のコピー分岐を再現。`assignment` の未寄与は `u32::MAX` |
| `time_compressing`(`include/common_lib.h` 140〜165 行) | `voxel::time_compressing` | 空点群で `[1]` を返す上流挙動(BL-017)を保つ(呼び出し側で範囲外判定) |
| `ImuProcess::Process`・`IMU_init`(`src/IMU_Processing.cpp` 86〜162 行) | `imu::ImuProcess` | BL-013(`meas.imu` を呼び出し側がクリアしない積み上がり)を再現。`MAX_INI_COUNT = 100` |
| `init_attitude`・`Set_init`(`src/laserMapping.cpp` 506〜523 行、`src/IMU_Processing.cpp` 49〜84 行) | `imu::init_attitude`, `imu::set_init` | `hat_grav = [[0, gz, -gy], [-gz, 0, gx], [gy, -gx, 0]]`。分岐 1 は BL-009 の 180° 回転。分岐 2 は `pointlio_math::so3::exp3`(閾値 `1e-5`)を使う。`mean_acc.norm() == 0`(BL-024)は範囲外エラー(`ZeroMeanAcc`)で停止 |

### 3.3 ビルドと実行環境

- 既存の Docker イメージ `point-lio-rust`(`point-lio-noetic:pinned` 派生、Rust 1.99.0、glibc 2.31)を使う。
- `RUSTFLAGS`・`target-cpu`・`mul_add` は使わない。`rust/run.sh` は `--network none`・`--locked --offline`。
- 照合器はホストの `python3` で既存の `tests/preprocess/compare_preprocess_golden.py`(部品ゴールデン・S3a・S3b 照合)と `tests/trace/trace_format.py`(ヘッダ検証)を流用し、S1a IMU・S2a・S2b のバイト一致検証は `preprocess_trace_replay.rs` 内で実施する(Rust 側に新しい照合器を作らない)。

### 3.4 確定した詳細(旧「要確認事項」)

- `preprocess_trace_replay` の入出力形式: B の `PLTRACE\0` v6 完全トレースを `BufReader::seek_relative` でストリーミング走査し(S1a/S1b/S2a/S2b/S3a/S3b 以外はスキップ)、S1a IMU・S2a・S2b はバイト完全一致検証、S3a・S3b は `PLPREG01` v1(`base`/`cand`)へ書き出して既存の無改変 `tests/preprocess/compare_preprocess_golden.py` で照合する方式で確定した。
- `s2b_downsample` の `min_b` / `ijk` キャスト境界: 開発用 2 本の全フレーム(`avia` 490 フレーム、`ouster` 1991 フレーム)でビット一致を確認済み。

## 4. テスト影響範囲

- 既存の C++ ソース(`src/`・`include/`)、`golden/math/`、`rust/pointlio-math/` は変更しない。
- 追加先: `rust/pointlio-preprocess/`、`rust/Cargo.toml`(ワークスペースメンバー追加)、`rust/Cargo.lock`、`rust/run_preprocess_golden.sh`、`rust/run_preprocess_trace_replay.sh`。

## 5. 新規テストケース

期待値の出典はすべて B(`preprocess_golden` / 開発用 2 本の完全トレース)および [preprocess-definition.md](../../docs/preprocess-definition.md)。

| 台帳 ID／要件 | 前提・入力 | 操作 | 期待結果と許容誤差 | 出典 | 種別 |
| --- | --- | --- | --- | --- | --- |
| L2 部品ゴールデン(5 部品) | 承認後の `golden/preprocess/`(`SHA256SUMS` 一致) | `preprocess_golden` 実行 → `compare_preprocess_golden.py` | 終了 0。`s2a_*`/`s2b_downsample` はビット一致、`s3a_imu_init` は `r=64u`、`s3b_init_attitude` は `rot` boxminus `<=64u`・`acc` `r=64u`・`branch` 完全一致 | B のゴールデン出力 | 結合 |
| Red の確認 | 同上 | 仮実装(NaN / 0 返し)で同コマンド | NaN で終了 2、0 で終了 1 かつ全 5 部品が `FAIL` | 照合器の契約 | 結合 |
| L2 実トレース(S2a〜S3b) | 開発用 2 本(`avia-quick-shack` / `ouster-nc-quad-easy`)の PLIN と B 完全トレース | `preprocess_trace_replay` で S2a〜S3b を再実行 | 全フレームで S2a・S2b・S3a・S3b が登録基準内で一致(不一致 0 件) | B 完全トレース | 結合 |
| BL-007 退行防止 | 同値時刻と桁差ボクセル重心 | `voxel::stable_voxel_grid` + `sort_by_time_and_remap` | `StableVoxelGrid` の入力順加算・安定ソートとビット一致 | `preprocess_tests.cpp` / BL-007 | 単体 |
| BL-009 退行防止 | 逆向き重力 6 方向 | `imu::set_init` | 分岐 1、直交性 `1e-15`、`det = +1`、`R*tmp_g = g` | `preprocess_tests.cpp` / BL-009 | 単体・性質 |
| BL-015/029/031 | 空入力、全非有限(`is_dense=0/1`) | `voxel::stable_voxel_grid` | 空出力、パニック・NaN なし、`assignment` すべて `u32::MAX` | `preprocess_tests.cpp` | 単体 |
| BL-020 / BL-013 | Avia `i=0`・除外直後点、IMU 3 フレーム累積 | `preprocess_avia`、`ImuProcess::process` | B の出力と一致 | `preprocess-definition.md` | 単体 |
| 最適化の影響 | `golden/preprocess/` | `--release` と debug で実行 | 5 ファイルがバイト一致 | Rust 浮動小数点の意味論 | 性質 |

## 6. 実装順

- [x] 手順1: ワークスペースへ `rust/pointlio-preprocess` を追加し、`golden.rs`・`bin/preprocess_golden.rs`・`rust/run_preprocess_golden.sh` の骨組みと仮実装(NaN / 0)で Red を確認する(`4b77f1e`、[実施記録](../records/preprocess.md))
- [x] 手順2: `tests/` に L1 テストを先に書き、実装前に失敗することを確認する(`4b77f1e`、[実施記録](../records/preprocess.md))
- [x] 手順3: `types.rs`・`plin.rs`・`lidar.rs` を実装し、S2a の L1 と部品ゴールデン(`s2a_avia`, `s2a_ouster`)を通す(`4b77f1e`、[実施記録](../records/preprocess.md))
- [x] 手順4: `voxel.rs` を実装し、S2b の L1 と部品ゴールデン(`s2b_downsample`)を通す(`4b77f1e`、[実施記録](../records/preprocess.md))
- [x] 手順5: `imu.rs` を実装し、S3a・S3b の L1 と部品ゴールデン(`s3a_imu_init`, `s3b_init_attitude`)を通す(`4b77f1e`、[実施記録](../records/preprocess.md))
- [x] 手順6: `bin/preprocess_trace_replay.rs` で開発用 2 本の B 完全トレース(S2a〜S3b)を検証する(`4b77f1e`、[実施記録](../records/preprocess.md))
- [x] 手順7: debug/release バイト一致・`clippy -D warnings`・`fmt --check`・`unsafe` 件数確認を行う(`4b77f1e`、[実施記録](../records/preprocess.md))
- [x] 手順8: 別セッションで差分レビューおよび完了ゲートの独立レビュー・文書監査を行い、完了ゲート([2026-12-28-preprocess-complete.md](../../docs/gates/2026-12-28-preprocess-complete.md))を通過確定して `docs/README.md` を更新する(2026-12-29 通過)

## 7. コミット前テスト実行

| 検証 | 実行場所 | コマンド | 前提条件 |
| --- | --- | --- | --- |
| 単体テスト(L1) | リポジトリ直下(Docker) | `rust/run.sh test --release --locked --offline` | `point-lio-rust` |
| 部品ゴールデン照合 | リポジトリ直下(Docker + ホスト `python3`) | `rust/run_preprocess_golden.sh <リポジトリ外の新しい出力ディレクトリ>`(Red: `POINTLIO_PREPROCESS_STUB=nan\|zero`) | 承認済み `golden/preprocess/SHA256SUMS` 一致 |
| 実トレース S2a〜S3b 照合 | リポジトリ直下(Docker + ホスト `python3`) | `rust/run_preprocess_trace_replay.sh <avia-quick-shack\|ouster-nc-quad-easy> <Bトレース出力先> <リポジトリ外の新しい出力ディレクトリ>`(Red: `POINTLIO_PREPROCESS_REPLAY_STUB=s2a\|s2b\|s3a\|s3b`) | 開発用 2 本 PLIN・[AGENTS.md](../../AGENTS.md)「トレースの取得(B)」の `full` モードで取った B 完全トレース(`mode=0, writer=0`) |
| debug / release 一致 | リポジトリ直下(Docker + ホスト) | `rust/run.sh run --locked --offline --bin preprocess_golden -- golden/preprocess <debug出力>` と `--release` 出力を 5 ファイル `cmp` 比較 | `point-lio-rust`、`golden/preprocess/` |
| `unsafe` 件数確認 | リポジトリ直下(ホスト) | `grep -rn 'unsafe' rust/pointlio-preprocess/`(`#![deny(unsafe_code)]` のみであることを確認) | — |
| clippy / fmt | リポジトリ直下(Docker) | `rust/run.sh clippy --release --locked --offline --all-targets -- -D warnings` / `rust/run.sh fmt --all -- --check` | `point-lio-rust` |

## 8. スコープ外

- S1a・S1b(受信・同期、時刻逆転破棄、IMU 時刻の ROS 丸め)→ イベントループの範囲。
- S3c(初期地図と iVox 挿入)→ iVox の範囲。
- `VELO16`・`HESAIxt32`・`cut_frame`・`con_frame`・`space_down_sample: false`・`imu_en: false`・`extrinsic_est_en: true`・big-endian `PointCloud2`。
- 並列化・SIMD・アルゴリズム改良(D の範囲)。
- B のバグ修正(必要が出たら停止して台帳に起票)。

## 実装で決めたこと

- `s2b` の `sort_by_time_and_remap` は、`-0.0` と `+0.0` の同値安定性を保ちつつ `NaN` 混在時のパニックを防ぐため、`-0.0` を `+0.0` に正規化して `total_cmp` を使う。
- `s2b` の `stable_voxel_grid` は、非正・非有限の `leaf_size` や `(max - min) * inv` が非有限・オーバーフローになる入力をパニックさせずパススルー分岐へ入れる(`saturating_add(1)` を使用)。
- `preprocess_trace_replay` は `PLTRACE\0` v6 の `mode=0`・`writer=0`・全ステージ/種別・終端(`reason=0`, 末尾余剰 0)・IN/OUT 厳密ペア・S3b 非有限フラグ `0` を検証し、`seek_relative` で高速ストリーミングする。
- S3b の `dot`/`norm`/`mul_vec3` は `pointlio-math` を変更せず `imu.rs` 内の非公開補助関数で Eigen 3.3.7 V0 の和の順に合わせた。

## 次の手順への引き継ぎ

- 2026-12-29 の完了ゲート([2026-12-28-preprocess-complete.md](../../docs/gates/2026-12-28-preprocess-complete.md))通過により本範囲は完了。次の範囲 `iVox` の着手準備へ進む。
- イベントループ統合時は `ImuProcess::new()` / `reset()`(`mean_acc = [0, 0, 0]`, `imu_need_init = true`, `after_imu_init = false`)をそのまま利用し、`restore_initialization` を挟まない複数フレーム連続の `ImuProcess` 状態遷移(BL-013 の蓄積・`after_imu_init` 遷移を含む)、`PointCloud2` の非正準レイアウト経路、および S3b の状態全体・`cov` を通した不変性を結合トレースで再確認する。
- 次回改修(イベントループ／ファズ対応時)への持ち越し改善(2026-12-29 独立レビュー): `run_preprocess_trace_replay.sh` への再現性メタデータ追記(`source-diff.patch` 等)、`PlinReader::next_record` の `payload_len` OOM 防御、軽微 4 件(`xxhash64` 32B 以上テストベクトル・S1a/S1b 検証強化・`assign_nan` アサート・簡易 YAML パーサ等)。

## 完了時に記録するもの

実施記録の詳細は [records/preprocess.md](../records/preprocess.md) を参照(2026-12-29 完了ゲート通過により確定)。

- `unsafe` の箇所数と行数: **0 件・0 行**(`#![deny(unsafe_code)]`)
- 部品ゴールデン 5 件: 全件 `0 differ`(`s2a_avia 0/32`, `s2a_ouster 0/33`, `s2b_downsample 0/32`, `s3a_imu_init 0/32`, `s3b_init_attitude 0/42`)
- 開発用 2 本実トレース(S2a〜S3b): `avia` (`s1a_imu=9953, s2a=491, s2b=490, s3a=3, s3b=1`)・`ouster` (`s1a_imu=19902, s2a=1991, s2b=1991, s3a=5, s3b=1`) ともに完全一致・照合器 `0 differ`
- 再現環境: `point-lio-rust`(`sha256:1aec8ce20e45bf85982dc8fd4cbd90e45ee8c58f65d61b6a07f5b6813d79ddb5`)、土台 `point-lio-noetic:pinned`(`sha256:4ffccd043d071a088d7b09e80eb78cbef3b61d777e2b4f146768bac3def2dead`)、`rustc 1.99.0 (b940084d7 2026-09-28)`、`AMD Ryzen 9 9900X 12-Core Processor`、`Cargo.lock` コミット `4b77f1e`
- 未検証の範囲: 範囲外のセンサ/モード(`VELO16`, `HESAIxt32`, `cut_frame`, `con_frame`, `space_down_sample: false`, `imu_en: false`, `extrinsic_est_en: true`, big-endian `PointCloud2`)、B 変種 V1〜V4 との差、他 CPU・他コンパイラ環境での再現(2026-10 の Ryzen 7 7700X 測定とは別機体。最終比較は同一機体で実施)、イベントループ結合後の全体挙動(連続 `ImuProcess` 状態遷移・非正準 `PointCloud2`・S3b 状態全体/`cov` 不変性)
