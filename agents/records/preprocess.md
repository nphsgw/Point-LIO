# 実施記録: 前処理(S2a・S2b・S3a・S3b)

プラン: [preprocess.md](../plans/preprocess.md)
対象コミット: Rust 実装 `4b77f1e`(土台 `dev` の `56af7b7`)

## 再現環境

- 土台 C++ イメージ: `point-lio-noetic:pinned`(`sha256:4ffccd043d071a088d7b09e80eb78cbef3b61d777e2b4f146768bac3def2dead`)。`:latest` との ID 一致を確認済み
- Rust イメージ: `point-lio-rust`(`sha256:1aec8ce20e45bf85982dc8fd4cbd90e45ee8c58f65d61b6a07f5b6813d79ddb5`)
- `rustc -vV`: `rustc 1.99.0 (b940084d7 2026-09-28)`、`LLVM version: 23.1.1`、`host: x86_64-unknown-linux-gnu`
- CPU: `AMD Ryzen 9 9900X 12-Core Processor`
- 実行条件: Docker `--network none`、`--locked --offline`、`OMP_NUM_THREADS=1`、`RUSTFLAGS`/`target-cpu`/`mul_add` 指定なし
- 外部依存クレート: なし(`pointlio-math` のみ)。`Cargo.lock` コミット: `4b77f1e`
- `unsafe`: 0 件・0 行(`lib.rs`・`bin/preprocess_golden.rs`・`bin/preprocess_trace_replay.rs`・`tests/preprocess_l1.rs` に `#![deny(unsafe_code)]`)

## 手順 0: B 完全トレースの事前取得(`56af7b7` クリーン上)

- `avia-quick-shack`: `~/data/slamrun-runs/preprocess-b-trace-avia-20261228`(約 1008 MB、`imu=9953, lidar=491, odometry=487, cloud_frames=487`)、終了 0
- `ouster-nc-quad-easy`: `~/data/slamrun-runs/preprocess-b-trace-ouster-20261228`(約 8.7 GB、`imu=19902, lidar=1991, odometry=1985, cloud_frames=1985`)、終了 0

## 手順 1〜2: Red の確認

- 部品ゴールデン Red(`rust/run_preprocess_golden.sh`):
  - `POINTLIO_PREPROCESS_STUB=nan` (`~/data/slamrun-runs/preprocess-red-nan-20261228`): 終了 **2**(`ERROR: s2a_avia[0] candidate points: non-finite f32 value`)
  - `POINTLIO_PREPROCESS_STUB=zero` (`~/data/slamrun-runs/preprocess-red-zero-20261228`): 終了 **1**、全 5 部品 FAIL(`s2a_avia 27/32`, `s2a_ouster 31/33`, `s2b_downsample 29/32`, `s3a_imu_init 32/32`, `s3b_init_attitude 42/42`)
- L1 Red(`rust/run.sh test --release --locked --offline --test preprocess_l1`): 終了 101、`0 passed; 9 failed`

## 手順 3〜6: 初回実装と検証

- `plin.rs`・`lidar.rs`・`voxel.rs`・`imu.rs` を実装し、L1(`pointlio-math` 24/24、`pointlio-preprocess` 9/9)と 5 部品ゴールデン(`preprocess-golden-rust-20261228`: 全 5 部品 0 differ)が通過。
- `preprocess_trace_replay.rs` の初回実行で `ouster` の 8.7 GB トレースが遅かったため、スキップ処理を `BufReader::seek` から `seek_relative` に変更(バッファ破棄を解消、2 本+Red が 18 秒で完了)。
- 初回の `clippy` で `dead_code` 1 件・`manual_is_multiple_of` 1 件・`chunks_exact_to_as_chunks` 1 件・`type_complexity` 1 件を解消し、`cargo fmt -p pointlio-preprocess` を適用。

## 独立レビュー(`Preprocess Diff Reviewer`)と対応

文脈を持たない独立 subagent によるレビューで **必須 4 件・推奨 5 件・軽微 4 件** が指摘され、すべて修正した(`4b77f1e`):

| 区分 | 内容 | 対応 |
| --- | --- | --- |
| 必須 1 | `ImuProcess::new()`/`reset()` の `mean_acc` 初期値(`-1.0` → `0.0`)および `reset()` の `imu_need_init`/`after_imu_init` 未リセット | `src/IMU_Processing.cpp` 21・39〜43 行に一致させ、回帰テスト追加 |
| 必須 2 | `stable_voxel_grid` の `(max - min) * inv` 整数化で飽和 `+1` が debug パニック／release 負ラップ | 非正・非有限 `leaf_size` および非有限幅をパススルー分岐へ、`saturating_add(1)` を使用し、回帰テスト追加 |
| 必須 3 | `plin.rs`・`golden.rs`・`preprocess_golden.rs`・`preprocess_trace_replay.rs` でサイズ検証前の `Vec::with_capacity` | 各所で残りバイト数検証を `with_capacity` 前へ移動し、不正ヘッダ回帰テスト追加 |
| 必須 4 | `preprocess_trace_replay.rs` で不正ステージ/種別黙殺、IN/OUT ペア・`frame` 未検査、終端検証不足、S2a/S2b 0 件未検査 | 全ステージ/種別・終端(`kind=3`, `frame=group=NONE`, 末尾余剰 0)・厳密 IN/OUT ペア・全 4 段階件数 `>0`・未完了 IN 残存を検査 |
| 推奨 1 | `sort_by_time_and_remap` の `NaN` 混在時パニック防止 | `-0.0` を `+0.0` に正規化して `total_cmp` を使い全順序化、回帰テスト追加 |
| 推奨 2 | `preprocess_trace_replay.rs` の S3a カウント、`writer == 0`、S3b `state_bad`/`cov_bad`、文字列/レコード長残量未検証 | すべて検査を追加(`run_preprocess_trace_replay.sh` にも `writer == 0` 検査を追加) |
| 推奨 3 | `preprocess_trace_replay.rs` の `--stub zero` が S2a で即終了し S2b/S3a/S3b 分岐が到達不能 | `preprocess_trace_replay.rs` を `--stub s2a\|s2b\|s3a\|s3b`(ラッパ `rust/run_preprocess_trace_replay.sh` では環境変数 `POINTLIO_PREPROCESS_REPLAY_STUB`)の段階別指定へ変更(`run_preprocess_golden.sh` の `POINTLIO_PREPROCESS_STUB=nan\|zero` は変更なし) |
| 推奨 4 | `run_preprocess_trace_replay.sh` の Python 照合エラー終了コード | `try/except (OSError, ValueError)` で終了 2 に統一 |
| 推奨 5 | L1 `s3b` 微小角テストの回転軸が X 軸重力と平行 | `g` と直交する軸を選ぶよう修正 |
| 軽微 1 | `lidar.rs` の `u32` キャスト境界 | `u32::try_from` を追加 |
| 軽微 2 | `plin.rs` の `EINTR` リトライと `total_points == 0` 早期 return | 双方対応 |
| 軽微 3 | `preprocess_golden.rs` の `stub_output` (`s2b`) 入力長未検証 | `r.remaining() == n_in.saturating_mul(20)` を追加 |
| 軽微 4 | L1 `s3a` の `angular_velocity` 独立乱数化と `mean_gyr` アサート | 双方対応 |

## 修正後の最終検証(`4b77f1e`)

- `rust/run.sh fmt --all -- --check`: 終了 0
- `rust/run.sh clippy --release --locked --offline --all-targets -- -D warnings`: 終了 0(0 警告)
- `rust/run.sh test --release --locked --offline`: 終了 0(`pointlio-math` 24/24 PASS、`pointlio-preprocess` 12/12 PASS)
- 部品ゴールデン照合(`~/data/slamrun-runs/preprocess-golden-rust-20261228-r2`): 終了 0、全 5 部品 `0 differ`(`s2a_avia 0/32`, `s2a_ouster 0/33`, `s2b_downsample 0/32`, `s3a_imu_init 0/32`, `s3b_init_attitude 0/42`)
- 実トレース再実行(S2a〜S3b、26 秒で完了):
  - `avia-quick-shack`(`~/data/slamrun-runs/preprocess-replay-avia-20261228-r2`): 終了 0、`s1a_imu=9953 s2a=491 s2b=490 s3a=3 s3b=1` 完全一致、照合器 `s3a_imu_init 0/3`, `s3b_init_attitude 0/1`
  - `ouster-nc-quad-easy`(`~/data/slamrun-runs/preprocess-replay-ouster-20261228-r2`): 終了 0、`s1a_imu=19902 s2a=1991 s2b=1991 s3a=5 s3b=1` 完全一致、照合器 `s3a_imu_init 0/5`, `s3b_init_attitude 0/1`
- 4 段階リプレイ Red(`avia-quick-shack`、実行コマンド: `POINTLIO_PREPROCESS_REPLAY_STUB=<stage> rust/run_preprocess_trace_replay.sh avia-quick-shack ~/data/slamrun-runs/preprocess-b-trace-avia-20261228 ~/data/slamrun-runs/preprocess-replay-red-<stage>-20261228`):
  - `s2a`: 終了 1(`ERROR: S2a rec=21: mismatch`)
  - `s2b`: 終了 1(`ERROR: S2b OUT frame=2: mismatch`)
  - `s3a`: 終了 1(`FAIL s3a_imu_init: 3/3 records differ`, `PASS s3b_init_attitude: 0/1`)
  - `s3b`: 終了 1(`PASS s3a_imu_init: 0/3`, `FAIL s3b_init_attitude: 1/1 records differ`)
- debug vs release バイト一致(`~/data/slamrun-runs/preprocess-debug-release-20261228-r2`): 5 ファイルすべて `cmp` OK
- `grep -rn 'unsafe' rust/pointlio-preprocess/`: 4 箇所の `#![deny(unsafe_code)]` のみ(`unsafe` 0 件・0 行)
