# 実施記録: iVox(IVox・pointBodyToWorld・S3c・S8)

プラン: [ivox.md](../plans/ivox.md)
対象ブランチ: `feat/pointlio-ivox`(土台 `dev` の `eacf466`、[完了ゲート](../../docs/gates/2026-12-29-ivox-complete.md) と同じコミットに収録)

## 再現環境

- 土台 C++ イメージ: `point-lio-noetic:pinned`(`sha256:4ffccd043d071a088d7b09e80eb78cbef3b61d777e2b4f146768bac3def2dead`)。`:latest` との ID 一致を確認済み
- Rust イメージ: `point-lio-rust`(`sha256:1aec8ce20e45bf85982dc8fd4cbd90e45ee8c58f65d61b6a07f5b6813d79ddb5`)
- `rustc -vV`: `rustc 1.99.0 (b940084d7 2026-09-28)`、`LLVM version: 23.1.1`、`host: x86_64-unknown-linux-gnu`
- CPU: `AMD Ryzen 9 9900X 12-Core Processor`
- 実行条件: Docker `--network none`、`--locked --offline`、`OMP_NUM_THREADS=1`、`RUSTFLAGS`/`target-cpu`/`mul_add` 指定なし
- 外部依存クレート: なし(`pointlio-math` へのパス依存のみ)。`rust/Cargo.lock` SHA256: `9e14c9e6de288fa7e31f8119701df0cf7044d39b4d8d440a521bfc75cc84b671`
- 基準ゴールデン: `golden/ivox/`(`PLIVXG01` v1、`e62e05e`、`SHA256SUMS` 一致確認済み)
- `unsafe`: **0 件・0 行**(`rust/pointlio-ivox/Cargo.toml` に `[lints.rust] unsafe_code = "deny"`、`lib.rs`・`bin/ivox_golden.rs`・`bin/ivox_trace_replay.rs`・`tests/ivox_l1.rs` に `#![deny(unsafe_code)]`)
- 参照 B 完全トレース(`56af7b7` 以降 `src/`・`include/`・`eval/config/canonical/` 非変更を確認済み):
  - `avia-quick-shack`: `~/data/slamrun-runs/preprocess-b-trace-avia-20261228/`
  - `ouster-nc-quad-easy`: `~/data/slamrun-runs/preprocess-b-trace-ouster-20261228/`

手順 1〜6 と R3 修正後の成果物は `/home/yukihasegawa/.gemini/antigravity-cli/brain/3b500233-53a7-4c17-9e16-7d0209cf2113/scratch/ivox-impl/` に保存した。実行時の未追跡 Rust ソースは `source-SHA256SUMS` に記録したハッシュで照合できる。`source-diff.patch` は作業ツリーとインデックスの差分である。確定コミットからソース一式を再現するには、そのコミットで照合を再実行する。

## 手順 1: クレート骨組み・`Cargo.lock`・部品ゴールデン Red

- `rust/Cargo.toml` に `pointlio-ivox` を追加し、`point-lio-rust` のリポジトリ書き込み可マウント下で `cargo generate-lockfile --offline` を実行して `rust/Cargo.lock` をオフライン更新(追加パッケージは `pointlio-ivox` のみ)。

  ロックファイルを生成する場合は、ワークスペースメンバーが揃った状態でリポジトリ直下から実行する。

  ```sh
  docker run --rm --network none --user "$(id -u):$(id -g)" \
    -e OMP_NUM_THREADS=1 -v "$PWD":/ws/src/point_lio:rw \
    -w /ws/src/point_lio/rust point-lio-rust cargo generate-lockfile --offline
  ```

- `src/{lib,types,golden,hash,ivox,transform,map_ops}.rs`、`src/bin/ivox_golden.rs`、`rust/run_ivox_golden.sh`(`POINTLIO_IVOX_STUB=real|nan|zero`、`POINTLIO_IVOX_COMPONENT`、`POINTLIO_IVOX_PROFILE=debug|release`、再現性メタデータ出力)を作成。
- `rust/run_ivox_golden.sh` 9 行目の `;;` 構文エラーを修正後に Red を確認:
  - `POINTLIO_IVOX_STUB=zero` (`red-zero`): 終了 **1**、全 5 部品 FAIL(`ivox_add_lru 33/33`, `ivox_knn 30/36`, `point_body_to_world 31/32`, `s3c_init_map 24/24`, `s8_map_incremental 33/33`)
  - `POINTLIO_IVOX_STUB=nan` (初回 `red-nan`): 浮動小数点出力を持たない `ivox_add_lru` を切り詰め出力にしていたため終了 **2**(`unexpected EOF`)。部分実行 `POINTLIO_IVOX_COMPONENT=ivox_knn POINTLIO_IVOX_STUB=nan` (`red-nan-knn`) で終了 **2**(`ERROR: ivox_knn[0] cand: non-finite f64 value (nan)`)
  - 手順 5 の時点で、`ivox_add_lru`・`s8_map_incremental` の `nan` stub を有効なゼロ形状へ変更し、全体実行を再実行した。`POINTLIO_IVOX_STUB=nan` (`step5-red-nan-v2`) で `ivox_knn` まで到達して終了 **2**(`ERROR: ivox_knn[0] cand: non-finite f64 value (nan)`)を確認

## 手順 2: Rust L1 テストと Red

- `rust/pointlio-ivox/tests/ivox_l1.rs` を実装前に作成(C++ `tests/ivox/ivox_tests.cpp` の 11 テスト相当に加え、`check_pid_insertion` 上限境界、`xxhash64` 参照ベクトル(空・`abc`・`0..45` の 45 B)、`hash_points_pw` / `hash_near` LE 符号化、S8 全点抑制、`golden::decode` 不正入力の計 16 件)。
- `rust/run.sh test --release --locked --offline -p pointlio-ivox --test ivox_l1` (`step2-l1-red.log`): 終了 **101**、`1 passed; 15 failed`(`golden_decode_rejects_malformed_inputs` のみ手順 1 の `golden.rs` 実装済みで通過)。

## 手順 3〜4: 本体実装と L1・部品ゴールデン通過

- `src/hash.rs`・`src/ivox.rs`(インデックス管理の双方向リスト + `HashMap<[i32; 3], usize>` + `free_list`、`unsafe` 0 行、近傍キーに `checked_add`)を実装し、部分照合を確認:
  - `POINTLIO_IVOX_COMPONENT=ivox_add_lru` (`step3-add-lru`): 終了 **0**、`PASS ivox_add_lru: 0/33 records differ`
  - `POINTLIO_IVOX_COMPONENT=ivox_knn` (`step3-knn`): 終了 **0**、`PASS ivox_knn: 0/36 records differ`
- `src/transform.rs`(Eigen 3.3.7 V0 積和順 `mul_vec3`・`point_body_to_world`)・`src/map_ops.rs`(`InitMapAccumulator`・`map_incremental`)を実装し、全体検証を確認:
  - `rust/run.sh test --release --locked --offline` (`step4-tests.log`): 終了 **0**(`pointlio-ivox` 16/16、`pointlio-math` 24/24、`pointlio-preprocess` 12/12)
  - `rust/run_ivox_golden.sh` (`step4-golden`): 終了 **0**、全 5 部品 `0 differ`(`ivox_add_lru 0/33`, `ivox_knn 0/36`, `point_body_to_world 0/32`, `s3c_init_map 0/24`, `s8_map_incremental 0/33`)

## 手順 5: 実トレース再実行(S3c・S7 近傍・S8)と段階別 Red

リポジトリ直下から実行する。第 2 引数に `trace.bin` を含む B トレース出力ディレクトリ、第 3 引数にリポジトリ外の新しい出力ディレクトリを渡す。照合の終了コードは `replay-exit.txt` に記録される。

```sh
ivox_results=$(mktemp -d /tmp/pointlio-ivox-replay.XXXXXXXX)
rust/run_ivox_trace_replay.sh avia-quick-shack \
  "$HOME/data/slamrun-runs/preprocess-b-trace-avia-20261228" "$ivox_results/avia"
rust/run_ivox_trace_replay.sh ouster-nc-quad-easy \
  "$HOME/data/slamrun-runs/preprocess-b-trace-ouster-20261228" "$ivox_results/ouster"
POINTLIO_IVOX_REPLAY_STUB=s3c rust/run_ivox_trace_replay.sh avia-quick-shack \
  "$HOME/data/slamrun-runs/preprocess-b-trace-avia-20261228" "$ivox_results/red-s3c"
```

- `src/bin/ivox_trace_replay.rs`(`BufReader::seek_relative` による高速ストリーミング走査、ヘッダ/終端/IN-OUT ペア/非ゼロ件数検証)と `rust/run_ivox_trace_replay.sh`(PLIN SHA256・`trace_format.py` ヘッダ検証・正準 YAML 解析・再現性メタデータ出力)を実装。
- 初回コンパイルで `Stats` の `#[derive(Debug)]` 漏れを修正後、初回実行を通過:
  - `avia-quick-shack` (`step5-replay-avia`): 終了 **0**、`records=2477386`, `final_next_pid=53597`, `final_grids=1887`, `final_points=53597`, `S3c calls=1 builds=1 mismatches=0`, `S7 calls=400712 first_hash_checks=487 points=401504 mismatches=0`, `S8 calls=487 called=487 skipped=0 mismatches=0`, `PASS total_mismatches=0`
  - `ouster-nc-quad-easy` (`step5-replay-ouster`, 55 秒): 終了 **0**、`records=28661844`, `final_next_pid=129091`, `final_grids=3363`, `final_points=129091`, `S3c calls=1 builds=1 mismatches=0`, `S7 calls=4751156 first_hash_checks=1985 points=12804405 mismatches=0`, `S8 calls=1985 called=1985 skipped=0 mismatches=0`, `PASS total_mismatches=0`
- S7 OUT で `got.pids` を `frame_s7_near` に積み、S8 IN の `hash_near` で実出力を検証する。スクリプトは `POINTLIO_IVOX_REPLAY_STUB=s3c|s7|s8` をバイナリの `--stub` に渡し、比較直前のローカル値を摂動する。この変更後の再実行:
  - `avia-quick-shack` (`step5-replay-avia-v2`): 終了 **0**、`PASS total_mismatches=0`
  - `ouster-nc-quad-easy` (`step5-replay-ouster-v2`, 55 秒): 終了 **0**、`PASS total_mismatches=0`
- 段階別リプレイ Red(`avia-quick-shack`):
  - `POINTLIO_IVOX_REPLAY_STUB=s3c` (`step5-red-s3c`): 終了 **1**、`S3c mismatches=1`, `S7 mismatches=0`, `S8 mismatches=0`
  - `POINTLIO_IVOX_REPLAY_STUB=s7` (`step5-red-s7`): 終了 **1**、`S3c mismatches=0`, `S7 mismatches=1`, `S8 mismatches=0`(`got_pids=[375, 392, 368, 397, 363] exp_pids=[374, 392, 368, 397, 363]`)
  - `POINTLIO_IVOX_REPLAY_STUB=s8` (`step5-red-s8`): 終了 **1**、`S3c mismatches=0`, `S7 mismatches=0`, `S8 mismatches=1`(`hash=(0x63dc52907d8c85e3 vs 0x63dc52907d8c85e2)`)

## 手順 6: 品質・再現性チェック

- 初回 `clippy` で 3 件(`needless_range_loop` in `ivox_l1.rs`、`unused_assignments` on `saw_end` と `if_same_then_else` in `ivox_trace_replay.rs`)を修正した。クレートの整形は `docker run --rm --network none --user "$(id -u):$(id -g)" -e OMP_NUM_THREADS=1 -v "$PWD":/ws/src/point_lio:rw -w /ws/src/point_lio/rust point-lio-rust cargo fmt -p pointlio-ivox` で適用できる。
- 修正後の最終結果:
  - `rust/run.sh fmt --all -- --check`: 終了 **0**
  - `rust/run.sh clippy --release --locked --offline --all-targets -- -D warnings`: 終了 **0**(0 警告)
  - `rust/run.sh test --release --locked --offline` (`step6-tests-r2.log`): 終了 **0**(`pointlio-ivox` 16/16、`pointlio-math` 24/24、`pointlio-preprocess` 12/12)
  - `rust/run_ivox_golden.sh` (`step6-release-r2`): 終了 **0**、全 5 部品 `0 differ`
  - `POINTLIO_IVOX_PROFILE=debug rust/run_ivox_golden.sh` (`step6-debug-r2`): 終了 **0**、全 5 部品 `0 differ`
  - debug vs release 5 ファイル `cmp`: 全 5 ファイル `CMP_OK`(0 バイト差)
  - `grep -rn 'unsafe' rust/pointlio-ivox/`: `unsafe_code = "deny"` / `#![deny(unsafe_code)]` / ドキュメントコメントの 6 行のみ(実コードの `unsafe` **0 件・0 行**)
  - `avia-quick-shack` (`step6-replay-avia-r2`): 終了 **0**、`PASS total_mismatches=0`
  - `ouster-nc-quad-easy` (`step6-replay-ouster-r2`, 55 秒): 終了 **0**、`records=28661844`, `final_next_pid=129091`, `final_grids=3363`, `final_points=129091`, `S3c calls=1 builds=1 mismatches=0`, `S7 calls=4751156 first_hash_checks=1985 points=12804405 mismatches=0`, `S8 calls=1985 called=1985 skipped=0 mismatches=0`, `PASS total_mismatches=0`

## R3 独立差分レビューと修正

文脈を持たない独立 subagent(`reviewer`、`iVox R3 Diff Reviewer`)が `eacf466` からの固定差分(再現環境に記した成果物ディレクトリの `r3-ivox/changes.patch`)をレビューし、**必須 1 件・推奨 2 件・軽微 5 件**が指摘された。うち必須 1・推奨 2・軽微 1 を修正し再検証した:

| ID | 区分 | 内容 | 対応 |
| --- | --- | --- | --- |
| F-01 | 必須 | `ivox_trace_replay.rs` に非有限値(`NaN`/`Inf`)の終了 2 検査が欠落 | `S3c OUT` の期待/算出 `world_points` と `S7 OUT` の `distances`/`next.dist`/`outside_min`(各 `Some`)に `is_finite()` 検査(違反時終了 2)を追加 |
| F-02 | 推奨 | `ivox_trace_replay.rs` の `skip_string_stream` / `S3c` と `ivox_golden.rs` の `Vec::with_capacity` 前に残りバイト長検証が不足 | `skip_string_stream` に `file_len` と 64 KiB 上限検査を追加し、各 `Vec::with_capacity` 前に残りバイト長検証を追加 |
| F-03 | 推奨 | `ivox_trace_replay.rs` で `S7` IN/OUT の `selected` 一致検証、全 `pending_*` 排他検証、EOF 時 S7 バッファ空検証が不足 | 3 点すべて追加 |
| F-04 | 軽微 | `run_ivox_golden.sh`・`run_ivox_trace_replay.sh` の `cargo build` 失敗終了コード `1` が不一致と重複 | 両箇所を `exit 2` に変更 |
| F-05〜08 | 軽微 | `--stub` の比較直前摂動仕様の明記、整数専用 2 部品の単体 `nan`、簡易 YAML パーサ前提、L1 追加境界 | 完了ゲート §7.1 に記録(コード非変更) |

R3 修正後の最終再検証(`r3fix-*`):
- `rust/run.sh fmt --all -- --check`: 終了 **0**
- `rust/run.sh clippy --release --locked --offline --all-targets -- -D warnings`: 終了 **0**(0 警告)
- `rust/run.sh test --release --locked --offline` (`r3fix-tests.log`): 終了 **0**(`pointlio-ivox` 16/16、`pointlio-math` 24/24、`pointlio-preprocess` 12/12)
- `rust/run_ivox_golden.sh` (`r3fix-release`)・`POINTLIO_IVOX_PROFILE=debug` (`r3fix-debug`): 双方終了 **0**、全 5 部品 `0 differ`、5 ファイル `cmp` すべて `CMP_OK`(0 バイト差)
- `grep -rn 'unsafe' rust/pointlio-ivox/`: 6 行のみ(実コード `unsafe` **0 件・0 行**)
- `avia-quick-shack` (`r3fix-replay-avia`): 終了 **0**、`PASS total_mismatches=0`
- `ouster-nc-quad-easy` (`r3fix-replay-ouster`, 55 秒): 終了 **0**、`records=28661844`, `final_next_pid=129091`, `final_grids=3363`, `final_points=129091`, `S3c calls=1 builds=1 mismatches=0`, `S7 calls=4751156 first_hash_checks=1985 points=12804405 mismatches=0`, `S8 calls=1985 called=1985 skipped=0 mismatches=0`, `PASS total_mismatches=0`
- 段階別 Red(`r3fix-red-s3c|s7|s8`): すべて終了 **1**、該当段階のみ `mismatches=1`(他 2 段階は `0`)

R3 修正差分 F-01〜F-04 の独立再レビューは、人の判断で不要とした([完了ゲート §8](../../docs/gates/2026-12-29-ivox-complete.md#8-判定))。

## 手順 7: 引き継ぎ後の最終検証(2026-12-29)

検証ログは `~/data/slamrun-runs/ivox-complete-2026-12-29/` に保存した。引き継ぎスナップショットと開発用 2 本の bag・PLIN および `golden/ivox/SHA256SUMS` の一致を確認した。固定 Docker イメージの ID と `rust/Cargo.lock` の SHA256 は上記の再現環境と一致した。

| 検証 | 結果 | ログ |
| --- | --- | --- |
| `cargo test --release --locked --offline` | 52/52 通過(iVox 16、数学 24、前処理 12) | `cargo.log` |
| `cargo clippy --release --locked --offline --all-targets -- -D warnings`、`cargo fmt --all -- --check` | 終了 0、clippy 0 警告 | `cargo.log` |
| 部品ゴールデン照合と debug/release 比較 | 両プロファイルとも 5 部品不一致 0 件、5 `.bin` の `cmp` がすべて一致 | `golden-release.log`、`golden-debug.log`、`cmp.log` |
| 部品ゴールデン Red | `nan` は `ivox_knn` の非有限値を検出して終了 2。`zero` は全 5 部品が `FAIL`、終了 1 | `golden-nan.log`、`golden-zero.log` |
| 開発用 2 本の B 完全トレース照合 | S3c・S7 近傍・S8 ともに不一致 0 件 | `replay-avia.log`、`replay-ouster.log` |
| 段階別リプレイ Red | `s3c`・`s7`・`s8` とも終了 1、指定段階のみ不一致 1 件 | `red-s3c.log`、`red-s7.log`、`red-s8.log` |

作業範囲は `session_end.py` で照合した。`unsafe` は 0 件・0 行。実装前 L1 Red の終了 101 と 15 件失敗は手順 2 の既存ログを照合した。文書検査と人の判断は [完了ゲート](../../docs/gates/2026-12-29-ivox-complete.md) に記録した。

## 未検証の範囲

- 範囲外のモード・経路は [iVox の定義 §1.2](../../docs/ivox-definition.md#12-範囲外の経路) を参照。
- B の変種(V1〜V4)どうしの本範囲の 1 ステップの差。
- 実データでの `NEARBY` 他種別(`CENTER`・`NEARBY18`・`NEARBY26`)や `capacity` 退避の大規模発火(正準設定は `NEARBY6`、`capacity = 1000000`)。
- 他 CPU・他コンパイラ環境での再現確認。
- 推定器・イベントループ結合後の全体挙動(J1〜J5 の最終評価、性能計測)。

BL-021 の `curvature`・法線は未使用と仕様に固定した([着手ゲート §8](../../docs/gates/2026-12-29-ivox-start.md#8-判定))。
