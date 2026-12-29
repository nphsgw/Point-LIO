# プラン: iVox(IVox・pointBodyToWorld・S3c・S8)

状態: 完了(2026-12-29、[完了ゲート](../../docs/gates/2026-12-29-ivox-complete.md) 通過)
元資料: [計画書](../../docs/rust-reimplementation-verification-plan.md) §6・フェーズ3、[iVox の定義](../../docs/ivox-definition.md)、[事前登録](../../docs/metrics-preregistration.md) 付録の iVox 基準([導出と履歴](../../docs/ivox-tolerance-proposal.md))、[状態の定義](../../docs/state-definition.md)、[内部トレースの仕様](../../docs/trace-format.md)、[台帳](../../docs/bug-ledger.md) BL-010・BL-012・BL-018・BL-021・BL-026・BL-028

## 1. 概要

iVox 地図本体(`IVox<3, DEFAULT>`)、座標変換(`pointBodyToWorld`)、初期地図構築(S3c `init_map_frame`)、増分地図更新(S8 `MapIncremental`)を Rust クレート `rust/pointlio-ivox` へ移し、部品ゴールデン出力(`golden/ivox/`、`e62e05e` で正式書き出し済み)および開発用 2 本の B 完全トレース(S3c・S7 近傍・S8)の双方で事前登録の基準内に一致させる。

完了すると、計画書 §6 の移す順で 3 番目の範囲が完了し、次の推定器・イベントループがそのまま使える疎ボクセル地図・近傍探索・地図更新の型と処理が揃う。

## 2. 背景

- 全体および各範囲の進捗は [docs/README.md](../../docs/README.md) 1 節を参照する。
- 関連するバグ修正・未解決事項の状態と決定は [bug-ledger.md](../../docs/bug-ledger.md)(BL-010・012・018・021・026・028)を参照する。
- 本範囲の着手条件・判断待ち事項は着手ゲート [2026-12-29-ivox-start.md](../../docs/gates/2026-12-29-ivox-start.md) を参照する。

## 3. 詳細設計

### 3.1 ワークスペースとクレート構成

`rust/Cargo.toml` のワークスペースメンバーに `pointlio-ivox` を追加する。外部クレート依存は**なし**(`pointlio-math` のみ参照)。クレート全体で `#![deny(unsafe_code)]` とし、`unsafe` は **0 件・0 行**とする。

```
rust/pointlio-ivox/
  Cargo.toml                     pointlio-math へのパス依存のみ
  src/
    lib.rs                       #![deny(unsafe_code)]、公開 API
    types.rs                     Point4(x, y, z, intensity: f32)、NearbyType、IvoxOptions、EvictedCell、KnnResult
    hash.rs                      xxHash64(seed = 0)、hash_map 要約シリアライズ
    ivox.rs                      Ivox(Pos2Grid, AddPoints, LRU 管理・退避 >= capacity, GetClosestPoint)
    transform.rs                 point_body_to_world(f64 Eigen 3.3.7 V0 積和順 → f32)
    map_ops.rs                   S3c init_map_frame 蓄積・構築、S8 map_incremental
    golden.rs                    PLIVXG01 v1 リーダ・ライタ
    bin/
      ivox_golden.rs             部品ゴールデン出力生成(`ivox_golden <base_dir> <out_dir>`)
      ivox_trace_replay.rs       開発用トレース(S3c・S7 近傍・S8)再実行と検証
  tests/
    ivox_l1.rs                   L1 単体テスト(C++ tests/ivox/ivox_tests.cpp に対応)
```

### 3.2 C++ との対応と注意

| C++ の対象 | Rust の対象 | 差異・注意 |
| --- | --- | --- |
| `IVox::IVox(Options)` / `Pos2Grid`(`include/ivox/ivox3d.h` 65〜68・316〜319 行) | `ivox::Ivox::new`, `pos2grid` | `inv_resolution = (1.0_f64 / (resolution as f64)) as f32`。`pos2grid` は `(pt * inv_resolution).floor() as i32` |
| `IVox::AddPoints`(`include/ivox/ivox3d.h` 289〜314 行) | `ivox::Ivox::add_points` | セル構造はインデックス管理の双方向リスト + `HashMap<[i32; 3], usize>`(`unsafe` 0 行で O(1) splice・退避を実現)。退避条件は `len >= capacity`(`capacity >= 1` のとき最大保持 `capacity - 1`。`capacity <= 1` は即時退避)。既存セル再アクセス時は先頭へ移動。トレース時は `count > u32::MAX as u64 - next_pid as u64` で `RangeError` 停止(`src/trace.h` 155 行・`src/trace.cpp` 185〜188 行) |
| `IVox::GetClosestPoint`・`KNNPointByCondition`・`distance2`(`include/ivox/ivox3d.h` 151〜239 行、`include/ivox/ivox3d_node.hpp` 12〜16・111〜127・150〜217 行) | `ivox::Ivox::get_closest_point` | `distance2` は `f32` 差の**右結合** 2 乗和(`dx*dx + (dy*dy + dz*dz)`)を `f64` 昇格。`dist < max_range * max_range`(厳密 `<`)で候補追加、範囲外は `outside_min` 更新。`(dist, pid)` 辞書順で上位 `K` 点＋次候補 `next`(BL-012)。候補 0 件時は空出力・`false`(BL-010) |
| `trace::hash_map`(`src/trace.h` 98〜108 行) | `hash::hash_map` | LRU 先頭→末尾の順に `CELL(key[0..3]: i32, count: u32)` + `pids: u32[]` をリトルエンディアンで `xxHash64`(seed = 0) |
| `pointBodyToWorld`(`src/Estimator.cpp` 410〜442 行) | `transform::point_body_to_world` | `extrinsic_est_en: false`・`use_imu_as_input: false`。`rust/pointlio-math/src/linalg.rs` の `mul_vec3` は `pub(crate)` のため、`rust/pointlio-math/` 非変更方針に従い `pointlio-ivox::transform` 側に同式(Eigen 3.3.7 V0 積和順: `f64`、行 0・1 左結合・行 2 右結合)を実装し `f32` へ丸め、`intensity` コピー(BL-021: `curvature`/法線は持たない) |
| `init_map_frame`(`src/laserMapping.cpp` 525〜549 行) | `map_ops::InitMapAccumulator` | `feats_undistort` を `point_body_to_world` で変換して蓄積、`len >= init_map_size` で `add_points`・蓄積クリア・`created = true`(クリア後はそのまま再蓄積可能) |
| `MapIncremental`(`src/laserMapping.cpp` 123〜157 行) | `map_ops::map_incremental` | `fs = filter_size_map_min as f32`、`center[c] = ((pw[c] / fs).floor() + 0.5_f32) * fs`(**`f32` 実除算**)、`(near[c] - center[c]) as f64` の絶対値が全軸で `< 0.5 * filter_size_map_min`(厳密 `<`)なら抑制 |

### 3.3 ビルドと実行環境

- 既存の Docker イメージ `point-lio-rust`(`point-lio-noetic:pinned` 派生、Rust 1.99.0、glibc 2.31)を使う。
- `RUSTFLAGS`・`target-cpu`・`mul_add` は使わない。`rust/run.sh` は `--network none` で起動し、呼び出し側から `cargo` 引数に `--locked --offline` を渡す。
- 照合器はホストの `python3` で既存の `tests/ivox/compare_ivox_golden.py` と `tests/trace/trace_format.py`(ヘッダ検証)を流用する(Rust 側に新しい照合器を作らない)。

### 3.4 トレース再実行(`ivox_trace_replay`)の設計

開発用 2 本の B 完全トレース(`PLTRACE\0` v6)をストリーミング走査し、正準 YAML(`eval/config/canonical/<ID>.yaml`、ヘッダの `config_sha256` と照合)から `mapping/ivox_grid_resolution`・`ivox_nearby_type`・`init_map_size`・`filter_size_map`・`mapping/extrinsic_R`・`mapping/extrinsic_T` を読み込む。

- **S3c**: S3c IN の `accumulated` と `InitMapAccumulator` の現在蓄積数の一致を確認したうえで実行し、S3c OUT の世界座標点・`created`・`first_pid`・`inserted`・`evicted`・`hash_map` と完全一致検証する。挿入した点ごとに `pid -> Point4` テーブルを維持する。
- **S7 近傍**: フレーム最初の S7 IN(`first == true`)で `hash_map` が現在の地図要約と一致することを検証する([trace-format.md](../../docs/trace-format.md) §5.1)。各 S7 点の探索点 `PQ`(B の予測後世界座標点)で `get_closest_point` を実行し、S7 OUT の `pids`・`distances`・`has_next`・`next_distance`(`has_next == true` 時)・`has_outside`・`outside_distance`(`has_outside == true` 時)と完全一致／ビット一致検証する(単段比較であり推定器誤差は入らない)。同一フレーム内の各点の `PW`(S7 OUT の世界座標点)と `pids` を記録しておく。
- **S8**: `called == false` のフレームでは `map_incremental` を呼ばず、当該フレームで蓄積した S7 の `feats_down_world`・`pids` バッファをクリアする。`called == true` のフレームでは、**同一フレーム内の全グループの S7 OUT** から集めた `feats_down_world` と `pid -> Point4` テーブルから復元した `Nearest_Points` のハッシュが S8 IN の 2 ハッシュと一致することを検証したうえで `map_incremental` を実行し、S8 OUT の `inserted`・`first_pid`・`evicted`・`hash_map` と完全一致検証する(追加された点も `pid -> Point4` テーブルへ登録し、処理後にバッファをクリアする)。

## 4. テスト影響範囲

- 既存の C++ ソース(`src/`・`include/`)、`golden/math/`、`golden/preprocess/`、`rust/pointlio-math/`、`rust/pointlio-preprocess/` は変更しない。
- 追加・更新先は `rust/pointlio-ivox/`、`rust/Cargo.toml`、`rust/Cargo.lock`、`rust/run_ivox_golden.sh`、`rust/run_ivox_trace_replay.sh`、`agents/records/ivox.md`、`agents/commands.md`、`docs/README.md`、`docs/gates/2026-12-29-ivox-complete.md`。

## 5. 新規テストケース

期待値の出典はすべて B(`ivox_golden` / 開発用 2 本の完全トレース)および [ivox-definition.md](../../docs/ivox-definition.md)。

| 台帳 ID／要件 | 前提・入力 | 操作 | 期待結果と許容誤差 | 出典 | 種別 |
| --- | --- | --- | --- | --- | --- |
| L2 部品ゴールデン(5 部品) | 承認済み `golden/ivox/`(`SHA256SUMS` 一致) | `ivox_golden` 実行 → `compare_ivox_golden.py` | 終了 0。全 5 部品が完全一致／ビット一致(`0 differ`) | B のゴールデン出力 | 結合 |
| Red の確認(部品ゴールデン) | 同上 | 仮実装(NaN / 0 返し)で同コマンド | NaN で終了 2、0 で終了 1 かつ全 5 部品が `FAIL` | 照合器の契約 | 結合 |
| L2 実トレース(S3c・S7 近傍・S8) | 開発用 2 本(`avia-quick-shack` / `ouster-nc-quad-easy`)の B 完全トレース | `ivox_trace_replay` で S3c・S7 近傍・S8 を再実行 | 全フレーム・全 S7 点で S3c(`world`, `created`, `first_pid`, `inserted`, `evicted`, `hash_map`)、S7(`pids`, `distances`, `has_next`, `next_distance`, `has_outside`, `outside_distance`)、S8(`inserted`, `first_pid`, `evicted`, `hash_map`)が完全一致／ビット一致(不一致 0 件) | B 完全トレース | 結合 |
| Red の確認(段階別リプレイ) | 同上 | `POINTLIO_IVOX_REPLAY_STUB=s3c\|s7\|s8` | 終了 1 かつ指定した該当段階のみ不一致になること | リプレイ照合契約 | 結合 |
| BL-010 退行防止 | 候補 0 件のクエリ | `Ivox::get_closest_point` | `found == false`、`near.is_empty()` | `ivox_tests.cpp` / BL-010 | 単体 |
| BL-012 退行防止 | 格子上同距離タイ・単一セル `K+4` 点・4 種 `NearbyType` | `Ivox::get_closest_point` | 総当たりと `(dist, pid)` 順および `next`・`outside_min` がビット一致 | `ivox_tests.cpp` / BL-012 | 単体・性質 |
| 非結合演算順・`f64` 精度 | `distance2` `(4096, 1, 1)`、`pointBodyToWorld` `M = 2^55`・`M32 = 2^25` | `get_closest_point` / `point_body_to_world` | `distance2` 右結合、内側・外側積とも行 0・1 左結合・行 2 右結合、`f64` 精度がビット一致 | `ivox_tests.cpp` / `ivox-definition.md` | 単体 |
| LRU・退避境界・PID 上限 | `capacity = 1, 3`・既存セル再アクセス・`next_pid` 上限境界 | `Ivox::add_points` / PID 上限検査 | `>= capacity` 退避、再アクセスセルが先頭移動、`hash_map` 一致、`count > u32::MAX - next_pid` で `RangeError` | `ivox_tests.cpp` / `trace-format.md` | 単体 |
| S8 混合型演算・境界 | `filter_size_map_min = 0.3` (`v = 4.5f` 分離), `1.0` (`|dis| == 0.5 * filter_size_map_min`) | `map_incremental` | `f32` 実除算 `center` と厳密 `<` で B と一致 | `ivox_tests.cpp` | 単体 |
| 最適化の影響 | `golden/ivox/` | `--release` と debug で実行 | 5 ファイルがバイト一致 | Rust 浮動小数点の意味論 | 性質 |

## 6. 実装順

- [x] 手順1: ワークスペースへ `rust/pointlio-ivox` を追加し、`point-lio-rust` の `--network none --user "$(id -u):$(id -g)"` とリポジトリ直下の `/ws/src/point_lio:rw` マウントで `cargo generate-lockfile --offline` を実行する。`golden.rs`・`bin/ivox_golden.rs`・`rust/run_ivox_golden.sh`(`POINTLIO_IVOX_COMPONENT`・`POINTLIO_IVOX_PROFILE=debug|release` 対応)の骨組みと仮実装(NaN / 0)で Red を確認する([実施記録](../records/ivox.md#手順-1-クレート骨組みcargolock部品ゴールデン-red))
- [x] 手順2: `tests/ivox_l1.rs` に L1 テストを先に書き、実装前に失敗することを確認して `agents/records/ivox.md` に記録する([records/ivox.md](../records/ivox.md))
- [x] 手順3: `types.rs`・`hash.rs`・`ivox.rs` を実装し、`POINTLIO_IVOX_COMPONENT=ivox_add_lru` / `ivox_knn` の部分照合と L1 を通して `agents/records/ivox.md` に記録する([records/ivox.md](../records/ivox.md))
- [x] 手順4: `transform.rs`・`map_ops.rs` を実装し、全 5 部品の L1 と部品ゴールデンを通して `agents/records/ivox.md` に記録する([records/ivox.md](../records/ivox.md))
- [x] 手順5: `bin/ivox_trace_replay.rs` と `rust/run_ivox_trace_replay.sh`(再現性メタデータ `source-diff.patch`・`source-SHA256SUMS`・`python-version.txt`・`stub.txt`・`omp-num-threads.txt` とリプレイ終了コード `replay-exit.txt` を出力)を実装し、開発用 2 本の B 完全トレース(S3c・S7 近傍・S8)および段階別リプレイ Red を検証する([実施記録](../records/ivox.md))
- [x] 手順6: debug/release バイト一致・`clippy -D warnings`・`fmt --check`・`unsafe` 件数確認を行い `agents/records/ivox.md` に記録する([records/ivox.md](../records/ivox.md))
- [x] 手順7: R3 差分レビュー、文書監査、実施記録の索引登録、主要コマンドの追記、ゲート下書きを判定前に完了した。人の判定後に監査の対応と確定作業を行った([完了ゲート](../../docs/gates/2026-12-29-ivox-complete.md)、[更新手順](../../docs/README.md#ゲートの手順) 6)。

実行時に未追跡の Rust ソースは `source-SHA256SUMS` にハッシュを記録する。`source-diff.patch` は作業ツリーとインデックスの差分を記録する。ソースを確定コミットから再現するには、そのコミットで照合を再実行する。

## 7. コミット前テスト実行

| 検証 | 実行場所 | コマンド | 前提条件 |
| --- | --- | --- | --- |
| 単体テスト(L1) | リポジトリ直下(Docker) | `rust/run.sh test --release --locked --offline` | `point-lio-rust` |
| 部品ゴールデン照合 | リポジトリ直下(Docker + ホスト `python3`) | `rust/run_ivox_golden.sh <リポジトリ外の新しい出力ディレクトリ>`。Red は `POINTLIO_IVOX_STUB=nan`(全 5 部品の実行で終了 2)、`zero`(終了 1)。`POINTLIO_IVOX_COMPONENT` の単体指定は[主要コマンド](../commands.md)参照 | `point-lio-rust`、ホスト `python3`、承認済み `golden/ivox/SHA256SUMS` 一致。[5 部品の形式と出所](../../golden/ivox/README.md) |
| 実トレース S3c・S7 近傍・S8 照合 | リポジトリ直下(Docker + ホスト `python3`) | `rust/run_ivox_trace_replay.sh <avia-quick-shack\|ouster-nc-quad-easy> <Bトレース出力ディレクトリ> <リポジトリ外の新しい出力ディレクトリ>`。Red は `POINTLIO_IVOX_REPLAY_STUB=s3c\|s7\|s8`(終了 1、指定段階のみ不一致) | `point-lio-rust`、ホスト `python3`、`~/data/slamrun-input/<ID>.plin`(SHA256 一致)、[主要コマンド](../commands.md)「トレースの取得(B)」の `full` モードで取った B 完全トレース(`mode=0, writer=0`) |
| debug / release 一致 | リポジトリ直下(Docker + ホスト) | `POINTLIO_IVOX_PROFILE=debug rust/run_ivox_golden.sh <debug出力>` と通常実行(`<release出力>`)をリポジトリ外の別ディレクトリへ出力し、`ivox_add_lru.bin`・`ivox_knn.bin`・`point_body_to_world.bin`・`s3c_init_map.bin`・`s8_map_incremental.bin` をファイルごとに `cmp` で比較 | `point-lio-rust`、ホスト `python3`、`golden/ivox/SHA256SUMS` 一致 |
| `unsafe` 件数確認 | リポジトリ直下(ホスト) | `rg -n 'unsafe' rust/pointlio-ivox/` で `unsafe_code = "deny"`・`#![deny(unsafe_code)]`・ドキュメントコメントだけが出ることを確認(実コードの `unsafe` 0 件・0 行) | — |
| clippy / fmt | リポジトリ直下(Docker) | `rust/run.sh clippy --release --locked --offline --all-targets -- -D warnings` / `rust/run.sh fmt --all -- --check` | `point-lio-rust` |

## 8. スコープ外

範囲外の経路・設定・台帳上の扱いは [ivox-definition.md](../../docs/ivox-definition.md) §1・§1.2 を正本とする。本プラン固有のスコープ外は次のとおり。

- 並列化・SIMD・データ構造変更(D の範囲)。

## 実装で決めたこと

- `rust/pointlio-ivox/Cargo.toml` に `[lints.rust] unsafe_code = "deny"` を設定し、全ソース・バイナリ・テストで `#![deny(unsafe_code)]` とした(`unsafe` 0 件・0 行)。
- `ivox::Ivox` は `Vec<CellNode>` + `free_list` + `HashMap<[i32; 3], usize>` によるインデックス管理の双方向リストで O(1) splice・退避を実現し、近傍セルキー計算には `checked_add` を使った。
- `ivox_golden.rs` の `POINTLIO_IVOX_STUB=nan` では、浮動小数点出力を持たない整数専用部品(`ivox_add_lru`・`s8_map_incremental`)に有効なゼロ形状レコードを出力し、全体実行でも `ivox_knn` の非有限値検査(終了 2、`non-finite f64 value (nan)`)へ到達させた。
- `ivox_trace_replay.rs` は `BufReader::with_capacity(8 MiB)` と `seek_relative` で対象外段階を高速スキップし、S7 OUT では Rust 側の `got.pids` を `frame_s7_near` に積んで S8 IN の `hash_near` で検証する。`POINTLIO_IVOX_REPLAY_STUB` はバイナリの `--stub s3c|s7|s8` に渡され、比較直前のローカル値だけを摂動して指定段階を不一致(終了 1)にする。
- 比較の仕様は [iVox の定義](../../docs/ivox-definition.md)、リプレイの比較式は [ivox_trace_replay.rs](../../rust/pointlio-ivox/src/bin/ivox_trace_replay.rs) を参照。

## 次の手順への引き継ぎ

- 推定器との結合で、S7 の平面フィット・残差・更新分岐と `h_model_output` への接続を確認する。イベントループとの結合で、連続フレームの `init_map` 状態遷移を確認する。
- 完了ゲートでの更新は [docs/README.md のゲートの手順](../../docs/README.md#ゲートの手順) 6 に従った。

## 完了時の記録

- `unsafe` は 0 件・0 行。部品ゴールデン 5 件と開発用 2 本の実トレース(S3c・S7 近傍・S8)は不一致 0 件。再現環境と実行結果は [実施記録](../records/ivox.md) を参照。
- 残る検証は [完了ゲート §6](../../docs/gates/2026-12-29-ivox-complete.md#6-台帳の滞留と持ち越した未検証事項) を参照。
