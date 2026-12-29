# プラン: iVox(IVox・pointBodyToWorld・S3c・S8)

状態: 草案(着手ゲート [2026-12-29-ivox-start.md](../../docs/gates/2026-12-29-ivox-start.md) の承認待ち)
元資料: [計画書](../../docs/rust-reimplementation-verification-plan.md) §6・フェーズ3、[iVox の定義](../../docs/ivox-definition.md)、[iVox の基準](../../docs/ivox-tolerance-proposal.md)、[状態の定義](../../docs/state-definition.md)、[内部トレースの仕様](../../docs/trace-format.md)、[台帳](../../docs/bug-ledger.md) BL-010・BL-012・BL-018・BL-021・BL-026・BL-028

## 1. 概要

iVox 地図本体(`IVox<3, DEFAULT>`)、座標変換(`pointBodyToWorld`)、初期地図構築(S3c `init_map_frame`)、増分地図更新(S8 `MapIncremental`)を Rust クレート `rust/pointlio-ivox` へ移し、部品ゴールデン出力(`golden/ivox/`、承認後に正式書き出し)および開発用 2 本の B 完全トレース(S3c・S7 近傍探索・S8)の双方で事前登録の基準内に一致させる。

完了すると、計画書 §6 の移す順で 3 番目の範囲が完了し、次の推定器・イベントループがそのまま使える疎ボクセル地図・近傍探索・地図更新の型と処理が揃う。

## 2. 背景

- 最初の 2 範囲「数学と状態の表現」([math-state.md](math-state.md))および「前処理」([preprocess.md](preprocess.md))は完了済み(`rust/pointlio-math`・`rust/pointlio-preprocess`)。
- B 側へのトレース実装([trace-b.md](trace-b.md))は手順 17 まで完了し、開発用 2 本の完全トレース取得・再実行の道具が揃っている。
- iVox に関わる B の修正(BL-010 `fff663e`・BL-012 `86911cb`・BL-018 `c4db749`)は反映済み、BL-028 は分類済み保留。残る仮説 2 件(BL-021 仕様固定案、BL-026 範囲外保留案)、`(a, r)` の付録登録、`golden/ivox/` の正式書き出し、および本プランの承認は、着手ゲート [2026-12-29-ivox-start.md](../../docs/gates/2026-12-29-ivox-start.md) で人の判定を待つ。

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
| `IVox::IVox(Options)` / `Pos2Grid`(`include/ivox/ivox3d.h` 63〜66・320〜323 行) | `ivox::Ivox::new`, `pos2grid` | `inv_resolution = (1.0_f64 / (resolution as f64)) as f32`。`pos2grid` は `(pt * inv_resolution).floor() as i32` |
| `IVox::AddPoints`(`include/ivox/ivox3d.h` 282〜318 行) | `ivox::Ivox::add_points` | セル構造はインデックス管理の双方向リスト + `HashMap<[i32; 3], usize>`(`unsafe` 0 行で O(1) splice・退避を実現)。退避条件は `len >= capacity`(最大保持 `capacity - 1`、`capacity == 1` は即時退避)。既存セル再アクセス時は先頭へ移動 |
| `IVox::GetClosestPoint`・`KNNPointByCondition`・`distance2`(`include/ivox/ivox3d.h` 145〜226 行、`include/ivox/ivox3d_node.hpp` 12〜16・109〜211 行) | `ivox::Ivox::get_closest_point` | `distance2` は `f32` 差の**右結合** 2 乗和(`dx*dx + (dy*dy + dz*dz)`)を `f64` 昇格。`dist < max_range * max_range`(厳密 `<`)で候補追加、範囲外は `outside_min` 更新。`(dist, pid)` 辞書順で上位 `K` 点＋次候補 `next`(BL-012)。候補 0 件時は空出力・`false`(BL-010) |
| `trace::hash_map`(`src/trace.h` 98〜109 行) | `hash::hash_map` | LRU 先頭→末尾の順に `CELL(key[0..3]: i32, count: u32)` + `pids: u32[]` をリトルエンディアンで `xxHash64`(seed = 0) |
| `pointBodyToWorld`(`src/Estimator.cpp` 410〜442 行) | `transform::point_body_to_world` | `extrinsic_est_en: false`・`use_imu_as_input: false`。`pointlio-math::Mat3::mul_vec` と同じ Eigen 3.3.7 V0 積和順(`f64`、行 0・1 左結合・行 2 右結合)で計算し `f32` へ丸め、`intensity` コピー(BL-021: `curvature`/法線は持たない) |
| `init_map_frame`(`src/laserMapping.cpp` 525〜549 行) | `map_ops::InitMapAccumulator` | `feats_undistort` を `point_body_to_world` で変換して蓄積、`len >= init_map_size` で `add_points`・蓄積クリア・`created = true`(クリア後はそのまま再蓄積可能) |
| `MapIncremental`(`src/laserMapping.cpp` 123〜157 行) | `map_ops::map_incremental` | `fs = filter_size_map_min as f32`、`center[c] = ((pw[c] / fs).floor() + 0.5_f32) * fs`(**`f32` 実除算**)、`(near[c] - center[c]) as f64` の絶対値が全軸で `< 0.5 * filter_size_map_min`(厳密 `<`)なら抑制 |

### 3.3 ビルドと実行環境

- 既存の Docker イメージ `point-lio-rust`(`point-lio-noetic:pinned` 派生、Rust 1.99.0、glibc 2.31)を使う。
- `RUSTFLAGS`・`target-cpu`・`mul_add` は使わない。`rust/run.sh` は `--network none`・`--locked --offline`。
- 照合器はホストの `python3` で既存の `tests/ivox/compare_ivox_golden.py` と `tests/trace/trace_format.py`(ヘッダ検証)を流用する(Rust 側に新しい照合器を作らない)。

### 3.4 要確認事項

- `ivox_trace_replay` の S3c・S7 近傍・S8 検証方式: 開発用 2 本の B 完全トレース(`PLTRACE\0` v6)をストリーミング走査し、正準 YAML(`eval/config/canonical/<ID>.yaml`、ヘッダの `config_sha256` と照合)から `resolution`・`nearby_type`・`init_map_size`・`filter_size_map`・`extrinsic_R/T` を読み込む。
  - **S3c**: S3c IN の状態・点群から `InitMapAccumulator` を実行し、S3c OUT の世界座標点・`created`・`first_pid`・`inserted`・`evicted`・`hash_map` と完全一致検証する。挿入した点ごとに `pid -> Point4` テーブルを維持する。
  - **S7 近傍**: 各 S7 点の探索点 `PQ`(B の予測後世界座標点)で `get_closest_point` を実行し、S7 OUT の `pids`・`has_next`・`has_outside` と完全一致検証する(単段比較であり推定器誤差は入らない)。フレーム内の各点の `PW`(S7 OUT の世界座標点)と `pids` を記録しておく。
  - **S8**: S8 IN は `feats_down_world` ハッシュと `Nearest_Points` `pids` ハッシュのみを持つため、直前フレームの S7 OUT から集めた `feats_down_world` と `pid -> Point4` テーブルから復元した `Nearest_Points` のハッシュが S8 IN の 2 ハッシュと一致することを検証したうえで `map_incremental` を実行し、S8 OUT の `inserted`・`first_pid`・`evicted`・`hash_map` と完全一致検証する(追加された点も `pid -> Point4` テーブルへ登録する)。

## 4. テスト影響範囲

- 既存の C++ ソース(`src/`・`include/`)、`golden/math/`、`golden/preprocess/`、`rust/pointlio-math/`、`rust/pointlio-preprocess/` は変更しない。
- 追加先: `rust/pointlio-ivox/`、`rust/Cargo.toml`(ワークスペースメンバー追加)、`rust/Cargo.lock`、`rust/run_ivox_golden.sh`、`rust/run_ivox_trace_replay.sh`。

## 5. 新規テストケース

期待値の出典はすべて B(`ivox_golden` / 開発用 2 本の完全トレース)および [ivox-definition.md](../../docs/ivox-definition.md)。

| 台帳 ID／要件 | 前提・入力 | 操作 | 期待結果と許容誤差 | 出典 | 種別 |
| --- | --- | --- | --- | --- | --- |
| L2 部品ゴールデン(5 部品) | 承認後の `golden/ivox/`(`SHA256SUMS` 一致) | `ivox_golden` 実行 → `compare_ivox_golden.py` | 終了 0。全 5 部品が完全一致／ビット一致(`0 differ`) | B のゴールデン出力 | 結合 |
| Red の確認 | 同上 | 仮実装(NaN / 0 返し)で同コマンド | NaN で終了 2、0 で終了 1 かつ全 5 部品が `FAIL` | 照合器の契約 | 結合 |
| L2 実トレース(S3c・S7 近傍・S8) | 開発用 2 本(`avia-quick-shack` / `ouster-nc-quad-easy`)の B 完全トレース | `ivox_trace_replay` で S3c・S7 近傍・S8 を再実行 | 全フレーム・全 S7 点で S3c(`world`, `created`, `first_pid`, `inserted`, `evicted`, `hash_map`)、S7(`pids`, `has_next`, `has_outside`)、S8(`inserted`, `first_pid`, `evicted`, `hash_map`)が完全一致(不一致 0 件) | B 完全トレース | 結合 |
| BL-010 退行防止 | 候補 0 件のクエリ | `Ivox::get_closest_point` | `found == false`、`near.is_empty()` | `ivox_tests.cpp` / BL-010 | 単体 |
| BL-012 退行防止 | 格子上同距離タイ・単一セル `K+2` 点・4 種 `NearbyType` | `Ivox::get_closest_point` | 総当たりと `(dist, pid)` 順および `next`・`outside_min` が完全一致 | `ivox_tests.cpp` / BL-012 | 単体・性質 |
| LRU・退避境界 | `capacity = 1, 3`・既存セル再アクセス | `Ivox::add_points` | `>= capacity` 退避、再アクセスセルが先頭移動、`hash_map` 一致 | `ivox_tests.cpp` | 単体 |
| S8 混合型演算・境界 | `filter_size_map_min = 0.4, 1.0`・`|dis| == 0.5*filter` | `map_incremental` | `f32` 実除算 `center` と厳密 `<` で B と一致 | `ivox_tests.cpp` | 単体 |
| 最適化の影響 | `golden/ivox/` | `--release` と debug で実行 | 5 ファイルがバイト一致 | Rust 浮動小数点の意味論 | 性質 |

## 6. 実装順

- [ ] 手順1: ワークスペースへ `rust/pointlio-ivox` を追加し、`golden.rs`・`bin/ivox_golden.rs`・`rust/run_ivox_golden.sh` の骨組みと仮実装(NaN / 0)で Red を確認する
- [ ] 手順2: `tests/ivox_l1.rs` に L1 テストを先に書き、実装前に失敗することを確認する
- [ ] 手順3: `types.rs`・`hash.rs`・`ivox.rs` を実装し、`ivox_add_lru`・`ivox_knn` の L1 と部品ゴールデンを通す
- [ ] 手順4: `transform.rs`・`map_ops.rs` を実装し、`point_body_to_world`・`s3c_init_map`・`s8_map_incremental` の L1 と部品ゴールデンを通す
- [ ] 手順5: `bin/ivox_trace_replay.rs` と `rust/run_ivox_trace_replay.sh`(再現性メタデータ `source-diff.patch`・`source-SHA256SUMS`・`python-version.txt`・`stub.txt`・`omp-num-threads.txt` を含む)を実装し、開発用 2 本の B 完全トレース(S3c・S7 近傍・S8)および段階別リプレイ Red を検証する
- [ ] 手順6: debug/release バイト一致・`clippy -D warnings`・`fmt --check`・`unsafe` 件数確認を行う
- [ ] 手順7: 別セッションで差分レビューを行い、完了のゲートを開いて `docs/README.md` を更新する

## 7. コミット前テスト実行

| 検証 | 実行場所 | コマンド | 前提条件 |
| --- | --- | --- | --- |
| 単体テスト(L1) | リポジトリ直下(Docker) | `rust/run.sh test --release --locked --offline` | `point-lio-rust` |
| 部品ゴールデン照合 | リポジトリ直下(Docker + ホスト `python3`) | `rust/run_ivox_golden.sh <リポジトリ外の新しい出力ディレクトリ>`(Red: `POINTLIO_IVOX_STUB=nan\|zero`) | 承認済み `golden/ivox/SHA256SUMS` 一致 |
| 実トレース S3c・S7 近傍・S8 照合 | リポジトリ直下(Docker + ホスト `python3`) | `rust/run_ivox_trace_replay.sh <avia-quick-shack\|ouster-nc-quad-easy> <Bトレース出力先> <リポジトリ外の新しい出力ディレクトリ>`(Red: `POINTLIO_IVOX_REPLAY_STUB=s3c\|s7\|s8`) | [AGENTS.md](../../AGENTS.md)「トレースの取得(B)」の `full` モードで取った B 完全トレース(`mode=0, writer=0`) |
| debug / release 一致 | リポジトリ直下(Docker + ホスト) | `rust/run.sh run --locked --offline --bin ivox_golden -- golden/ivox <debug出力>` と `--release` 出力を 5 ファイル `cmp` 比較 | `point-lio-rust`、`golden/ivox/` |
| `unsafe` 件数確認 | リポジトリ直下(ホスト) | `grep -rn 'unsafe' rust/pointlio-ivox/`(`#![deny(unsafe_code)]` のみであることを確認) | — |
| clippy / fmt | リポジトリ直下(Docker) | `rust/run.sh clippy --release --locked --offline --all-targets -- -D warnings` / `rust/run.sh fmt --all -- --check` | `point-lio-rust` |

## 8. スコープ外

- `IVoxNodePhc`(PHC モード、BL-012 対象外)。
- `GetClosestPoint` 単点版・点群版、`Pos2Grid_`、`StatGridPoints`、`less_vec`(BL-028 保留)。
- `publish_init_map` の ROS パブリッシュ(BL-026 保留案)。
- S7 の LiDAR 観測モデル(`esti_plane`・残差・Jacobian・EKF 更新)→ 推定器の範囲。
- S8 呼び出し条件(`feats_down_size > 4`)とフレーム制御 → イベントループの範囲。
- `extrinsic_est_en: true`、`use_imu_as_input: true`。
- 並列化・SIMD・データ構造変更(D の範囲)。

## 実装で決めたこと

(実装開始後に手順ごとに追記する。)

## 次の手順への引き継ぎ

(着手ゲート通過後に手順 1 から着手する。)

## 完了時に記録するもの

- `unsafe` の箇所数と行数
- 部品ゴールデン 5 件・開発用 2 本実トレース(S3c・S7 近傍・S8)の照合結果
- 再現環境(`point-lio-rust`・`point-lio-noetic:pinned`・`rustc`・CPU・`Cargo.lock`)
- 未検証の範囲
