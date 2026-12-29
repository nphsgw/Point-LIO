# iVox の定義(IVox・pointBodyToWorld・S3c・S8)

状態: 承認済み(2026-12-29、着手ゲート [2026-12-29-ivox-start.md](gates/2026-12-29-ivox-start.md) 通過)

計画書 §6 の条件1(モード、座標系、単位、入出力、分岐、浮動小数点の演算形)のうち、iVox の範囲に関する仕様文書。モード・座標系(`W`/`I`/`L`)・状態の定義は [state-definition.md](state-definition.md) に従う。対象は B(`3b06a83`)の実装。前処理の定義([preprocess-definition.md](preprocess-definition.md))で委譲していた S3c(初期地図構築)と、地図本体(`IVox`)・座標変換(`pointBodyToWorld`)・S8(増分地図更新 `MapIncremental`)をここで定義する。

行番号は `dev` の `3b06a83` のもの。確認した範囲はソースの読み取り、固定イメージ(`point-lio-noetic:pinned`、GCC 9.4.0・Eigen 3.3.7)での混合型演算の実測、および `tests/ivox/ivox_tests.cpp` の L1 テスト。

## 1. 対象範囲と設定パラメータ

| 部品 / 段階 | C++ の対象 | 内容 |
| --- | --- | --- |
| `IVox` 挿入・LRU | `IVox::AddPoints`・`Pos2Grid`・`GenerateNearbyGrids`(`include/ivox/ivox3d.h` 39〜68・246〜270・289〜319 行)、`IVoxNode::InsertPoint`(`include/ivox/ivox3d_node.hpp` 129〜133 行)、`hash_vec<3>`(`include/ivox/eigen_types.h` 79〜87 行) | 3 次元疎ボクセル地図への点挿入、`next_pid_` 付与、LRU 順序管理、容量到達時の退避、地図要約ハッシュ `hash_map`(`src/trace.h` 98〜108 行) |
| `IVox` 近傍探索 | `IVox::GetClosestPoint` 多点版(`include/ivox/ivox3d.h` 151〜239 行)、`IVoxNode::KNNPointByCondition`・`distance2`・`DistPoint`(`include/ivox/ivox3d_node.hpp` 12〜16・111〜127・150〜217 行) | 近傍セル走査、`distance2` 計算、`max_range` フィルタ、`(dist, pid)` 全順序による上位 `K` 点＋次候補 `next`＋範囲外最小距離 `outside_min` の取得 |
| `pointBodyToWorld` | `pointBodyToWorld`(`src/Estimator.cpp` 410〜442 行) | 範囲内モード(`use_imu_as_input: false`, `extrinsic_est_en: false`)における座標変換(`L → I → W`) |
| S3c | `init_map_frame`(`src/laserMapping.cpp` 525〜549 行、呼出・記録 834〜849 行) | `feats_undistort` の世界座標変換、`init_feats_world` へのフレーム横断蓄積、`init_map_size` 到達時の初期地図構築(`AddPoints`)と蓄積リセット |
| S8 | `MapIncremental`(`src/laserMapping.cpp` 123〜157 行、呼出・記録 1296〜1315 行) | `feats_down_world` と `Nearest_Points` からの挿入判定(`filter_size_map_min` ボクセル中心距離)、`AddPoints` による増分地図更新 |

S7 の LiDAR 観測モデル(`esti_plane`・残差・Jacobian・EKF 更新)は推定器の範囲、S8 の呼び出し条件(`feats_down_size > 4`)とフレーム制御はイベントループの範囲に置く。

### 1.1 正準設定(`eval/config/canonical/`)

| 設定 | `avia-quick-shack` | `ouster-nc-quad-easy` | 備考 |
| --- | --- | --- | --- |
| `mapping/ivox_grid_resolution` (`options_.resolution_`) | `2.0` (`f32`, m) | `2.0` (`f32`, m) | コンストラクタ既定 `0.2f` |
| `ivox_nearby_type` (`options_.nearby_type_`) | `6` (`NEARBY6`) | `6` (`NEARBY6`) | `0`: `CENTER`, `6`: `NEARBY6`, `18`: `NEARBY18`, `26`: `NEARBY26`, その他: `NEARBY18`(`src/parameters.cpp` 133〜145 行) |
| `options_.capacity_` | 1,000,000 (`usize`) | 1,000,000 (`usize`) | YAML パラメータなし。既定固定(`include/ivox/ivox3d.h` 58 行) |
| `init_map_size` | `10` (`int`) | `10` (`int`) | `src/parameters.cpp` 79 行の既定は `100`、正準 YAML は両方 `10` |
| `filter_size_map` (`filter_size_map_min`) | `0.4` (`f64`, m) | `0.5` (`f64`, m) | `MapIncremental` で使用 |
| `NUM_MATCH_POINTS` (`max_num`) | `5` | `5` | `include/common_lib.h` 82 行 |
| `max_range` (`GetClosestPoint` 既定) | `5.0` (`f64`, m) | `5.0` (`f64`, m) | `src/Estimator.cpp` 258・266 行 |
| `mapping/extrinsic_R` (`Lidar_R_wrt_IMU`) | `I` (単位行列) | `I` (単位行列) | `f64` 3×3 行列(YAML は行優先 9 要素、`src/laserMapping.cpp` 324〜325 行) |
| `mapping/extrinsic_T` (`Lidar_T_wrt_IMU`) | `[0.04165, 0.02326, -0.0284]` | `[0.0, 0.0, 0.0]` | `f64` 3 ベクトル(m) |
| `mapping/extrinsic_est_en` | `false` | `false` | `pointBodyToWorld` は固定外部パラメータ `Lidar_R_wrt_IMU`・`Lidar_T_wrt_IMU` を使用 |
| `use_imu_as_input` | `false` | `false` | `kf_output.x_` を使用 |

### 1.2 範囲外の経路

次は本範囲の対象外とする。

- `IVoxNodePhc`(`IVOX_NODE_TYPE_PHC`。台帳 BL-012 により対象外でビルド不可)
- `GetClosestPoint` 単点版(`include/ivox/ivox3d.h` 126〜149 行)・点群版(272〜287 行)、`Pos2Grid_`(321〜324 行)、`StatGridPoints`(326〜341 行)、`less_vec<3>`(`include/ivox/eigen_types.h` 63〜65 行、台帳 [BL-028](bug-ledger.md))
- `publish_init_map`(`src/laserMapping.cpp` 159〜170 行。ROS `/Laser_map` 経路のみ、台帳 [BL-026](bug-ledger.md))
- `extrinsic_est_en: true`、`use_imu_as_input: true`
- 並列化・SIMD・データ構造変更(D の範囲)

## 2. `IVox` のデータ構造と座標・ハッシュ

### 2.1 `Options` と `Pos2Grid`

- コンストラクタ(`include/ivox/ivox3d.h` 65〜68 行):
  `options_.inv_resolution_ = 1.0 / options_.resolution_;`
  右辺は `f64` の `1.0 / double(resolution_)` で計算し、結果を `f32` に丸めて `inv_resolution_` に格納する。
- `Pos2Grid(pt)`(`include/ivox/ivox3d.h` 316〜319 行):
  `key[c] = int32(std::floor(pt[c] * inv_resolution_))` (`c = 0, 1, 2`)。
  `f32` 乗算 → `f32` の `std::floor` → `i32` キャストの順。

### 2.2 近傍オフセット列 `GenerateNearbyGrids`

`include/ivox/ivox3d.h` 246〜270 行の列順:

- `CENTER` (1 セル): `(0,0,0)`
- `NEARBY6` (7 セル): `(0,0,0)`, `(-1,0,0)`, `(1,0,0)`, `(0,1,0)`, `(0,-1,0)`, `(0,0,-1)`, `(0,0,1)`
- `NEARBY18` (19 セル): `NEARBY6` に続けて `(1,1,0)`, `(-1,1,0)`, `(1,-1,0)`, `(-1,-1,0)`, `(1,0,1)`, `(-1,0,1)`, `(1,0,-1)`, `(-1,0,-1)`, `(0,1,1)`, `(0,-1,1)`, `(0,1,-1)`, `(0,-1,-1)`
- `NEARBY26` (27 セル): `NEARBY18` に続けて `(1,1,1)`, `(-1,1,1)`, `(1,-1,1)`, `(1,1,-1)`, `(-1,-1,1)`, `(-1,1,-1)`, `(1,-1,-1)`, `(-1,-1,-1)`

BL-012 により近傍結果は `(dist, pid)` 全順序で決まるため、セル参照順自体は結果に影響しない(ただし `nearby_grids_` の集合は完全一致させる)。

### 2.3 セルキーのハッシュ(`hash_vec<3>`)

台帳 BL-018(`c4db749`)により符号付き乗算の UB を解消済み。C++ のバケット配置は `IVox` の出力(挿入・退避・近傍探索・`hash_map`)に影響しない(LRU は双方向リスト `grids_cache_` の挿入・参照順のみで決まり、キー比較は等価比較で行う)。C では標準的な決定的ハッシュまたは同式のハッシュ関数を使ってよい。

### 2.4 点の表現

範囲内の `IVox`・S3c・S8・トレース `PW` が保持・参照するのは `(x, y, z, intensity)` の 4 つの `f32` のみ。`curvature` と法線は `pointBodyToWorld` が書き込まず、近傍探索・増分挿入でも参照されない(台帳 BL-021)。

## 3. `AddPoints` と LRU・退避・地図要約ハッシュ

`include/ivox/ivox3d.h` 289〜314 行、`src/trace.h` 98〜108 行:

1. `points_to_add` の各点 `p` を先頭から順に処理する。
2. `key = Pos2Grid(p.x, p.y, p.z)` を求める。
3. **`key` が存在しない場合**:
   - 新規セル `{key, Node}` を `grids_cache_` の**先頭**(`push_front`)に追加し、`grids_map_` に登録する。
   - そのセルの末尾に `(p, next_pid_)` を追加し、`next_pid_` を 1 増やす(`uint32_t`)。
   - **`grids_map_.size() >= options_.capacity_` なら退避**(`>` ではなく `>=` である点に注意。したがって `capacity_ >= 1` に対する最大保持セル数は `capacity_ - 1`、`capacity_ <= 1` では挿入直後にそのセル自身が退避され常に 0 セルとなる):
     - `grids_cache_.back()` の `(key, node.Size())` を `evicted` に追記する。
     - `grids_map_` からその `key` を削除し、`grids_cache_.pop_back()` する。
4. **`key` がすでに存在する場合**:
   - 既存セルの末尾に `(p, next_pid_)` を追加し、`next_pid_` を 1 増やす。
   - そのセルを `grids_cache_` の**先頭**へ移動する(`splice(begin, ...)`、LRU 更新)。
   - 既存セルへの挿入では `grids_map_.size()` が増えないため退避は起きない。
5. **PID 上限検査**(トレース時、`src/trace.h` 155 行・`src/trace.cpp` 185〜188 行): `count > uint64_t(NONE) - next_pid_`(同値: `uint64_t(next_pid_) + count > NONE (0xFFFFFFFF)`、割り当てられる最大 `pid` が `NONE` に達するとき)なら範囲外停止(`RangeError`)。
6. **地図要約ハッシュ `hash_map`**(`src/trace.h` 98〜108 行):
   - `grids_cache_` を先頭(最新)から末尾(最古)へ順に走査する。
   - 各セルについて `key[0]: i32`, `key[1]: i32`, `key[2]: i32`, `node.Size(): u32` をリトルエンディアンで追記し、続けて `node.pids()` の各 `pid: u32` を挿入順に追記する。
   - 得られたバイト列全体の `xxHash64`(seed = 0)を返す。

## 4. `GetClosestPoint` (多点版)

`include/ivox/ivox3d.h` 151〜239 行、`include/ivox/ivox3d_node.hpp` 12〜16・111〜127・150〜217 行:

1. 出力の `pids`・`distances` をクリアし、`outside_min` を `+∞`、`next` を空(`node = nullptr`)で初期化する。
2. `key = Pos2Grid(pt.x, pt.y, pt.z)` を求める。
3. 各 `delta ∈ nearby_grids_` について `dkey = key + delta` を検索し、セルが存在すればセル内の全点 `q` を走査する:
   - `distance2(q, pt)`(単位 m²、`tests/ivox/ivox_tests.cpp` の `Distance2IsRightAssociativeBitExact` で固定イメージ実測検証):
     `d = (q.x - pt.x, q.y - pt.y, q.z - pt.z)` (`f32` 3 成分)、
     `dist = double(d.x * d.x + (d.y * d.y + d.z * d.z))` (**右結合**の `f32` 2 乗和を `f64` へ昇格)。
   - `dist < max_range * max_range`(`f64` の厳密 `<`)なら候補 `(dist, pid, q)` に追加する。
   - そうでなく `dist >= max_range * max_range && dist < outside_min` なら `outside_min = dist` とする(`NaN` は両方の比較が偽になり無視される)。
   - ノード単位で候補が `max_num + 1` を超えた場合は `(dist, pid)` 昇順で上位 `max_num + 1` 件を残す(BL-012)。
4. 候補が空なら `closest_pt.clear()` して `false` を返す(台帳 BL-010)。
5. 全セルの候補を `(dist, pid)` の辞書順(全順序、`dist < rhs.dist || (dist == rhs.dist && pid < rhs.pid)`)で並べ、上位 `max_num + 1` 件に絞る(BL-012):
   - 候補数が `max_num` を超える場合、添字 `max_num`(0 起点で `K + 1` 番目)を `next` に設定し、候補を先頭 `max_num` 件に切り詰める。
6. 先頭 `max_num` 件の点・`pid`・`dist` を順に出力へ詰め、`!closest_pt.empty()` を返す。
   - なお `max_num <= 0` は範囲外(正準は常に `NUM_MATCH_POINTS = 5`)。

## 5. `pointBodyToWorld` と S3c (`init_map_frame`)

### 5.1 `pointBodyToWorld` (`src/Estimator.cpp` 410〜442 行)

範囲内(`use_imu_as_input: false`, `extrinsic_est_en: false`)。座標変換の向きは `L → I → W`(単位 m、[state-definition.md](state-definition.md)):

1. `p_body = (double(pi.x), double(pi.y), double(pi.z))` (`f32 → f64`)
2. `p_imu = Lidar_R_wrt_IMU * p_body + Lidar_T_wrt_IMU` (`f64` 3×3 行列ベクトル積＋ベクトル和)
3. `p_global = kf_output.x_.rot * p_imu + kf_output.x_.pos` (`f64`)
   - GCC 9.4.0・Eigen 3.3.7 V0 で内側・外側の両 3×3 積とも `tests/ivox/ivox_tests.cpp` の `PointBodyToWorldF64PrecisionAndRowAssociationBitExact` で実測確認済み: 行 0・1 は左結合 `(r0*x + r1*y) + r2*z`、**行 2 は右結合 `r0*x + (r1*y + r2*z)`**(`rust/pointlio-math/src/linalg.rs` の `mul_vec3` と同じ積和順)。
4. `po.x = float(p_global[0])`, `po.y = float(p_global[1])`, `po.z = float(p_global[2])`, `po.intensity = pi.intensity`

### 5.2 S3c (`init_map_frame`, `src/laserMapping.cpp` 525〜549 行)

1. 入力点群 `feats_undistort`(ダウンサンプル前)の全点を `pointBodyToWorld` で変換し、フレームの世界座標点列 `feats_down_world` を作る。
2. 変換後の全点を、フレーム横断の蓄積バッファ `init_feats_world` 末尾へ追記する。
3. `init_feats_world.size() < init_map_size` なら `init_map = false` として終了する(`AddPoints` は呼ばない)。
4. `init_feats_world.size() >= init_map_size` なら:
   - `ivox_->AddPoints(init_feats_world->points, evicted)` を呼ぶ。
   - `init_feats_world` を空にリセットし、`init_map = true` とする。

## 6. S8 (`MapIncremental`)

`src/laserMapping.cpp` 123〜157 行。呼出側の前提条件は `feats_down_size > 4`(1297・1312 行)。

1. `feats_down_world` の各点 `i = 0 .. cur_pts - 1` について:
   - `Nearest_Points[i]` が空なら無条件に `points_to_add` へ追加し、`inserted` へ `i` を記録する。
   - `Nearest_Points[i]` が非空なら:
     - 混合型演算の仕様(GCC 9.4.0・Eigen 3.3.7 で実測確認済み):
       `fs = float(filter_size_map_min)` とし、各軸 `c = 0, 1, 2` について
       `center[c] = (floorf(point_world[c] / fs) + 0.5f) * fs`
       (**`f32` の実除算**。`f64` 除算や逆数乗算ではない)。
     - `need_add = true` とし、`Nearest_Points[i]` の各近傍点 `q` について順に:
       - `dis[c] = q[c] - center[c]` (`f32`)
       - `fabs(double(dis[0])) < 0.5 * filter_size_map_min && fabs(double(dis[1])) < 0.5 * filter_size_map_min && fabs(double(dis[2])) < 0.5 * filter_size_map_min` (`f64` 厳密 `<`、`==` は外とみなす)が真なら `need_add = false; break;`。
     - `need_add` が真なら `points_to_add` へ `point_world` を追加し、`inserted` へ `i` を記録する。
2. `ivox_->AddPoints(points_to_add, evicted)` を 1 回呼ぶ(`points_to_add` が空のときは `next_pid_`・地図・`evicted` は変化しない)。

## 7. 関連するバグ台帳の項目

状態・決定・修正コミットの正本は [bug-ledger.md](bug-ledger.md)。

| 台帳 ID | 本範囲での技術上の扱い |
| --- | --- |
| [BL-010](bug-ledger.md) | `GetClosestPoint` で候補 0 件のとき出力を空にして `false` を返す |
| [BL-012](bug-ledger.md) | `(dist, pid)` 全順序で上位 `K` 点と次候補 `next` を返す(`IVoxNodePhc` は範囲外) |
| [BL-018](bug-ledger.md) | `hash_vec<3>` の符号付き乗算 UB 対策(C はバケット順非依存) |
| [BL-028](bug-ledger.md) | `less_vec<3>` は未使用のため範囲外 |
| [BL-021](bug-ledger.md) | `pointBodyToWorld`・`IVox`・S3c・S8 は `(x, y, z, intensity)` のみ使用 |
| [BL-026](bug-ledger.md) | `publish_init_map` は ROS `/Laser_map` 経路のみのため範囲外 |
