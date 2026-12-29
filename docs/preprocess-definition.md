# 前処理の定義(S2a・S2b・S3a・S3b)

計画書 §6 の条件1(モード、単位、入出力、分岐、浮動小数点の演算形)のうち、前処理の範囲に関する仕様文書。対象は B(`8b49a38`)の実装。点の時刻と単位([state-definition.md](state-definition.md) 第3節が委譲していた箇所)もここで定義する。

行番号は `dev` の `8b49a38` のもの。確認した範囲はソースの読み取り、既存の `check_trace_sources.py` による開発用2本との照合、および `tests/preprocess/preprocess_tests.cpp` の L1 テスト。

## 1. 対象範囲と設定パラメータ

| 段階 | C++ の対象 | 内容 |
| --- | --- | --- |
| S2a | `Preprocess::process`(`src/preprocess.cpp` 47〜92 行)、`avia_handler`(316〜362 行)、`oust64_handler`(364〜405 行) | LiDAR メッセージ(PLIN の `CustomMsg`・`PointCloud2` のデコードを含む)から点群 `pl_surf` と元の添字 `source_indices` を生成する |
| S2b | `downsample_frame`(`src/laserMapping.cpp` 463〜484 行)、`StableVoxelGrid`・`sort_by_time`・`sort_by_time_and_remap`(`src/point_order.h`)、`time_compressing`(`include/common_lib.h` 140〜165 行) | ダウンサンプル、安定時刻ソート、時刻グループ分割 `time_seq` |
| S3a | `ImuProcess::Process`・`IMU_init`(`src/IMU_Processing.cpp` 86〜162 行) | IMU の初期化平均(`mean_acc`・`mean_gyr`)、`init_iter_num`、`imu_need_init_`、`after_imu_init_` の更新 |
| S3b | `init_attitude`(`src/laserMapping.cpp` 486〜503 行)、`ImuProcess::Set_init`(`src/IMU_Processing.cpp` 49〜84 行) | 重力整列による初期姿勢 `rot` と初期加速度 `acc` |

S1a・S1b(受信・同期)はイベントループの範囲、S3c(初期地図)は iVox の範囲に置く。

### 1.1 正準設定(`eval/config/canonical/`)

| 設定 | `avia-quick-shack` | `ouster-nc-quad-easy` | 備考 |
| --- | --- | --- | --- |
| `preprocess/lidar_type` | `1`(AVIA) | `3`(OUST64) | |
| `preprocess/scan_line`(`N_SCANS`) | `6` | `128` | `avia_handler` のみ参照 |
| `preprocess/timestamp_unit`(`time_unit`) | `1`(MS) | `3`(NS) | `avia_handler` は参照しない(2節) |
| `preprocess/blind` | `0.5` | `4.0` | `double`(m) |
| `point_filter_num` | `1` | `4` | `int` |
| `filter_size_surf`(`filter_size_surf_min`) | `0.5` | `0.5` | `downSizeFilterSurf` の leaf size は `f32` で渡す(`src/laserMapping.cpp` 333 行) |
| `space_down_sample` | `true` | `true` | |
| `mapping/imu_en` | `true` | `true` | |
| `mapping/extrinsic_est_en` | `false` | `false` | |
| `mapping/gravity` | `[0.0, 0.0, -9.81]` | `[0.0, 0.0, -9.81]` | `p_imu->gravity_` と `G_m_s2`(ノルム 9.81) |

- **`p_pre->det_range`**: `Preprocess::Preprocess()`(`src/preprocess.cpp` 11 行)で `1000.0`(`double`)に初期化され、`readParameters`(`src/parameters.cpp`)からは上書きされない。`mapping/det_range` は別変数 `DET_RANGE`(`src/parameters.cpp` 22・96 行)に読まれるだけで、前処理では参照しない。

### 1.2 範囲外の経路

次は本範囲の対象外とする。

- `cut_frame: true` / `cut_frame_init: true`、`con_frame: true`
- `space_down_sample: false`、`imu_en: false`、`extrinsic_est_en: true`
- `VELO16`、`HESAIxt32`
- `PointCloud2` の `is_bigendian: true`(PCL がバイトスワップしないため。`tests/trace/check_trace_sources.py`)

## 2. 点の時刻と単位

出力 `PointType::curvature` の単位は **ms(`f32`)**。

- **Avia**(`src/preprocess.cpp` 348 行): `timestamp_unit` を参照せず、常に
  `float(msg->points[i].offset_time) / 1000000.0f`
  (`offset_time` は `uint32_t`、ns → ms)。
- **Ouster**(`src/preprocess.cpp` 55〜72・397 行): `time_unit` から `time_unit_scale`(`f32`)を決め、`float(pl_orig.points[i].t) * time_unit_scale` とする。
  - `SEC (0)`: `1e3f`
  - `MS (1)`: `1.f`
  - `US (2)`: `1e-3f`
  - `NS (3)`: `1e-6f`(正準 Ouster)
  - その他: `1.f`

## 3. S2a: 受信時の点群前処理

### 3.1 Avia(`avia_handler`, `src/preprocess.cpp` 316〜362 行)

入力: `livox_ros_driver/CustomMsg`(`point_num`, `points[]` の `offset_time: u32, x: f32, y: f32, z: f32, reflectivity: u8, tag: u8, line: u8`)。

1. `pl_surf`・`pl_corn`・`pl_full` と `source_indices` をクリアし、`pl_full.resize(plsize)`(`plsize = msg->point_num`)で既定値の `PointXYZINormal`(x = y = z = 0)を確保する。
2. ループは **`i = 1` から `plsize - 1`**(`i = 0` は必ず捨てる。台帳 BL-020)。
   - `plsize > msg->points.size()` は範囲外の読み出しになる(台帳 BL-022。C では入力契約違反として範囲外エラーで停止する。[preprocess.md](../agents/plans/preprocess.md) §3.2)。
3. フィルタ条件:
   `msg->points[i].line < N_SCANS && ((msg->points[i].tag & 0x30) == 0x10 || (msg->points[i].tag & 0x30) == 0x00)`
   を通った点ごとに `valid_num` を 1 増やし、`valid_num % point_filter_num == 0` の点だけを処理する。
4. `pl_full[i]` へ次を書き込む(**距離除外より前に書き込む**ため、後続点 `i + 1` の重複比較に効く):
   - `x, y, z`: 入力の `f32` をそのまま
   - `intensity = float(msg->points[i].reflectivity)`
   - `curvature = float(msg->points[i].offset_time) / 1000000.0f`
5. 距離除外:
   `double dist = pl_full[i].x * pl_full[i].x + pl_full[i].y * pl_full[i].y + pl_full[i].z * pl_full[i].z;`
   右辺は `f32` で乗算・左結合加算した後に `f64` へ変換する。`dist < blind * blind || dist > det_range * det_range` なら `continue`(NaN はどちらの比較も偽になり、下の重複比較に進む)。
6. 重複除外:
   `std::abs(pl_full[i].x - pl_full[i - 1].x) > 1e-7 || std::abs(pl_full[i].y - pl_full[i - 1].y) > 1e-7 || std::abs(pl_full[i].z - pl_full[i - 1].z) > 1e-7`
   (`f32` の差の絶対値を `f64` に昇格して `1e-7` と比較)。直前の点 `i - 1` が手順 3 で除外されていれば、既定値 `(0, 0, 0)` との比較になる(台帳 BL-020)。
7. 条件を通った `pl_full[i]` を `pl_surf` に追加し、`i` を `source_indices` に追加する。

### 3.2 Ouster(`oust64_handler`, `src/preprocess.cpp` 364〜405 行)

入力: `sensor_msgs/PointCloud2`(`is_bigendian == false`)。

- 台帳 BL-003 により、C は `fields` を**フィールド名**(`x`, `y`, `z`, `intensity`: FLOAT32、`t`: UINT32、すべて count = 1)で解釈する。名前が一致する正準データでは C++ と同じ値になる。
- ループは `i = 0` から `pl_orig.points.size() - 1`。
  1. `i % point_filter_num != 0` なら `continue`。
  2. `double range = x * x + y * y + z * z`(右辺 `f32` 演算後に `f64` 変換)。
  3. `range < (blind * blind) || range > det_range * det_range || isnan(x) || isnan(y) || isnan(z)` なら `continue`。
  4. `x, y, z, intensity` をそのままコピーし、`normal_x = normal_y = normal_z = 0.0f`、`curvature = float(t) * time_unit_scale` として `pl_surf` に追加、`i` を `source_indices` に追加する。

## 4. S2b: フレーム前処理

対象: `downsample_frame`(`src/laserMapping.cpp` 463〜484 行)、`StableVoxelGrid`(`src/point_order.h` 53〜263 行)、`sort_by_time` / `sort_by_time_and_remap`(`src/point_order.h` 19〜46 行)、`time_compressing`(`include/common_lib.h` 140〜165 行)。

### 4.1 `StableVoxelGrid`

- `leaf_size` は `filter_size_surf_min` を `f32` にしたもの、`inv = 1.0f / leaf_size`(`f32`)。
- 空入力なら空出力(`assignment` は空。台帳 BL-015)。
- `filter_field_name_` が空の経路(既定)では、`is_dense` の値によらず、`!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)` の点を最小・最大の計算と添字ループの双方で飛ばす(台帳 BL-031)。
- 最小・最大(`min_p`, `max_p`)の初期値は `FLT_MAX` と `-FLT_MAX`。有限点が1つもなく `min_p[c] > max_p[c]` になる軸があれば空出力を返す(`assignment` はすべて `NONE (0xFFFFFFFF)`。[trace-format.md](trace-format.md) §4.1、台帳 BL-029)。
- `dx = int64((max_p[0] - min_p[0]) * inv[0]) + 1` 等を計算し、`dx * dy * dz > INT32_MAX` なら入力をそのまま出力にコピーし、各点の割り当てを `0..n-1` にする(その後も `downsample_frame` は `sort_by_time_and_remap` を呼んで時刻ソートと添字写像を行う)。
- `min_b[c] = int(floor(min_p[c] * inv[c]))`、`max_b[c] = int(floor(max_p[c] * inv[c]))`、`div_b = max_b - min_b + 1`、`divb_mul = (1, div_b[0], div_b[0] * div_b[1])`。
- 各有限点のボクセル添字:
  `ijk_c = int(floor(p_c * inv[c]) - float(min_b[c]))`
  `idx = uint32(ijk0 * divb_mul[0] + ijk1 * divb_mul[1] + ijk2 * divb_mul[2])`
- `idx` 昇順の**安定ソート**(`std::stable_sort`)で並べ、同じボクセルの点を入力順に保つ(台帳 BL-007)。
- **重心計算**(PCL 1.10 `CentroidPoint<PointXYZINormal>`, `/usr/include/pcl-1.10/pcl/common/impl/centroid.hpp` 856〜874 行、`impl/accumulators.hpp` 67〜80・117〜130・163〜176 行):
  - `x, y, z, intensity, curvature`(および使用されない `normal_x, normal_y, normal_z`)それぞれを `f32` の初期値 `0.0f` から入力順に `sum += val` し、最後に `sum / float(count)` で除算する。
  - 独立な Python 実装(`tests/trace/check_trace_sources.py` の `reconstruct_centroids`)で開発用2本の全処理フレームとビット一致することを確認済み。

### 4.2 時刻ソートと `time_compressing`

- `sort_by_time` / `sort_by_time_and_remap`: `curvature` 昇順(`x.curvature < y.curvature`)の**安定ソート**(台帳 BL-007)。`assignment` はソート後の出力添字へ写し替える(寄与しない点は `NONE (0xFFFFFFFF)` のまま)。
- `time_compressing`: 入力点数を `points_size`、`j = 0` とし、`i = 0 .. points_size - 2` で `j++`、`points[i + 1].curvature > points[i].curvature` なら `j` を push して `j = 0`。最後に `j + 1` を push する。
  - 出力の要素の総和は、`points_size >= 1` のとき `points_size` に等しい。
  - `points_size == 0` のときは `{1}` を返す(範囲外の呼び出しは BL-017 として停止する)。

## 5. S3a: IMU 初期化

対象: `ImuProcess::Process`・`ImuProcess::IMU_init`(`src/IMU_Processing.cpp` 86〜162 行)、`MAX_INI_COUNT = 100`(`src/IMU_Processing.h` 25 行)。

- `meas.imu.empty()` なら何もせず return する。
- `imu_need_init_` が真のとき:
  1. `b_first_frame_` が真なら `Reset()` し、`N = 1`、`b_first_frame_ = false`、`mean_acc = meas.imu.front().linear_acceleration`、`mean_gyr = meas.imu.front().angular_velocity` を代入する。
  2. `meas.imu` の各要素について順に(呼出側 `sync_packages` は `meas.imu` をクリアせず `shrink_to_fit` のみ呼ぶため、前フレームの IMU を含む積み上がった列を毎回足す。台帳 BL-013):
     - `mean_acc += (cur_acc - mean_acc) / N`
     - `mean_gyr += (cur_gyr - mean_gyr) / N`
     - `N += 1`
  3. `N > MAX_INI_COUNT`(`N > 100`)なら `imu_need_init_ = false` とし、`*cur_pcl_un_ = *(meas.lidar)` とする。
- `imu_need_init_` が偽のとき(次フレーム以降): `!after_imu_init_` なら `after_imu_init_ = true` とし、`*cur_pcl_un_ = *(meas.lidar)` とする。

## 6. S3b: 初期姿勢

対象: `init_attitude`(`src/laserMapping.cpp` 486〜503 行)、`ImuProcess::Set_init`(`src/IMU_Processing.cpp` 49〜84 行)。

1. `tmp_gravity = -mean_acc / mean_acc.norm() * G_m_s2`(`mean_acc.norm() == 0` の入力は 0/0 で NaN になる。台帳 BL-024)。
2. `hat_grav`:
   `[[0, gz, -gy], [-gz, 0, gx], [gy, -gx, 0]]`(ここで `g = gravity_`。したがって `hat_grav * tmp_gravity = tmp_gravity × gravity_` であり、求まる回転 `rot` は IMU 座標系の `tmp_gravity` を世界座標系の `gravity_` へ写す:`rot * tmp_gravity = gravity_`)。
3. `align_norm = (hat_grav * tmp_gravity).norm() / gravity_.norm() / tmp_gravity.norm()`
   `align_cos = (gravity_.transpose() * tmp_gravity) / gravity_.norm() / tmp_gravity.norm()`
4. 分岐(トレースの `branch` 値。完全一致で比較し、閾値の例外の対象にしない。2026-11-01 人の判断):
   - 分岐 0(`align_norm < 1e-6 && align_cos > 1e-6`): `rot = I`。
   - 分岐 1(`align_norm < 1e-6 && align_cos <= 1e-6`、台帳 BL-009): `gravity_.cwiseAbs().minCoeff(&i)`(最小絶対値の先頭添字)を選び、`axis = gravity_.cross(Unit(i)).normalized()`、`rot = 2.0 * axis * axis.transpose() - I`。
   - 分岐 2(それ以外): `align_angle = hat_grav * tmp_gravity / (hat_grav * tmp_gravity).norm() * acos(align_cos)`、`rot = Exp(align_angle(0), align_angle(1), align_angle(2))`(`include/so3_math.h` の閾値 `1e-5` の関数。数学の範囲の `so3math_exp3`)。
5. 状態の更新: `kf_output.x_.rot = rot_init`、`kf_output.x_.acc = -rot_init.transpose() * kf_output.x_.gravity`(`init_attitude` は範囲外の `kf_input.x_.rot` にも `rot_init` を代入する)。その他の状態成分と共分散 `P_` は不変。

### 6.1 L1 テストで分かった性質

- `Set_init` は `acos(align_cos)` で回転角を求めるため、小角や π 近傍で条件数が `1 / sin(θ)` となり、角度誤差が `~u / sin(θ)` に拡大する。L1 テスト(`tests/preprocess/preprocess_tests.cpp`)では `‖g‖ = 9.81` の小角ケース(`θ = 1.1e-5`・`2.0e-5`)について `‖r·t − g‖ ≤ 10·u / θ · ‖g‖`(および分岐 2 の一般角 50 件について `≤ 1e-13 · ‖g‖`)を満たすことを検証している。

## 7. 関連するバグ台帳の項目

状態・決定・修正コミットの正本は [bug-ledger.md](bug-ledger.md)。本仕様で反映する扱い(2026-12-28 の着手ゲート [2026-12-22-preprocess-start.md](gates/2026-12-22-preprocess-start.md) で確定済み):

| 台帳 ID | 本仕様での扱い |
| --- | --- |
| BL-003 | C は `PointCloud2` の `fields` をフィールド名で解釈する |
| BL-007 | `StableVoxelGrid` と `sort_by_time` の安定ソート・入力順加算を再現 |
| BL-009 | `Set_init` 分岐 1 の 180° 回転を再現 |
| BL-015 | 空入力で空出力を返す |
| BL-029 | `min_p > max_p`(全非有限)で空出力を返す |
| BL-031 | `is_dense` によらず非有限点を飛ばす |
| BL-013 | 仕様として固定(B は変えず、初期化中の `Measures.imu` の積み上がりを C で再現) |
| BL-020 | 仕様として固定(B は変えず、`i = 1` 開始と `pl_full[i - 1]` との比較を C で再現) |
| BL-017 | 範囲外入力(初期化後 `feats_down_size == 0`)として保留。B は変えない |
| BL-022 | 範囲外入力(`point_num > points.size()`)として保留。B は変えず、C は範囲外エラーで停止 |
| BL-024 | 範囲外入力(`mean_acc.norm() == 0`)として保留。B は変えず、C は範囲外エラーで停止 |
