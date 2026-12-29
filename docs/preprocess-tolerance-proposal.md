# 前処理の範囲の基準(登録案・履歴)

状態: **承認済み(2026-12-28、人の判断)**。[事前登録](metrics-preregistration.md)の付録に登録した(`d2471f1`)。本仕様は履歴文書であり、以下は提案時点の根拠の記録。本範囲の定義は [preprocess-definition.md](preprocess-definition.md)。

L2 は次の 2 つを併用する(2026-12-22 方針合意):

- 部品ゴールデン出力(`golden/preprocess/`、5 部品。承認後 `f196e5e` で正式書き出し済み)
- 既存の B 完全トレース(開発用 2 本の S2a〜S3b 段階)

## 1. 前提

- C は B と同じ Docker イメージ(`point-lio-noetic:pinned` 派生の `point-lio-rust`)でビルド・実行し、FMA・`-ffast-math`・`target-cpu` を指定しない。glibc 2.31 の libm が同じになる。
- C は B と同じ式・同じ演算順・同じ型(`f32` / `f64`)・同じ分岐・同じ閾値を使う。
- 記号: `u = 2⁻⁵³ ≈ 1.11e-16`(f64 の丸めの単位)。`‖b‖` は 1 記録・1 ベクトル(または区画)内の成分の絶対値の最大。
- `s2a_*` と `s2b_downsample` の出力は `f32`、それ以外は `f64`。

## 2. 上限

[事前登録](metrics-preregistration.md)判定 5 節の固定の摂動は次のとおり。

- `f64` 成分: 出力のうち `|b|` が最大の成分に相対 `1e-9` を加える。`a = r·‖b‖` の形では `r < 5e-10` が上限になる。
- `f32` 成分: 出力のうち `|b|` が最大の成分に `4 ulp` を加える(`4 * 2⁻²³ ≈ 4.77e-7` 相対以下)。これを確実に落とすには `a + r·|b| < 4 ulp(|b|)` が必要。
- 離散項目・分岐・NaN/Inf は完全一致(非有限は終了コード 2 / 発散)。

## 3. 案

| 部品 / 段階 | 対象項目 | a | r | 例外の幅 | 例外の上限 | 根拠 |
| --- | --- | --- | --- | --- | --- | --- |
| `s2a_avia` / S2a OUT | `x, y, z, intensity, curvature` (`f32`) | 0 | 0(ビット一致) | 例外なし | 0 | 入力の直接コピー、整数→`f32` 変換、`offset_time / 1000000.0f` の単一除算のみ。`curvature` はトレース仕様 §4.3 で J3 完全一致 |
| `s2a_avia` / S2a OUT | `n_out`, `source_indices` | — | 完全一致 | 例外なし | 0 | 離散契約 |
| `s2a_ouster` / S2a OUT | `x, y, z, intensity, curvature` (`f32`) | 0 | 0(ビット一致) | 例外なし | 0 | 入力の直接コピー、`uint32_t → f32` 変換、`t * time_unit_scale` の単一乗算のみ。`curvature` は J3 完全一致 |
| `s2a_ouster` / S2a OUT | `n_out`, `source_indices` | — | 完全一致 | 例外なし | 0 | 離散契約 |
| `s2b_downsample` / S2b OUT | `x, y, z, intensity, curvature` (`f32`) | 0 | 0(ビット一致) | 例外なし | 0 | BL-007 によりボクセル内加算順が入力順に固定済み。`CentroidPoint` の `f32` 逐次加算 + `f32(count)` 除算は独立実装(`tests/trace/check_trace_sources.py`)で開発用2本の全処理フレームとビット一致済み。`f32` の `4 ulp` 固定摂動および `curvature` の J3 完全一致要件とも整合 |
| `s2b_downsample` / S2b OUT | `n_out`, `time_seq`, `voxel_assignment` | — | 完全一致 | 例外なし | 0 | ボクセル割り当ては入力のみで決まるため、事前登録 判定3節により閾値例外の対象外 |
| `s3a_imu_init` / S3a OUT | `mean_acc`, `mean_gyr` (`V3`, `f64`) | `r·‖b‖`(ベクトルごと) | `64u ≈ 7.1e-15` | 例外なし | 0 | `mean += (cur - mean) / N` の反復(範囲内 ~100〜数百回)。単純な f64 演算で条件数は 1 程度。同じ式・順なら実質ビット一致だが、64u は上限 `5e-10` より 4 桁以上厳しい |
| `s3a_imu_init` / S3a OUT | `b_first_frame_`, `init_iter_num`, `imu_need_init_` | — | 完全一致 | 例外なし | 0 | 離散契約 |
| `s3b_init_attitude` / S3b OUT | `rot` (`SO3`) | `64u ≈ 7.1e-15` rad(boxminus 接空間の各成分) | 0 | 例外なし | 0 | 事前に `|det(R) − 1| ≤ 1e-12` かつ `max\|RᵀR − I\| ≤ 1e-12` を検証(基準違反は終了 2、候補違反は終了 1)したうえで、事前登録 J4 本文に従い `Log(R_bᵀ·R_c)`(比べる道具側の安定な Log)で比較。`tmp_gravity` 正規化・`hat_grav * tmp_gravity`・`acos`・`Exp(v1, v2, v3)` の 3 次元演算(数学範囲の `so3math_exp3` と同等の 64u)。分岐 1 の `2·a·aᵀ - I` も 3 次元演算 |
| `s3b_init_attitude` / S3b OUT | `acc` (`V3`, `f64`) | `r·‖b‖` | `64u ≈ 7.1e-15` | 例外なし | 0 | `-rotᵀ * gravity` の 3×3 行列ベクトル積 |
| `s3b_init_attitude` / S3b OUT | その他の状態成分および `cov` (30×30) | 0 | 0(ビット一致) | 例外なし | 0 | S3b では書き換えない(トレース S3b OUT のみ対象。部品ゴールデンには含めない) |
| `s3b_init_attitude` / S3b OUT | `branch` | — | 完全一致 | 例外なし | 0 | 2026-11-01 人の判断([trace-format.md](trace-format.md) §4.3)。閾値の例外の対象にしない |

閾値の例外(判定 3 節)と、その件数の上限: **0**。

### `s3b_init_attitude` で `align_cos` の演算順を揃える理由

`Set_init`(`src/IMU_Processing.cpp` 59〜81 行)は `acos(align_cos)` で回転角を求めるため、境界ケース(`θ = 1.1e-5` や `π - 2e-6`)では条件数が `1 / sin(θ) ≈ 1e5〜5e5` になる。`align_cos` が 1 ulp ずれると回転角が `~2e-11〜1.1e-10` rad ずれ、`64u` を超える。

C は `pointlio-math` と同じ Eigen 3.3.7 準拠の `dot`・`norm` の和の順と同一 glibc 2.31 の `acos` を使うことで `align_cos` をビット一致させ、回転差を `64u` 以内に収める。もし C が `64u` を超えて不一致になった場合は、基準を広げずに停止し、C の `align_cos` の和の順を B に合わせる。

## 4. 登録の前に見ていた結果

- 開発用 2 本の B 完全トレースに対する `tests/trace/check_trace_sources.py` の照合結果(S2b の重心再構築・S3a の平均再計算がビット一致すること)。
- 前処理 L1 テスト(`tests/preprocess/preprocess_tests.cpp`)の結果。
- スクラッチ領域(`/tmp/pointlio-preprocess-prep-*`)で生成した部品ゴールデンと注入確認の結果(着手ゲート [2026-12-22-preprocess-start.md](gates/2026-12-22-preprocess-start.md) の 3 節に記録済み)。
- **見ていないもの**: 前処理の Rust 実装(C。未着手)。B の変種(V1〜V4)どうしの本範囲の 1 ステップの差(未測定)。

## 5. 注入による確認計画

[事前登録](metrics-preregistration.md)判定 5 節のとおり、B を改変した版を C の代わりにして共通照合器(`tests/preprocess/compare_preprocess_golden.py`)が狙いどおりの部品のみを落とすことを確かめる。

- `baseline`: 無注入 B(5 部品すべてバイト一致・照合終了 0)
- `perturb`: 固定摂動(f32 部品は出力最大成分に `4 ulp`、f64 部品は相対 `1e-9`、`s3b` の `rot` は微小回転 `1e-9` rad)→ 全 5 部品が落ちる
- `s2a_avia_start0`: `avia_handler` で先頭点 `i=0` 相当を含める誤り → `s2a_avia` のみ落ちる
- `s2a_ouster_scale`: `oust64_handler` で `curvature` 倍率の誤り → `s2a_ouster` のみ落ちる
- `s2b_unstable_sort`: `sort_by_time_and_remap` で同値 `curvature` の並びを逆転する安定性違反(`StableVoxelGrid` のボクセル内入力順加算は L1 の `VoxelCentroidSumsInInputOrder` と `s2b_f32_perturb` で担保) → `s2b_downsample` のみ落ちる
- `s2b_f32_perturb`: `s2b_downsample` 出力の最大成分に `f32` `4 ulp` → `s2b_downsample` のみ落ちる
- `s3a_f32_accum`: `IMU_init` の平均累積を `f32` で計算 → `s3a_imu_init` のみ落ちる
- `s3b_bl009_mirror`: `Set_init` 分岐 1 を A の `-I`(鏡映)に戻す → `s3b_init_attitude` のみ落ちる
