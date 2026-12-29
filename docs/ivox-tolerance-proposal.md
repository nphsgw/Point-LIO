# iVox の範囲の基準(登録案)

状態: **草案(人の承認待ち)**。承認後に[事前登録](metrics-preregistration.md)の付録へ専用コミットで登録する。本範囲の定義は [ivox-definition.md](ivox-definition.md)。

L2 は前処理と同様に次の 2 つを併用する:

- 部品ゴールデン出力(`golden/ivox/`、5 部品。正式書き出しは人の承認後)
- 既存の B 完全トレース(開発用 2 本の S3c・S7 近傍・S8 段階)

## 1. 前提

- C は B と同じ Docker イメージ(`point-lio-noetic:pinned` 派生の `point-lio-rust`)でビルド・実行し、FMA・`-ffast-math`・`target-cpu` を指定しない。
- C は B と同じ式・同じ演算順・同じ型(`f32` / `f64`)・同じ分岐・同じ閾値を使う(`Pos2Grid` は `inv_resolution_ = float(1.0 / double(res))` の乗算、`MapIncremental` は `float(filter_size_map_min)` の実除算、`distance2` は右結合 `dx*dx + (dy*dy + dz*dz)` の `f64` 昇格、`pointBodyToWorld` は Eigen 3.3.7 V0 積和順(行 0・1 左結合、行 2 右結合、`rust/pointlio-math/src/linalg.rs` の `mul_vec3` と同じ積和順)ののち `f32` キャスト。いずれも固定イメージで実測確認済み)。
- 対象部品の出力は、離散契約(`evicted`・`next_pid`・`hash_map`・`pids`・`found`・`has_next`・`has_outside`・`created`・`inserted`)、および固定入力に対する決定的な `f32` 座標・`f64` 2 乗距離(`f32` 由来)で構成される。

## 2. 上限

[事前登録](metrics-preregistration.md)判定 5 節の固定の摂動は次のとおり。

- `f64` 成分(`distances`、`next_dist`、`outside_min`): 出力のうち `|b|` が最大の成分に相対 `1e-9` を加える(`r < 5e-10` が上限)。
- `f32` 成分: 固定摂動(`perturb`)の対象は出力世界座標 `x, y, z` のうち `|b|` が最大の成分に `4 ulp`(`4 * 2⁻²³ ≈ 4.77e-7` 相対以下)とする。`intensity` は直接コピーのビット一致(`a = 0, r = 0`)であり、照合器および契約テストで検証する。
- 離散項目・ハッシュ・NaN/Inf は完全一致(非有限は終了コード 2 / 発散)。条件付き項目(`has_next == false` の `next_*`、`has_outside == false` の `outside_min`、`created == false` の S3c 地図項目)はフラグ真のときのみ比較し、番兵 `+∞` 以外の非有限(`NaN`・`-∞`)は終了コード 2 とする。

## 3. 案

| 部品 / 段階 | 対象項目 | a | r | 例外の幅 | 例外の上限 | 根拠 |
| --- | --- | --- | --- | --- | --- | --- |
| `ivox_add_lru` | `evicted`(セル座標・点数)、`next_pid`、`num_grids`、`num_points`、`hash_map` | — | 完全一致 | 例外なし | 0 | 固定 `f32` 点入力に対する `Pos2Grid`・LRU・退避(`>= capacity`)・`xxHash64` 要約はすべて離散契約。同じ `inv_resolution_` と `std::floor` で決定的に一致する |
| `ivox_knn` / S7 近傍(B 入力) | 部品ゴールデン: `found`, `n_near`, `pids`, `has_next`, `next_pid`(`has_next == true` 時), `has_outside` / トレース S7: `pids`, `has_next`, `has_outside` | — | 完全一致 | 例外なし | 0 | BL-010・BL-012 により `(dist, pid)` 全順序が確定済み。固定 `f32` 問い合わせ点では完全一致する(推定器との結合時の閾値例外は推定器の範囲で別途登録する。BL-012 後は事前登録 判定 3 節本文の `nth_element` 由来は発生しない) |
| `ivox_knn` / トレース S7 近傍 | 近傍点の `x, y, z, intensity` (`f32`)、`distances` (`f64`)、`next_dist` / `next_distance` (`has_next == true` 時, `f64`)、`outside_min` / `outside_distance` (`has_outside == true` 時, 有限値のみ, `f64`) | 0 | 0(ビット一致) | 例外なし | 0 | 点座標は挿入点の直接コピー。`distance2` は `f32` の差と右結合 2 乗和(`dx*dx + (dy*dy + dz*dz)`)の `f64` 昇格のみで、同一演算順・FMA なしでビット一致する。`outside_min` / `outside_distance` の番兵 `+∞` 以外の非有限は終了コード 2 |
| `point_body_to_world` / `s3c_init_map` / S3c OUT | 世界座標点 `x, y, z, intensity` (`f32`) | 0 | 0(ビット一致) | 例外なし | 0 | `intensity` は直接コピー。`x, y, z` は `rust/pointlio-math/src/linalg.rs` の `mul_vec3` と同じ Eigen 3.3.7 V0 準拠の `f64` 3×3 積和(行 0・1 左結合、行 2 右結合、FMA なし)と `f64 → f32` キャストのみで決定的に一致する。`f32` の `4 ulp` 固定摂動を確実に落とす |
| `s3c_init_map` / S3c OUT | `created`, および `created == true` 時の `first_pid`, `inserted`, `evicted`, `hash_map` | — | 完全一致 | 例外なし | 0 | 離散契約。世界座標点がビット一致すれば `AddPoints` の結果も完全一致する |
| `s8_map_incremental` / S8 OUT | `inserted`(添字列)、`first_pid`, `evicted`, `hash_map`(および部品ゴールデン固有の `next_pid`) | — | 完全一致 | 例外なし | 0 | B の世界座標点と近傍点列を入力に与える単段比較では、`center` の `f32` 実除算・`floorf` と `fabs(double(dis)) < 0.5 * filter_size_map_min` の演算順を一致させることで離散判定が完全一致する |

閾値の例外(判定 3 節)と、その件数の上限: **0**(本範囲の部品ゴールデンおよび B の `PQ`/`PW` 入力を直接与える単段トレース再実行における値。推定器結合時の S7・S8 閾値例外は推定器・イベントループの範囲で登録する)。

## 4. 登録の前に見ていた結果

- 既存の単体テスト `tests/math/math_tests.cpp`(`IVoxClosest` 3 件・`TraceS8` 1 件)および `tests/math/ub_tests.cpp`(BL-018 3 件)と `tests/trace/trace_tests.cpp` の通過結果。
- 開発用 2 本の B 完全トレース取得・再実行結果([records/trace-b.md](../agents/records/trace-b.md))。
- 新規 L1 テスト `tests/ivox/ivox_tests.cpp`、およびスクラッチ領域(`/tmp/pointlio-ivox-prep-*`)で生成した部品ゴールデンと注入確認の結果(着手ゲート下書き [2026-12-29-ivox-start.md](gates/2026-12-29-ivox-start.md) の 3 節に記録)。
- **見ていないもの**: iVox の Rust 実装(C。未着手)。B の変種(V1〜V4)どうしの本範囲の 1 ステップの差(未測定)。

## 5. 注入による確認計画

[事前登録](metrics-preregistration.md)判定 5 節のとおり、B を改変した版を C の代わりにして共通照合器(`tests/ivox/compare_ivox_golden.py`)が狙いどおりの部品のみを落とすことを確かめる。

- `baseline`: 無注入 B(5 部品すべてバイト一致・照合終了 0)
- `perturb`: 固定摂動(`ivox_add_lru`: `next_pid + 1`、`ivox_knn`: 最大 `distances` または空近傍で有限の `outside_min` に相対 `1e-9`、`point_body_to_world`・`s3c_init_map`: 出力世界座標 `x, y, z` のうち `|b|` 最大成分に `4 ulp`、`s8_map_incremental`: `next_pid + 1`)→ 全 5 部品が落ちる
- `lru_gt_capacity`: `IVox::AddPoints` の退避条件 `>= options_.capacity_` を `>` に改変 → 退避境界を含む `ivox_add_lru`・`s3c_init_map`・`s8_map_incremental` が落ちる(`ivox_knn`・`point_body_to_world` は通過)
- `lru_no_splice`: `IVox::AddPoints` の既存セル再アクセス時 `grids_cache_.splice` を削除 → 既存セルへの再挿入と `hash_map` を含む `ivox_add_lru`・`s8_map_incremental` が落ちる(`ivox_knn`・`point_body_to_world`・`s3c_init_map` は通過)
- `knn_no_bl010_clear`: `IVox::GetClosestPoint` の候補 0 件時 `closest_pt.clear()`(BL-010)を削除し、呼び出し前にダミー点を入れた出力が残留する誤り → `ivox_knn` のみ落ちる
- `knn_bad_tie_order`: `IVoxNode::DistPoint::operator<`(BL-012)の同距離 `pid` 比較を `pid > rhs.pid` に逆転 → `ivox_knn` のみ落ちる
- `pbtw_f32_math`: `pointBodyToWorld` の変換を `f32` 行列演算に劣化させる → `point_body_to_world` と `s3c_init_map` のみ落ちる
- `s8_le_boundary`: `MapIncremental` の `< 0.5 * filter_size_map_min` を `<=` に改変 → `s8_map_incremental` のみ落ちる
