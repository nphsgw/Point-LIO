# ゲート: iVox の範囲の着手(2026-12-29)

状態: 下書き
判定の基準: [計画書](../rust-reimplementation-verification-plan.md) §6 の5条件(iVox の範囲: `IVox`・`pointBodyToWorld`・S3c・S8)
対象のコミット: `dev` の `53fb290` 上の準備コミット(`feat/ivox-prep` → `dev` 統合)

手順は [docs/README.md](../README.md) の5節「ゲートの手順」。判定の後は書き換えない。

## 1. 検査スクリプト

`python3 -B tests/docs/check_docs.py`: 終了 0(`checked 48 documents, 0 findings`)。`python3 -B tests/docs/test_check_docs.py`: 終了 0(`Ran 22 tests`, `OK`)。`python3 -B tests/ivox/test_compare_ivox_golden.py`: 終了 0(`Ran 9 tests`, `OK`)。

## 2. 判定の基準ごとの状況

対象範囲は `IVox<3, DEFAULT>`(`AddPoints`・`Pos2Grid`・LRU/退避・`GetClosestPoint`・`hash_map`)、`pointBodyToWorld`、S3c(`init_map_frame`)、S8(`MapIncremental`)。S7 の観測モデル(`esti_plane`・EKF 更新)は推定器、S8 呼出条件(`feats_down_size > 4`)とフレーム制御はイベントループの範囲。

| 基準(計画書 §6) | 状況 | 根拠 |
| --- | --- | --- |
| 1. モード・座標系・単位・定義が文書になっている | 満たす | [ivox-definition.md](../ivox-definition.md)(正準設定・外部パラメータ、`inv_resolution_ = float(1.0 / double(res))`、`Pos2Grid`、`>= capacity` 退避、LRU 更新、`distance2` 右結合・BL-010/012、`hash_map`、`pointBodyToWorld` Eigen 3.3.7 V0 積和順、S3c、`MapIncremental` の `f32` 実除算と厳密 `<` を GCC 9.4.0・Eigen 3.3.7 で実測確認)。[state-definition.md](../state-definition.md) と接続 |
| 2. 台帳で B の修正と未解決事項が辿れる | 判断が要る | 分類済み 4 件(BL-010 `fff663e`、BL-012 `86911cb`、BL-018 `c4db749`、BL-028 保留)に加え、仮説 2 件(BL-021 分類 `(c) → (b)` 確定・仕様固定案、BL-026 分類 `(a)` 確定・範囲外保留案)の正式分類・決定が人の判断待ち([bug-ledger.md](../bug-ledger.md)) |
| 3. L1 テストと L2 差分試験が実行できる | 満たす(正式ゴールデン書き出しは判断待ち) | L1: `tests/ivox/ivox_tests.cpp`(8/8 PASS)。既存回帰: `math_tests` 30/30・`ub_tests` 3/3・`preprocess_tests` 12/12 PASS。トレース: [trace-b.md](../../agents/plans/trace-b.md) 手順 17 完了。部品ゴールデン: スクラッチ領域で 5 ファイル(`PLIVXG01` v1)の生成・2 回実行バイト一致・`check` 通過を確認済み(リポジトリ内 `golden/ivox/` への正式書き出しは人の承認後) |
| 4. 入力・ソース・依存・設定が再現できる | 満たす | `point-lio-noetic:latest` = `:pinned`(`sha256:4ffccd04…`)の一致および `point-lio-rust`(`sha256:1aec8ce2…`)を確認済み。`OMP_NUM_THREADS=1`・`--network none`・対象絞りビルドで実行 |
| 5. 合否判定が注入した誤りを検出できる | 判断が要る(登録承認待ち) | `(a, r)` 案 [ivox-tolerance-proposal.md](../ivox-tolerance-proposal.md) を作成(付録登録は人の承認後に専用コミット)。照合器契約テスト(`test_compare_ivox_golden.py`) 9/9 PASS。スクラッチ基準に対する注入確認(`run_ivox_injections.sh`)で無注入対照通過＋全 7 障害注入が狙いどおりの部品のみ FAIL(終了コード・5 部品網羅検査含む)を確認済み(正式書き出し後に `golden/ivox/` に対して本実行する) |

## 3. 実績

- iVox 仕様文書 [ivox-definition.md](../ivox-definition.md) を作成し、固定イメージ(`point-lio-noetic:pinned`、GCC 9.4.0・Eigen 3.3.7 V0 `-O3 -g`)で以下を実測確認した:
  - `MapIncremental` の `((p / filter_size_map_min).array().floor() + 0.5) * filter_size_map_min` が `f32` 実除算(逆数乗算・`f64` 除算のいずれとも異なる。`filter = 0.3, v = 4.5f` で分離確認)かつ `fabs(float)` が `double` 昇格の厳密 `<` 比較であること。
  - `distance2`(`Eigen::Vector3f::squaredNorm()`)が右結合 `dx*dx + (dy*dy + dz*dz)` であること。
  - `pointBodyToWorld` の内側・外側の両 3×3 行列ベクトル積が `pointlio-math::Mat3::mul_vec` と同一(行 0・1 左結合、行 2 右結合)であること。
- C++ L1 テスト `tests/ivox/ivox_tests.cpp` を追加し、Docker(`point-lio-noetic:pinned`, `--network none`, `OMP_NUM_THREADS=1`)で 8/8 通過を確認した。既存回帰 `math_tests` 30/30・`ub_tests` 3/3・`preprocess_tests` 12/12 も通過した。
- `(a, r)` 登録案 [ivox-tolerance-proposal.md](../ivox-tolerance-proposal.md) を作成した(5 部品すべて離散完全一致・`f32`/`f64` ビット一致、閾値例外 0)。
- 部品ゴールデン形式 `PLIVXG01` v1 の生成器(`ivox_golden.cpp`、正規ビルドに注入フック非混入)・照合器(`compare_ivox_golden.py`)・契約テスト(`test_compare_ivox_golden.py` 9/9 PASS)・注入確認ツール(`prepare_ivox_injections.py` / `check_ivox_injections.py` / `run_ivox_injections.sh`)を実装した。
- スクラッチ領域(`/tmp/pointlio-ivox-prep-golden1`・`-golden2`)で 5 ファイル(`ivox_add_lru`: 32 件 20,940 B、`ivox_knn`: 36 件 35,395 B、`point_body_to_world`: 32 件 16,116 B、`s3c_init_map`: 24 件 23,857 B、`s8_map_incremental`: 32 件 31,256 B、計約 125 KB)を生成し、2 回実行のバイト一致(`diff -rq` 0 差)と `check` 一致を確認した。
- スクラッチ基準に対する注入確認(`run_ivox_injections.sh /tmp/pointlio-ivox-prep-golden1 /tmp/pointlio-ivox-prep-inj`)で、全 8 モード(終了コード一致＋全 5 部品網羅検査含む)の通過を確認した:
  - `baseline`: 全 5 部品 PASS(rc=0)
  - `perturb`: `ivox_add_lru` 32/32・`ivox_knn` 30/36・`point_body_to_world` 31/32・`s3c_init_map` 24/24・`s8_map_incremental` 32/32 FAIL(rc=1)
  - `lru_gt_capacity`: `ivox_add_lru` 27/32・`s3c_init_map` 4/24・`s8_map_incremental` 1/32 FAIL(rc=1)
  - `lru_no_splice`: `ivox_add_lru` 23/32・`s8_map_incremental` 3/32 FAIL(rc=1)
  - `knn_no_bl010_clear`: `ivox_knn` 35/36 FAIL(rc=1)
  - `knn_bad_tie_order`: `ivox_knn` 9/36 FAIL(rc=1)
  - `pbtw_f32_math`: `point_body_to_world` 31/32・`s3c_init_map` 19/24 FAIL(rc=1)
  - `s8_le_boundary`: `s8_map_incremental` 1/32 FAIL(rc=1)
- 移植プラン草案 [ivox.md](../../agents/plans/ivox.md) を作成した。

## 4. 見通し

- 承認後の専用コミット群:
  1. [metrics-preregistration.md](../metrics-preregistration.md) 付録への iVox `(a, r)` 登録
  2. `golden/ivox/` への正式書き出し(`SHA256SUMS` + `README.md`)および `golden/ivox/` に対する注入確認の本実行
  3. [bug-ledger.md](../bug-ledger.md) の仮説 2 件(BL-021・BL-026)の判定反映
  4. 本ゲートの判定確定と [docs/README.md](../README.md) 1〜2 節の更新
  5. [ivox.md](../../agents/plans/ivox.md) の承認後、Rust `pointlio-ivox` の実装へ着手
- 主なリスク: なし(`IVox` のアルゴリズム・演算順は実測で固定済み。Rust では `unsafe` 0 行で O(1) LRU splice・退避を実現するためインデックス管理の双方向リストを使う)。

## 5. 判断待ち

1. **iVox の `(a, r)` 付録登録**: [ivox-tolerance-proposal.md](../ivox-tolerance-proposal.md) §3 の案を [metrics-preregistration.md](../metrics-preregistration.md) 付録へ専用コミットで登録してよいか。
2. **`golden/ivox/` の正式書き出し**: `PLIVXG01` v1 の 5 ファイル(計約 125 KB)を `golden/ivox/` へ正式書き出しし、`golden/ivox/` に対する注入確認の本実行を行ってよいか。
3. **台帳仮説 2 件の正式分類・決定**:
   - **BL-021**: 分類を `(c)` → **`(b)`** で確定し、**仕様として固定**(B は変えず、C の iVox は `(x, y, z, intensity)` のみを保持する)
   - **BL-026**: 分類を **`(a)`** で確定し、**保留**(範囲外: ROS `/Laser_map` パブリッシュ経路のみ、`pointlio_offline` は書かない)
4. **着手ゲートの通過判定とプラン承認**: 上記 1〜3 を反映したうえで iVox の範囲を着手可とし、[ivox.md](../../agents/plans/ivox.md) を承認済みとしてよいか。

## 6. 台帳の滞留と持ち越した未検証事項

iVox に関わる仮説 2 件(起票日 2026-11-01 から 2026-12-29 で 58 日):

| 項目 | 起票 | 提案する扱い |
| --- | --- | --- |
| BL-021 | 2026-11-01 | 分類 `(b)` 確定・仕様として固定(C は `Point4(x, y, z, intensity)` のみを保持) |
| BL-026 | 2026-11-01 | 分類 `(a)` 確定・保留(範囲外: ROS `/Laser_map` パブリッシュ経路のみ) |

持ち越した未検証事項:

- 開発用 2 本に対する Rust 実装の L2 トレース再実行(S3c・S7 近傍探索・S8)。
- B の変種(V1〜V4)どうしの本範囲の 1 ステップの差。
- 既定容量 1,000,000 セルに到達する長時間の退避挙動(開発用 2 本では未到達、小容量の L1・部品ゴールデンで検証)。
- 範囲外の経路(`IVoxNodePhc`、`GetClosestPoint` 単点版/点群版、`Pos2Grid_`、`StatGridPoints`、`less_vec`、`publish_init_map`、`extrinsic_est_en: true`、`use_imu_as_input: true`)。

## 7. レビュー

2026-12-29、文脈を持たない独立 subagent(`iVox Prep Reviewer`、`research` 役割)が、今回作成・変更した文書・`CMakeLists.txt`・`tests/ivox/` 一式を実コードおよび正本と照合レビューした。**必須 5 件・推奨 7 件・軽微 6 件**が指摘され(承認境界違反なし)、全 18 件を修正して L1・スクラッチゴールデン・全 8 モード注入確認・文書整合検査を再通過した。

| 区分 | 指摘 | 対応 |
| --- | --- | --- |
| 必須 1 | `docs/ivox-definition.md:25` のバッククォート付き 1000000 が `check_docs.py` D2 失敗 | `1,000,000` へ修正し `check_docs.py` 0 findings を確認 |
| 必須 2 | PID 上限検査が `>= NONE` (`src/trace.h:155`)と実コード(`> NONE`, `src/trace.h:156`・`src/trace.cpp:182-185`)で off-by-one | 実コードどおり `count > uint64_t(NONE) - next_pid_` と行番号へ修正 |
| 必須 3 | Eigen 3.3.7 V0 の加算順(`distance2` 未実測、`pointBodyToWorld` 行 2 の右結合誤記) | 固定イメージで非結合入力により実測し、`distance2` 右結合および `pointBodyToWorld` 行 0・1 左結合・行 2 右結合を仕様・提案書・プランへ統一反映 |
| 必須 4 | `s3c_init_map` の固定摂動が `world[0].x` 固定で最大 `|b|` 成分探索でない | 全 `world` 点の `x, y, z` 最大 `|b|` 成分探索(`perturb_max_xyz_4ulp`)へ統一 |
| 必須 5 | `check_ivox_injections.py` が期待終了コードと 5 部品全出力網羅を未検査 | `expected_rc` 一致および `seen == ALL_COMPONENTS` 検査を追加 |
| 推奨 1 | `gen_s3c_init_map` の空フレーム生成(`idx == 0`)が `idx % 4 == 0` に吸われ死コード | `idx > 0 && idx % 4 == 0` へ修正し `idx == 0` で空フレーム生成を有効化 |
| 推奨 2 | 提案書 §3 にトレース S7/S8 へ存在しない部品ゴールデン固有項目が混在 | 部品ゴールデン固有項目とトレース S7/S8 項目を明記分離 |
| 推奨 3 | `s8` の `lru_no_splice` がランダム依存、L1 の厳密等号・`f32` 実除算分離が不足 | `gen_s8_map_incremental` に決定的再アクセスケース(`idx == 2`)と `filter = 0.3, v = 4.5f` 分離を追加し、L1 も厳密等号＋`v = 4.5f` 分離へ補強 |
| 推奨 4 | `ivox_golden.cpp` 正規ビルドに `PL_IVOX_INJECTION` 分岐が常時混入 | 注入分岐を `prepare_ivox_injections.py` のオーバーレイパッチ側へ完全分離 |
| 推奨 5 | プラン §3.4 の S8 復元手順と §3.2 の `InitMapAccumulator` 再蓄積契約が未明記 | S7 OUT `PW` + `pid -> Point4` テーブル復元・S8 IN ハッシュ照合・再蓄積可能を追記 |
| 推奨 6 | 判断待ち 3 に BL-021・BL-026 の分類確定案(`(c) → (b)`, `(a)`)が未記載 | 5 節・6 節に分類と決定の両方を明記 |
| 推奨 7 | `run_ivox_injections.sh` のパス検証順序とリポジトリ内制限の穴 | `realpath -m` 前に `/` 始まり検査、`$repo` 配下全体を一律拒否へ修正 |
| 軽微 1〜6 | 行番号ずれ、`extrinsic_R/T` 表漏れ、契約テスト異常系不足、RAII 復元、`knn` 空クエリ `outside_min` 摂動、`docs/README.md` 最終更新/フェーズ 2 状態 | すべて修正・反映済み(`test_compare_ivox_golden.py` 9/9 PASS) |

修正後の再レビューは未実施(承認前の差分確認で実施可)。

## 8. 判定

判定待ち。
