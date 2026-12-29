# ゲート: iVox の範囲の着手(2026-12-29)

状態: 判定済み(2026-12-29)
判定の基準: [計画書](../rust-reimplementation-verification-plan.md) §6 の5条件(iVox の範囲: `IVox`・`pointBodyToWorld`・S3c・S8)
対象のコミット: `dev` の `3b06a83` 上の作業ブランチ `feat/ivox-approval`(準備修正 `f9870b3`・基準登録 `51b61c2`・ゴールデン正式書き出し `e62e05e` を含む)

手順は [docs/README.md](../README.md) の5節「ゲートの手順」。判定の後は書き換えない。

## 1. 検査スクリプト

確定時点(第 1 段階修正 `f9870b3`・基準登録 `51b61c2`・`golden/ivox/` 正式書き出し `e62e05e`、一時証跡ディレクトリ: `<appDataDir>/brain/3b500233-53a7-4c17-9e16-7d0209cf2113/scratch/ivox-gate-stage1/evidence/` および `ivox-gate-stage1-r3fix/evidence/`、`evidence.py --verify` 全件通過):

- `python3 -B tests/docs/check_docs.py`: 終了 0(`checked 52 documents, 0 findings`)
- `python3 -B tests/docs/test_check_docs.py`: 終了 0(`Ran 22 tests`, `OK`)
- `python3 -B tests/docs/check_agent_config.py`: 終了 0(`agent configuration: OK`)
- `python3 -B tests/ivox/test_compare_ivox_golden.py`: 終了 0(`Ran 9 tests`, `OK`。Docker 固定イメージ内 Python 3.8 でも `9/9 OK`)
- `tests/ivox/run_ivox_golden.sh check`: 終了 0(`golden/ivox/` 全 5 ファイル `SHA256SUMS` 一致・バイト単位自己照合 OK、計 127,906 B)
- `bash tests/ivox/run_ivox_injections.sh golden/ivox ~/data/slamrun-runs/ivox-injections-20261229`: 終了 0(本注入確認・全 8 モード OK)

## 2. 判定の基準ごとの状況

対象範囲は `IVox<3, DEFAULT>`(`AddPoints`・`Pos2Grid`・LRU/退避・`GetClosestPoint`・`hash_map`)、`pointBodyToWorld`、S3c(`init_map_frame`)、S8(`MapIncremental`)。S7 の観測モデル(`esti_plane`・EKF 更新)は推定器、S8 呼出条件(`feats_down_size > 4`)とフレーム制御はイベントループの範囲。

| 基準(計画書 §6) | 状況 | 根拠 |
| --- | --- | --- |
| 1. モード・座標系・単位・定義が文書になっている | 満たす | [ivox-definition.md](../ivox-definition.md)(正準設定・外部パラメータ・座標系 `L → I → W`・単位 `m`/`m²`、`inv_resolution_ = float(1.0 / double(res))`、`Pos2Grid`、`>= capacity` 退避、LRU 更新、`distance2` 右結合・BL-010/012、`hash_map`、`pointBodyToWorld` Eigen 3.3.7 V0 積和順(`rust/pointlio-math/src/linalg.rs` の `mul_vec3` 同一)、S3c、`MapIncremental` の `f32` 実除算と厳密 `<` を GCC 9.4.0・Eigen 3.3.7 で実測確認)。[state-definition.md](../state-definition.md) と接続 |
| 2. 台帳で B の修正と未解決事項が辿れる | 満たす | 分類済み 4 件(BL-010 `fff663e`、BL-012 `86911cb`、BL-018 `c4db749`、BL-028 保留)に加え、仮説 2 件(BL-021 分類 `(b)` 確定・仕様として固定、BL-026 分類 `(a)` 確定・範囲外保留)を 2026-12-29 に台帳反映済み([bug-ledger.md](../bug-ledger.md)) |
| 3. L1 テストと L2 差分試験が実行できる | 満たす | L1: `tests/ivox/ivox_tests.cpp`(11/11 PASS。`distance2` 右結合・`pointBodyToWorld` 行別結合順/`f64` 精度・`Pos2Grid` `4.5f` 分離・単一セル `K+4` 切り詰め・`hash_map` 手組みバイト列照合を含む)。既存回帰(前回 `366da60` 確認): `math_tests` 30/30・`ub_tests` 3/3・`preprocess_tests` 12/12 PASS。トレース: [trace-b.md](../../agents/plans/trace-b.md) 手順 17 完了。部品ゴールデン: `golden/ivox/` へ正式書き出し済み(`e62e05e`、5 ファイル計 127,906 B、`SHA256SUMS`・`run_ivox_golden.sh check` 通過) |
| 4. 入力・ソース・依存・設定が再現できる | 満たす | `point-lio-noetic:latest` = `:pinned`(`sha256:4ffccd04…`)の一致および `point-lio-rust`(`sha256:1aec8ce2…`)を確認済み。`OMP_NUM_THREADS=1`・`--network none`・対象絞りビルドで実行。照合器・契約テストの Python 3.8 互換確認済み |
| 5. 合否判定が注入した誤りを検出できる | 満たす | `(a, r)` を [metrics-preregistration.md](../metrics-preregistration.md) 付録に登録済み(`51b61c2`、[ivox-tolerance-proposal.md](../ivox-tolerance-proposal.md))。照合器契約テスト(`test_compare_ivox_golden.py`) 9/9 PASS。正式書き出し後の `golden/ivox/` に対する本注入確認(`~/data/slamrun-runs/ivox-injections-20261229`)で無注入対照通過＋全 7 障害注入が狙いどおりの部品のみ FAIL(終了コード・5 部品網羅検査含む)を確認 |

## 3. 実績

- iVox 仕様文書 [ivox-definition.md](../ivox-definition.md) を作成し、固定イメージ(`point-lio-noetic:pinned`、GCC 9.4.0・Eigen 3.3.7 V0 `-O3 -g`)で以下を実測確認した:
  - `MapIncremental` の `((p / filter_size_map_min).array().floor() + 0.5) * filter_size_map_min` が `f32` 実除算(逆数乗算・`f64` 除算のいずれとも異なる。`filter_size_map_min = 0.3, v = 4.5f` で分離確認)かつ `fabs(float)` が `double` 昇格の厳密 `<` 比較であること。
  - `distance2`(`Eigen::Vector3f::squaredNorm()`)が右結合 `dx*dx + (dy*dy + dz*dz)` であること(`tests/ivox/ivox_tests.cpp` `Distance2IsRightAssociativeBitExact`)。
  - `pointBodyToWorld` の内側・外側の両 3×3 行列ベクトル積が `rust/pointlio-math/src/linalg.rs` の `mul_vec3` と同一(行 0・1 左結合、行 2 右結合)かつ `f64` 精度であること(`tests/ivox/ivox_tests.cpp` `PointBodyToWorldF64PrecisionAndRowAssociationBitExact`)。
- C++ L1 テスト `tests/ivox/ivox_tests.cpp` を追加・補強し、Docker(`point-lio-noetic:pinned`, `--network none`, `OMP_NUM_THREADS=1`)で **11/11 PASS**(警告 0)を確認した。既存回帰 `math_tests` 30/30・`ub_tests` 3/3・`preprocess_tests` 12/12 は `366da60` 時点で通過確認済み(`src/`・`include/` 非変更)。
- `(a, r)` 登録案 [ivox-tolerance-proposal.md](../ivox-tolerance-proposal.md) を作成・更新した(5 部品すべて離散完全一致・`f32`/`f64` ビット一致、閾値例外 0。J1・J7 注記反映済み)。
- 部品ゴールデン形式 `PLIVXG01` v1 の生成器(`ivox_golden.cpp`、実行時の注入分岐 `PL_IVOX_INJECTION` 非混入・置換マーカーコメントのみ)・照合器(`compare_ivox_golden.py`、Python 3.8 互換)・契約テスト(`test_compare_ivox_golden.py` 9/9 PASS、ホスト・Docker Python 3.8 両方)・注入確認ツール(`prepare_ivox_injections.py` / `check_ivox_injections.py` / `run_ivox_injections.sh`)を実装・修正した。
- 第 1 段階(R3 修正後)再検証で、スクラッチ領域(`scratch/ivox-gate-stage1-r3fix/scratch-golden1`・`-golden2`)で 5 ファイル(`ivox_add_lru`: 33 件 21,129 B、`ivox_knn`: 36 件 35,395 B、`point_body_to_world`: 32 件 16,116 B、`s3c_init_map`: 24 件 23,857 B、`s8_map_incremental`: 33 件 31,409 B、計 **127,906 B(約 125 KiB)**)を生成し、2 回実行のバイト一致(`diff -rq` 0 差)を確認した(直前の `127,890 B` に対する `run_ivox_golden.sh check` も終了 0)。
- スクラッチ基準に対する注入確認(`run_ivox_injections.sh`)で、全 8 モード(終了コード一致＋全 5 部品網羅検査含む)の通過を確認した:
  - `baseline`: 全 5 部品 PASS(rc=0)
  - `perturb`: `ivox_add_lru` 33/33・`ivox_knn` 30/36・`point_body_to_world` 31/32・`s3c_init_map` 24/24・`s8_map_incremental` 33/33 FAIL(rc=1)
  - `lru_gt_capacity`: `ivox_add_lru` 27/33・`s3c_init_map` 4/24・`s8_map_incremental` 1/33 FAIL(rc=1)
  - `lru_no_splice`: `ivox_add_lru` 23/33・`s8_map_incremental` 3/33 FAIL(rc=1)
  - `knn_no_bl010_clear`: `ivox_knn` 35/36 FAIL(rc=1)
  - `knn_bad_tie_order`: `ivox_knn` 9/36 FAIL(rc=1)
  - `pbtw_f32_math`: `point_body_to_world` 31/32・`s3c_init_map` 19/24 FAIL(rc=1)
  - `s8_le_boundary`: `s8_map_incremental` 1/33 FAIL(rc=1)
- 移植プラン草案 [ivox.md](../../agents/plans/ivox.md) を作成・更新した。

## 4. 見通し

- 承認後の専用コミット群(第 2 段階):
  1. [metrics-preregistration.md](../metrics-preregistration.md) 付録への iVox `(a, r)` 登録(J1・J7 注記を含む)、[ivox-tolerance-proposal.md](../ivox-tolerance-proposal.md) 状態行更新
  2. `golden/ivox/` への正式書き出し(`SHA256SUMS` + `README.md`)、`docs/README.md` 3 節への `golden/ivox/README.md` 登録、`agents/commands.md` 更新、および `golden/ivox/` に対する注入確認の本実行
  3. [bug-ledger.md](../bug-ledger.md) の仮説 2 件(BL-021・BL-026)の判定反映(証拠欄の起票時行番号注記を含む)
  4. 本ゲートの判定確定(状態行・8 節・対象コミットの具体ハッシュ)、[docs/README.md](../README.md) 1〜2 節・4 節・「最終更新」、および [ivox.md](../../agents/plans/ivox.md) の `状態: 承認済み` を同一コミットで更新し、`check_docs.py` 0 findings を確認
  5. Rust `pointlio-ivox` の実装へ着手
- 主なリスク: なし(`IVox` のアルゴリズム・演算順は実測で固定済み。Rust では `unsafe` 0 行で O(1) LRU splice・退避を実現するためインデックス管理の双方向リストを使う)。

## 5. 判断事項(確定済み)

2026-12-29、人の判断で以下 1〜4 をすべて承認・確定した:

1. **iVox の `(a, r)` 付録登録**: 承認。`51b61c2` で [metrics-preregistration.md](../metrics-preregistration.md) 付録へ登録し(J1・J7 注記を含む)、[ivox-tolerance-proposal.md](../ivox-tolerance-proposal.md) を承認済みとした。
2. **`golden/ivox/` の正式書き出し**: 承認。`e62e05e` で `PLIVXG01` v1(5 ファイル、合計 127,906 B)をリポジトリ内 `golden/ivox/` へ書き出し、`README.md`・`SHA256SUMS`・`docs/README.md` 3 節・`agents/commands.md` 更新とともに専用コミットとした。`run_ivox_golden.sh check` および本注入確認(`~/data/slamrun-runs/ivox-injections-20261229`)も全 8 モード通過。
3. **台帳仮説 2 件の正式分類・決定**: 承認。BL-021 を分類 `(b)`・仕様として固定、BL-026 を分類 `(a)`・範囲外保留として [bug-ledger.md](../bug-ledger.md) に反映済み。
4. **着手ゲートの通過判定とプラン承認**: 承認。iVox の範囲を着手可とし、[ivox.md](../../agents/plans/ivox.md) および [ivox-definition.md](../ivox-definition.md) を承認済みとした。

## 6. 台帳の滞留と持ち越した未検証事項

iVox に関わる仮説 2 件(起票日 2026-11-01 から 2026-12-29 で 58 日):

| 項目 | 起票 | 提案する扱い |
| --- | --- | --- |
| BL-021 | 2026-11-01 | 分類 `(b)` 確定・仕様として固定(C は `Point4(x, y, z, intensity)` のみを保持) |
| BL-026 | 2026-11-01 | 分類 `(a)` 確定・保留(範囲外: ROS `/Laser_map` パブリッシュ経路のみ) |

持ち越した未検証事項:

- 開発用 2 本に対する Rust 実装の L2 トレース再実行(S3c・S7 近傍・S8)。
- B の変種(V1〜V4)どうしの本範囲の 1 ステップの差。
- 既定容量 1,000,000 セルに到達する長時間の退避挙動(開発用 2 本では未到達、小容量の L1・部品ゴールデンで検証)。
- 範囲外の経路(`IVoxNodePhc`、`GetClosestPoint` 単点版/点群版、`Pos2Grid_`、`StatGridPoints`、`less_vec`、`publish_init_map`、`extrinsic_est_en: true`、`use_imu_as_input: true`)。

## 7. レビュー

2026-12-29、文脈を持たない独立 subagent(`iVox Prep Reviewer`、`research` 役割)が、今回作成・変更した文書・`CMakeLists.txt`・`tests/ivox/` 一式を実コードおよび正本と照合レビューした。**必須 5 件・推奨 7 件・軽微 6 件**が指摘され(承認境界違反なし)、全 18 件を修正して L1・スクラッチゴールデン・全 8 モード注入確認・文書整合検査を再通過した。

| 区分 | 指摘 | 対応 |
| --- | --- | --- |
| 必須 1 | `docs/ivox-definition.md:25` のバッククォート付き 1000000 が `check_docs.py` D2 失敗 | `1,000,000` へ修正し `check_docs.py` 0 findings を確認 |
| 必須 2 | PID 上限検査が `>= NONE` (`src/trace.h:155`)と実コード(`> NONE`, `src/trace.h:155`・`src/trace.cpp:185-188`)で off-by-one | 実コードどおり `count > uint64_t(NONE) - next_pid_` と行番号へ修正(初回記載の行番号誤記を 2026-12-29 監査で修正) |
| 必須 3 | Eigen 3.3.7 V0 の加算順(`distance2` 未実測、`pointBodyToWorld` 行 2 の右結合誤記) | 固定イメージで非結合入力により実測し、`distance2` 右結合および `pointBodyToWorld` 行 0・1 左結合・行 2 右結合を仕様・提案書・プランへ統一反映 |
| 必須 4 | `s3c_init_map` の固定摂動が `world[0].x` 固定で最大 `|b|` 成分探索でない | 全 `world` 点の `x, y, z` 最大 `|b|` 成分探索(`perturb_max_xyz_4ulp`)へ統一 |
| 必須 5 | `check_ivox_injections.py` が期待終了コードと 5 部品全出力網羅を未検査 | `expected_rc` 一致および `seen == ALL_COMPONENTS` 検査を追加 |
| 推奨 1 | `gen_s3c_init_map` の空フレーム生成(`idx == 0`)が `idx % 4 == 0` に吸われ死コード | `idx > 0 && idx % 4 == 0` へ修正し `idx == 0` で空フレーム生成を有効化 |
| 推奨 2 | 提案書 §3 にトレース S7/S8 へ存在しない部品ゴールデン固有項目が混在 | 部品ゴールデン固有項目とトレース S7/S8 項目を明記分離 |
| 推奨 3 | `s8` の `lru_no_splice` がランダム依存、L1 の厳密等号・`f32` 実除算分離が不足 | `gen_s8_map_incremental` に決定的再アクセスケース(`idx == 2`)と `filter_size_map_min = 0.3, v = 4.5f` 分離を追加し、L1 も厳密等号＋`v = 4.5f` 分離へ補強 |
| 推奨 4 | `ivox_golden.cpp` 正規ビルドに `PL_IVOX_INJECTION` 分岐が常時混入 | 注入分岐を `prepare_ivox_injections.py` のオーバーレイパッチ側へ完全分離 |
| 推奨 5 | プラン §3.4 の S8 復元手順と §3.2 の `InitMapAccumulator` 再蓄積契約が未明記 | S7 OUT `PW` + `pid -> Point4` テーブル復元・S8 IN ハッシュ照合・再蓄積可能を追記 |
| 推奨 6 | 判断待ち 3 に BL-021・BL-026 の分類確定案(`(c) → (b)`, `(a)`)が未記載 | 5 節・6 節に分類と決定の両方を明記 |
| 推奨 7 | `run_ivox_injections.sh` のパス検証順序とリポジトリ内制限の穴 | `realpath -m` 前に `/` 始まり検査、`$repo` 配下全体を一律拒否へ修正 |
| 軽微 1〜6 | 行番号ずれ、`extrinsic_R/T` 表漏れ、契約テスト異常系不足、RAII 復元、`knn` 空クエリ `outside_min` 摂動、`docs/README.md` 最終更新/フェーズ 2 状態 | すべて修正・反映済み(`test_compare_ivox_golden.py` 9/9 PASS) |

### 独立レビュー(修正後)・文書監査(2026-12-29、基点 `3b06a83`)

- **独立レビュー(`reviewer` × 2 並列、経緯抜き)**: 文書・プラン系は必須 0・推奨 6・軽微 2、テスト・注入系は必須 1(`tests/ivox/ivox_golden.cpp:346-348` の `std::isfinite(outside_min)`)・推奨 5・軽微 4。
- **文書監査(`doc-auditor` × 3 観点並列)**: 事実との一致は要判断 1・非判断 5(危険な操作 0)、文書どうしは要判断 6・非判断 11、読み手は要判断 0・非判断 13。
- **人の判断(2026-12-29)**: `G1: A / G2: A / G3: A / G4: BL-021=A, BL-026=A / G5: A`、`J2〜J7: すべて (1)`、`N1〜N19 すべて反映` を承認。
- **第 1 段階の反映**: 必須 M-1(`outside_min != +∞`)、J1(`ivox-tolerance-proposal.md`)、J2(`ivox_tests.cpp` の非結合演算順・`f64` 精度ビット一致 L1)、J3〜J6(`bug-ledger.md` 冒頭・計画書・`docs/README.md` 正本分離と同期)、N1〜N19(`ivox_golden.cpp` `idx == 1,2` 近傍修正・`resolution_ = 0.3f` 境界・S3c 再呼出契約・S8 全点抑止、`HashMap` 手組みバイト列照合・単一セル `K+4` 切り詰め、スクリプト絶対パス化・`trap chown`・`git diff HEAD`、Python 3.8 互換、`mul_vec3` 参照修正、プラン §3.4/§5/§6/§7 補強、行番号一括修正、正本一元化・表記統一、`commands.md` 範囲別整理、マージ済み 4 ブランチ削除。`nphsgw/refactor-review-and-test` は別 worktree 使用中のため残置)を反映し、全 12 件の証跡検証を通過した。
- **第 2 段階へ持ち越し**: `metrics-preregistration.md` 付録登録(G2・J7 注記)、`golden/ivox/` 正式書き出しと本注入確認(G3)、`bug-ledger.md` BL-021・BL-026 判定反映(G4・N16)、本ゲート確定・`docs/README.md`・`ivox.md` 承認済み化(G5)。

### 修正差分の独立再レビュー(R3、2026-12-29、`3b06a83` + `changes.patch` 14 ファイル)

- **結果**: 必須 1・推奨 3・軽微 3(未承認ファイルはいずれもパッチ非変更を確認)。
- **必須 M-1**: `ivox_golden.cpp` `idx == 32` の `{±0.3f, ±0.9f, ±1.5f, ±3.0f}` が `pt * inv_resolution_` と `f32` `pt / 0.3f` を分離しない → `4.5f`(`15` vs `14`)・`-4.5f` を追加し、`ivox_tests.cpp` の `Pos2Grid` テストにも `4.5f` 分離アサーションを追加して Docker で 11/11 PASS・スクラッチゴールデン 2 回一致(`127,906 B`)・8 モード注入確認全 OK を再通過。
- **推奨 R-1**: トレース S7 検証に `distances`・`next_distance`・`outside_distance` が未記載 → `ivox-tolerance-proposal.md` §3 と `agents/plans/ivox.md` §3.4・§5 へ追記。
- **推奨 R-2**: `prepare_ivox_injections.py` の `perturb knn` が `next_dist`/`outside_min` を探索せず `std::isfinite` も残存 → 3 者から最大 `|b|` 探索および `outside_min != +∞` へ統一し、8 モード注入確認を再通過。
- **推奨 R-3 / 軽微 L-1〜L-3**: `check_workspace.py` 件数同期(15 パス)、`docs/README.md` Mermaid 図凡例統一、`evidence.py` 証跡パス明記、`実行時の注入分岐非混入(置換マーカーコメントのみ)` 明確化をすべて反映済み。
- **未実施**: R3 修正後の追加差分(上記 M-1/R-1〜R-3/L-1〜L-3)に対する再々レビュー。

## 8. 判定

2026-12-29、人の判定: 5 節の 1〜4 をすべて承認し、**iVox の範囲の着手ゲートを通過**。`51b61c2` で `(a, r)` を登録、`e62e05e` で `golden/ivox/` を正式書き出しし本注入確認(`~/data/slamrun-runs/ivox-injections-20261229`)を通過、台帳の仮説 2 件(BL-021・BL-026)を確定反映し、[ivox.md](../../agents/plans/ivox.md) を承認済みとした。
