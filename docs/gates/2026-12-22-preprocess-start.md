# ゲート: 前処理の範囲の着手(2026-12-22)

状態: 判定済み(2026-12-28)
判定の基準: [計画書](../rust-reimplementation-verification-plan.md) §6 の5条件(前処理の範囲: S2a・S2b・S3a・S3b)
対象のコミット: `dev` の `7ededf9` 上の作業ブランチ `feat/preprocess-approval`(基準登録 `d2471f1`・ゴールデン正式書き出し `f196e5e` を含む)

手順は [docs/README.md](../README.md) の5節「ゲートの手順」。判定の後は書き換えない。

## 1. 検査スクリプト

`python3 -B tests/docs/check_docs.py`: 終了 0(`checked 42 documents, 0 findings`)。`python3 -B tests/docs/test_check_docs.py`: 終了 0(`Ran 22 tests`, `OK`)。

## 2. 判定の基準ごとの状況

対象範囲は 2026-12-22 のユーザー合意により S2a(`Preprocess::process` + PLIN `CustomMsg`/`PointCloud2` デコード)、S2b(`downsample_frame` = `StableVoxelGrid` + `sort_by_time` + `time_compressing`)、S3a(`ImuProcess::Process`/`IMU_init`)、S3b(`init_attitude`/`ImuProcess::Set_init`)。S1a・S1b はイベントループ、S3c は iVox の範囲。

| 基準(計画書 §6) | 状況 | 根拠 |
| --- | --- | --- |
| 1. モード・座標系・単位・定義が文書になっている | 満たす | [preprocess-definition.md](../preprocess-definition.md)(`timestamp_unit`、Avia/Ouster フィルタ、`p_pre->det_range = 1000.0`、`StableVoxelGrid`/重心、`time_compressing`、`IMU_init`、`Set_init` の 3 分岐と小角条件数)。[state-definition.md](../state-definition.md) と接続 |
| 2. 台帳で B の修正と未解決事項が辿れる | 満たす | 分類済み 6 件(BL-003 仕様固定、BL-007 `80d49a1`、BL-009 `aa219a5`、BL-015 `fe28e4d`、BL-029 `87ae426`、BL-031 `4187b0a`)に加え、仮説 5 件(BL-013・BL-020 は仕様として固定、BL-017・BL-022・BL-024 は範囲外入力として保留)を 2026-12-28 に台帳反映済み([bug-ledger.md](../bug-ledger.md)) |
| 3. L1 テストと L2 差分試験が実行できる | 満たす | L1: `tests/preprocess/preprocess_tests.cpp`(12/12 PASS)。既存回帰: `math_tests` 30/30・`ub_tests` 3/3 PASS。トレース: [trace-b.md](../../agents/plans/trace-b.md) 手順 17 完了。部品ゴールデン: `golden/preprocess/` へ正式書き出し済み(`f196e5e`、5 ファイル `SHA256SUMS`・`run_preprocess_golden.sh check` 通過) |
| 4. 入力・ソース・依存・設定が再現できる | 満たす | `point-lio-noetic:latest` = `:pinned` の ID 一致、`point-lio-rust` 確認済み。開発用 2 本 PLIN は [evaluation-data.md](../evaluation-data.md) の SHA256 と一致(トレース手順 17 実施記録)。`OMP_NUM_THREADS=1`・`--network none`・対象絞りビルドで実行 |
| 5. 合否判定が注入した誤りを検出できる | 満たす | `(a, r)` を [metrics-preregistration.md](../metrics-preregistration.md) 付録に登録済み(`d2471f1`、[preprocess-tolerance-proposal.md](../preprocess-tolerance-proposal.md))。照合器契約テスト(`test_compare_preprocess_golden.py`) 6/6 PASS。正式書き出し後の `golden/preprocess/` に対する本注入確認(`run_preprocess_injections.sh golden/preprocess ~/data/slamrun-runs/preprocess-injections-20261228`)で無注入対照通過＋全 7 障害注入が狙いどおりの部品のみ FAIL を確認 |

## 3. 実績

- 前処理仕様文書 [preprocess-definition.md](../preprocess-definition.md) を作成し、`Set_init` が `rot * tmp_gravity = gravity_` であることと `acos(align_cos)` の小角条件数を実測記録した。
- C++ L1 テスト `tests/preprocess/preprocess_tests.cpp` を追加し、Docker(`point-lio-noetic:pinned`, `--network none`, `OMP_NUM_THREADS=1`)で 12/12 通過を確認した。既存回帰 `math_tests` 30/30・`ub_tests` 3/3 も通過した。
- `(a, r)` 登録案 [preprocess-tolerance-proposal.md](../preprocess-tolerance-proposal.md) を作成した(`s2a_*`・`s2b_downsample` ビット一致、`s3a_imu_init` `64u`、`s3b_init_attitude` `rot` boxminus `64u`・`acc` `64u`・`branch` 完全一致、閾値例外 0)。
- 部品ゴールデン形式 `PLPREG01` v1 の生成器(`preprocess_golden.cpp`)・照合器(`compare_preprocess_golden.py`)・契約テスト(`test_compare_preprocess_golden.py`)・注入確認ツール(`prepare_preprocess_injections.py` / `check_preprocess_injections.py` / `run_preprocess_injections.sh`)を実装した。
- スクラッチ領域(`/tmp/pointlio-preprocess-prep-golden`・`-golden2`)で 5 ファイル(`s2a_avia`: 32 件 18,125 B、`s2a_ouster`: 33 件 35,255 B、`s2b_downsample`: 32 件 35,804 B、`s3a_imu_init`: 32 件 41,028 B、`s3b_init_attitude`: 42 件 6,782 B)を生成し、2 回実行のバイト一致と `check` 一致を確認した。
- 注入確認の初回実行で、`s3b_bl009_mirror`(BL-009 を `-I` 鏡映に戻す注入)が照合器を通過する不具合を発見した(原因: `det(c_rot)`・直交性未検査、および `so3_log_stable` が `k_norm == 0` かつ `c == 0` の反射行列で `(0, 0, 0)` を返していた)。`det3`・`max_ortho_err` 検査と `c > 0.5` ガードを追加し、回帰テスト 3 ケースを追加後、`test_compare_preprocess_golden.py` 6/6 と `run_preprocess_injections.sh` 全 8 モード(無注入対照通過＋7 障害注入が各対象部品のみ FAIL)の通過を確認した。
  - `perturb`: `s2a_avia` 27/32・`s2a_ouster` 31/33・`s2b_downsample` 29/32(残りは空出力のレコード)・`s3a_imu_init` 32/32・`s3b_init_attitude` 42/42 FAIL
  - `s2a_avia_start0`: `s2a_avia` のみ 23/32 FAIL
  - `s2a_ouster_scale`: `s2a_ouster` のみ 31/33 FAIL
  - `s2b_unstable_sort`: `s2b_downsample` のみ 27/32 FAIL
  - `s2b_f32_perturb`: `s2b_downsample` のみ 29/32 FAIL
  - `s3a_f32_accum`: `s3a_imu_init` のみ 32/32 FAIL
  - `s3b_bl009_mirror`: `s3b_init_attitude` のみ 7/42 FAIL(`non_rotation:det=-1`)
- 移植プラン草案 [preprocess.md](../../agents/plans/preprocess.md) を作成した。

## 4. 見通し

- 承認後の専用コミット群:
  1. [metrics-preregistration.md](../metrics-preregistration.md) 付録への前処理 `(a, r)` 登録
  2. `golden/preprocess/` への正式書き出し(`SHA256SUMS` + `README.md`)および `golden/preprocess/` に対する注入確認の本実行
  3. [bug-ledger.md](../bug-ledger.md) の仮説 5 件(BL-013・BL-017・BL-020・BL-022・BL-024)の判定反映
  4. 本ゲートの判定確定と [docs/README.md](../README.md) 1〜2 節の更新
  5. [preprocess.md](../../agents/plans/preprocess.md) の承認後、Rust `pointlio-preprocess` の実装へ着手
- 主なリスク: `s3b_init_attitude` で `acos(align_cos)` の小角/π 近傍条件数が大きいため、C 側で `dot`/`norm` の演算順を Eigen 3.3.7 と一致させる必要がある。

## 5. 判断事項(確定済み)

2026-12-28、人の判断で以下 1〜4 をすべて承認・確定した:

1. **前処理の `(a, r)` 付録登録**: 承認。`d2471f1` で [metrics-preregistration.md](../metrics-preregistration.md) 付録へ登録し、[preprocess-tolerance-proposal.md](../preprocess-tolerance-proposal.md) を承認済みとした。
2. **`golden/preprocess/` の正式書き出し**: 承認。`f196e5e` で `PLPREG01` v1(5 ファイル、合計約 137 KB)をリポジトリ内 `golden/preprocess/` へ書き出し、`README.md`・`SHA256SUMS` とともに専用コミットとした。本注入確認(`~/data/slamrun-runs/preprocess-injections-20261228`)も全 8 モード通過。
3. **台帳仮説 5 件の正式分類・決定**: 承認。BL-013・BL-020 を「仕様として固定」、BL-017・BL-022・BL-024 を「範囲外入力として保留」として [bug-ledger.md](../bug-ledger.md) に反映済み。
4. **着手ゲートの通過判定とプラン承認**: 承認。前処理の範囲を着手可とし、[preprocess.md](../../agents/plans/preprocess.md) を承認済みとした。

## 6. 台帳の滞留と持ち越した未検証事項

前処理に関わる仮説 5 件(起票日 2026-11-01 から 2026-12-22 で 51 日):

| 項目 | 起票 | 提案する扱い |
| --- | --- | --- |
| BL-013 | 2026-11-01 | 仕様として固定(B は変えず `Measures.imu` の積み上がりを再現) |
| BL-020 | 2026-11-01 | 仕様として固定(`i = 1` 開始、`pl_full[i - 1]` との比較を再現) |
| BL-017 | 2026-11-01 | 保留(範囲外入力: 初期化後 `feats_down_size == 0`) |
| BL-022 | 2026-11-01 | 保留(範囲外入力: `point_num > points.size()`) |
| BL-024 | 2026-11-01 | 保留(範囲外入力: `mean_acc.norm() == 0`) |

持ち越した未検証事項:

- 開発用 2 本に対する Rust 実装の L2 トレース再実行(S2a〜S3b)。
- B の変種(V1〜V4)どうしの本範囲の 1 ステップの差。
- 範囲外の経路(`VELO16`、`HESAIxt32`、`cut_frame`、`con_frame`、`space_down_sample: false`、`imu_en: false`、`extrinsic_est_en: true`、big-endian `PointCloud2`)。
- `Set_init` の `align_cos` 小角・π 近傍の精度劣化(今回は仕様どおり記録し、B の変更対象外)。

## 7. レビュー

2026-12-22、文脈を持たない独立サブエージェント(`research` 役割)が、今回作成・変更した文書 5 件・`CMakeLists.txt`・`tests/preprocess/` 一式を実コードおよび正本と照合レビューした。必須 2 件・推奨 5 件・軽微 4 件(承認境界・事実一致への必須指摘なし)。

| 区分 | 指摘 | 対応 |
| --- | --- | --- |
| 必須 1 | `preprocess_tests.cpp`・`preprocess_golden.cpp` の「距離除外前の `pl_full[i]` 書き込み副作用」が値選びの不備で未検査 | `std::nextafter(0.5f, 0.0f)`(blind 未満)の直後に `0.5f`(差 `2.98e-8 < 1e-7`)を置くケースへ修正し、`preprocess_tests`・ゴールデン再生成・注入確認を再実行 |
| 必須 2 | `2.0f + 5e-8f` が `f32` で `2.0f` に丸められ、非ゼロの重複境界が未検査 | `x = 2.0f, y = 5e-8f` へ修正し、再テスト |
| 推奨 1 | `s3b` の `det` / 直交性検査閾値 `1e-12` が提案書に未記載。極小の対称非回転摂動は通過しうる | [preprocess-tolerance-proposal.md](../preprocess-tolerance-proposal.md) §3 に `1e-12` 閾値を明記(固定摂動 `1e-9` は現行で検出済み。対称成分の厳格化は承認時に必要なら追加) |
| 推奨 2 | `s2b_unstable_sort` 注入は `sort_by_time_and_remap` 側のみで、提案書文言が広すぎる | 提案書 §5 の記述を実態に合わせた(`StableVoxelGrid` の入力順加算は L1 と `s2b_f32_perturb` で担保) |
| 推奨 3 | 格子添字オーバーフロー分岐後に `sort_by_time_and_remap` が呼ばれる記述が不足 | [preprocess-definition.md](../preprocess-definition.md) §4.1 に追記 |
| 推奨 4 | Ouster テストの `y = NaN` が間引き位置にあり、`time_unit` の `default` が未検査 | `preprocess_tests.cpp` で `y = NaN` を偶数位置へ移し `time_unit = 99` を追加。`preprocess_golden.cpp` にも `time_unit = 99` を追加(計 33 件) |
| 推奨 5 | `run_preprocess_golden.sh` の `sha256sum *.bin` が不要ファイルを拾いうる | 5 ファイル名を明示列挙へ変更 |
| 軽微 1 | `src/preprocess.cpp`・`src/IMU_Processing.cpp`・`src/laserMapping.cpp` の行番号の 1〜2 行ずれ | `preprocess-definition.md`・`agents/plans/preprocess.md` を実コード行番号へ修正 |
| 軽微 2 | `preprocess-tolerance-proposal.md` §4 の時制ずれ | 本ゲート 3 節へ記録済みと更新 |
| 軽微 3 | `preprocess_tests.cpp` の未使用 `make_cloud`・`sum_gyr` とコメント位置 | 削除・整理 |
| 軽微 4 | `init_attitude` が `kf_input.x_.rot` にも代入する点の補足 | `preprocess-definition.md` §6 に追記 |

修正後の再実行結果: `preprocess_tests` 12/12 PASS、スクラッチ部品ゴールデン再生成・決定性・自己照合 PASS、`run_preprocess_injections.sh` 全 8 モード PASS(`s2a_ouster` 33 件に更新)。修正後の再レビューは未実施(承認前の差分確認で実施可)。

## 8. 判定

2026-12-28、人の判定: 5 節の 1〜4 をすべて承認し、**前処理の範囲の着手ゲートを通過**。`d2471f1` で `(a, r)` 登録、`f196e5e` で `golden/preprocess/` 正式書き出しおよび本注入確認(`~/data/slamrun-runs/preprocess-injections-20261228`)通過、台帳の仮説 5 件を確定反映し、[preprocess.md](../../agents/plans/preprocess.md) を承認済みとした。
