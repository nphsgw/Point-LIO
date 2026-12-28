# ハーネス判定(T1〜T14): 条件5の注入による確認

対象は、未記録だった T1・T3・T4・T11・T13 の注入による確認、および T10(姿勢数・隣接並進 > 10 m)・T12(捨て件数 `loop back`)の未確認分岐。既存の T2・T5・T6・T7・T8・T10(NaN)・T12(種別列)・T14 の確認は [ros-free-harness.md](../agents/plans/ros-free-harness.md) §10 と計画書の「既存の資産の分類」にある(T9 は計測で合否にしない)。

## 道具と実行方法

```bash
bash tests/harness/run_harness_injections.sh /home/yukihasegawa/data/slamrun-runs/harness-injections-20261228
```

- 出力先にはリポジトリ外の新しい空ディレクトリを指定する。スクリプトは `point-lio-noetic:latest` が `point-lio-noetic:pinned` と同一イメージ ID であること、および開発用 2 bag・2 `.plin` の SHA256 が [evaluation-data.md](evaluation-data.md) と一致することを最初に検査する。
- `~/data/slamrun` と `~/data/slamrun-input` は常に `:ro` でマウントし、T1・T3・T4 の一時出力(symlink および改変 `.plin`、`.t3` 一時ファイル)は出力ディレクトリ内に置く。
- T13 の注入には `tests/harness/harness_tests.cpp` に追加した環境変数 `MUTATE`(`t13_time`・`t13_col`・`t13_line`・`t13_odom_size`)を使う。`MUTATE` 未設定時の挙動は変えない。

| 対象 | 注入 | 改変内容 | 期待する検出 |
| --- | --- | --- | --- |
| T1 | `t1_drop_record` | `avia-quick-shack.plin` の末尾レコード1件を削除 | 終了非0、`AssertionError` |
| T3 | `t3_byte_flip` | `avia-quick-shack.plin` 先頭レコードのペイロード1ビットを反転 | 終了非0、`AssertionError` |
| T4 | `t4_imu_stamp_back` | `avia-quick-shack.plin` の2件目 IMU の `st_sec` を1件目 − 1 秒に変更 | 終了非0、`header stamp goes back (kind 1)` |
| T4 | `t4_lidar_stamp_back` | `avia-quick-shack.plin` の2件目 LiDAR の `st_sec` を1件目 − 1 秒に変更 | 終了非0、`header stamp goes back (kind 3)` |
| T11 | `t11_value_mismatch` | `params.txt` の `p_pre->blind` を `0.75` に変更 | 終了非0、`FAIL T11 avia-quick-shack` |
| T11 | `t11_missing_key` | `params.txt` の末尾1行を削除(55行 vs 56行) | 終了非0、`offline=55 expected=56` |
| T13 | `t13_time` | `traj.tum` 1行目の時刻を +100 ns ずらす | 終了非0、`time differs from lidar_end_time` |
| T13 | `t13_col` | `traj.tum` 1行目の列 5(`qx`)と列 8(`qw`)を入れ替える | 終了非0、`column ` |
| T13 | `t13_line` | `traj.tum` の末尾1行を削除(2行) | 終了非0、`expected 3 lines` |
| T13 | `t13_odom_size` | `odom.bin` の末尾8バイトを切り詰める | 終了非0、`odom.bin size` |
| T10 | `t10_pose_count` | `traj.tum` の末尾1行と `odom.bin` の末尾1レコード(352 B)を削除 | 終了非0、`pose count 486 outside [487, 487]` |
| T10 | `t10_jump_gt_10m` | `traj.tum` 10行目の `x` に +15.0 m 加算 | 終了非0、`adjacent translation exceeds 10 m` |
| T12 | `t12_lidar_loop_back` | `run.log` に `lidar loop back` を1行追記 | 終了非0、`dropped counts differ` |
| T12 | `t12_imu_loop_back` | `run.log` に `imu loop back` を1行追記 | 終了非0、`dropped counts differ` |

## 検証結果

2026-12-28、`dev`(`8b49a38`)から切った `feat/phase0-completion` ブランチ上で、`tests/harness/harness_tests.cpp` と `tests/harness/run_harness_injections.sh` を追加した状態(`git_dirty=3`: `harness_tests.cpp`・`run_harness_injections.sh`・未追跡 `rust/target/`)で実施し、無注入対照5件・注入14件のすべてが期待どおりに通過/検出した。

- 記録先: `~/data/slamrun-runs/harness-injections-20261228`(`summary.log`、`git_status.txt`、`git_diff.patch`、各ケースのログ)
- イメージ: `point-lio-noetic:latest`(= `:pinned`、`sha256:4ffccd043d071a088d7b09e80eb78cbef3b61d777e2b4f146768bac3def2dead`)
- スレッド数: `OMP_NUM_THREADS=1`
- 評価データ SHA256: 開発用2 bag・2 `.plin` すべて [evaluation-data.md](evaluation-data.md) と一致(`OK`)
- 対照(すべて終了 0): `ctrl_extract_t1_t3_t4`、`ctrl_t11`、`ctrl_t10`、`ctrl_t12`、`t13_clean`

| ケース | 終了コード | 検出した出力(抜粋) |
| --- | --- | --- |
| `t13_time` | 1 | `FAIL: time differs from lidar_end_time by 99.605469 ns` |
| `t13_col` | 1 | `FAIL: column 4 differs` |
| `t13_line` | 1 | `FAIL: expected 3 lines, got 2` |
| `t13_odom_size` | 1 | `FAIL: odom.bin size` |
| `t1_drop_record` | 1 | `AssertionError: {'imu': 9952, 'lidar': 491} != {'imu': 9953, 'lidar': 491}` |
| `t3_byte_flip` | 1 | `AssertionError: 'cf90642183710ed725a3402296796eceec53088d77b362da2c38b2b1a404ac29' != 'c64d90bb885ec968cfa698a8b49e509b2c4cfed5ea2582ea4047d10811275c46'` |
| `t4_imu_stamp_back` | 1 | `AssertionError: 360207198020 not greater than or equal to 361202197600 : header stamp goes back (kind 1)` |
| `t4_lidar_stamp_back` | 1 | `AssertionError: 360299767810 not greater than or equal to 361199932210 : header stamp goes back (kind 3)` |
| `t11_value_mismatch` | 1 | `FAIL T11 avia-quick-shack` |
| `t11_missing_key` | 1 | `keys: ros=56 offline=55 expected=56` |
| `t10_pose_count` | 1 | `FAIL: .../t10_count pose count 486 outside [487, 487]` |
| `t10_jump_gt_10m` | 1 | `FAIL: .../t10_jump adjacent translation exceeds 10 m` |
| `t12_lidar_loop_back` | 1 | `FAIL: dropped counts differ` |
| `t12_imu_loop_back` | 1 | `FAIL: dropped counts differ` |

## 未検証の範囲

- `ouster-nc-quad-easy` に対する T1・T4・T10・T11・T12 の注入(T3 の無注入対照では ouster も再抽出して一致を確認)。
- T10 における状態共分散・全状態の NaN/Inf 検出(出力の共分散は BL-004 で常に 0 のため、トレース側で検査)。
- `t12` のログ欠損(空ファイルで `(0, 0) == (0, 0)` になり得る)など、手順6の差分レビュー([ros-free-harness.md](../agents/plans/ros-free-harness.md) §11)で挙がった抜け穴。
- 評価データ・許容誤差・`src/` 本体のコードは変更していない。
