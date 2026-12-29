# 推定器の部品ゴールデン出力

2026-12-29、人の判断で B の出力 8 件を採用した。初回の候補と、BL-014・BL-016 修正後の B(`818a607`)での候補が全 8 件でビット一致した。出典は [推定器の B 部品試験](../../tests/trace/s7_model_cases.inc)。固定イメージ `point-lio-noetic:pinned`、GCC 9.4.0、Eigen 3.3.7、`OMP_NUM_THREADS=1` で取得した。設定と分岐の定義は [推定器の定義](../../docs/estimator-definition.md) に従う。

| ファイル | 入力 |
| --- | --- |
| `imu-0.bin` | Avia の加速度尺度、非飽和 |
| `imu-1.bin`・`imu-2.bin`・`imu-3.bin` | Ouster の加速度尺度、加速度の飽和境界の直前・同値・直後 |
| `imu-4.bin` | ジャイロと加速度の全軸飽和 |
| `lidar-0.bin`・`lidar-29.bin`・`lidar-30.bin` | 観測行列の有効点数 0・29・30 |

リトルエンディアン。IMU は軸順に `u8` の飽和フラグと `f64` の残差の組を 6 組、その後に状態 42 値と共分散 900 値を `f64` で記録する。LiDAR は `u8` の成否(成功 1、失敗 0)と分岐(0 は 1〜29 点、1 は 30 点以上、2 は 0 点)、状態 42 値、共分散 900 値、残差、Jacobian の順。共分散は 30×30、Jacobian は 1 行 12 値で、両行列は行優先。状態・共分散・残差・Jacobian の各値は `f64`。残差と Jacobian の前にはそれぞれ `u32` の行数を置く。状態の並びは [トレース仕様 §4.1](../../docs/trace-format.md#41-正規の並び)。

解析解で照合するため、部品試験の初期共分散は単位行列、IMU 観測雑音は 1、LiDAR 観測雑音は 0.25 を使う。開発用データの正準設定による照合は別途、B 完全トレースで行う。

書き出し候補は `tests/trace/run_trace_tests.sh` の出力下の `estimator-candidates/` に生成される。照合はリポジトリ直下で `python3 -B tests/trace/compare_estimator_components.py golden/estimator <候補ディレクトリ>` を実行する。正式出力の追加・変更前には人の承認が要る。
