# 前処理のゴールデン出力(L2)

前処理の範囲(S2a・S2b・S3a・S3b)の 5 部品を、固定の入力で動かした C++(B)の出力。Rust(C)は同じ入力を読み、共通照合器で出力を比べる。定義は [preprocess-definition.md](../../docs/preprocess-definition.md)、基準は [metrics-preregistration.md](../../docs/metrics-preregistration.md) の付録。

## 出所と更新の規則

- 出所: B の C++ ソース(`7ededf9`。BL-007 `80d49a1`・BL-009 `aa219a5`・BL-015 `fe28e4d`・BL-029 `87ae426`・BL-031 `4187b0a` 反映済み)。
- 生成: 2026-12-28(人の承認による)。`tests/preprocess/run_preprocess_golden.sh write` を固定イメージ(`point-lio-noetic:pinned`、イメージ ID `sha256:4ffccd043d071a088d7b09e80eb78cbef3b61d777e2b4f146768bac3def2dead`、`OMP_NUM_THREADS=1`、`--network none`、既定ビルド `-O3 -g` = 事前登録 V0)で実行した。生成直後に `tests/preprocess/run_preprocess_golden.sh check` で全 5 ファイルの `SHA256SUMS` 一致とバイト単位の自己照合通過を確認した。
- 注入確認: `bash tests/preprocess/run_preprocess_injections.sh golden/preprocess ~/data/slamrun-runs/preprocess-injections-20261228` を実行し、無注入対照(`baseline`)の全 5 ファイルバイト一致・通過と、全 7 障害注入(`perturb`・`s2a_avia_start0`・`s2a_ouster_scale`・`s2b_unstable_sort`・`s2b_f32_perturb`・`s3a_f32_accum`・`s3b_bl009_mirror`)が狙いどおりの部品のみを落とすことを確認した。
- 更新: 人の承認を得てから、`tests/preprocess/run_preprocess_golden.sh write` で書き、理由と実行条件を添えて専用のコミットにする([testing.md](../../agents/rules/testing.md))。**注意**: 第 2 引数(`[ディレクトリ]`)を省略すると確認なしで承認済みの `golden/preprocess/` を直接上書きするため、検証目的の書き出しには必ずリポジトリ外の別ディレクトリを指定する。
- 照合: C++(B) の自己照合は `tests/preprocess/run_preprocess_golden.sh check`(`SHA256SUMS` を確かめた後、同じ入力で計算し直し、ファイルとバイト単位で比べる)。Rust(C)からの生成と照合の入口は `rust/run_preprocess_golden.sh <リポジトリ外の新しい出力ディレクトリ>`(前提: Docker イメージ `point-lio-rust`、`golden/preprocess/SHA256SUMS` 一致。詳細は [AGENTS.md](../../AGENTS.md) の「Rust 前処理ゴールデン・実トレース照合」)。共通照合器を単独で呼ぶ場合は `python3 -B tests/preprocess/compare_preprocess_golden.py golden/preprocess <候補ディレクトリ>` を使う。

## ファイル形式

各 `<名前>.bin` は 1 つの部品の全記録。リトルエンディアン。形式は `PLPREG01` v1。

ヘッダ(20 バイト):

| 位置 | 型 | 内容 |
| --- | --- | --- |
| 0 | `u8[8]` | マジック `PLPREG01` |
| 8 | `u32` | 版。`1` |
| 12 | `u32` | 部品 ID(1〜5) |
| 16 | `u32` | 記録数 N |

ヘッダに続けて N 件の記録が並ぶ。各記録は次の可変長レコード:

| 順序 | 型 | 内容 |
| --- | --- | --- |
| 1 | `u32` | `in_len`(入力バイト数) |
| 2 | `u8[in_len]` | 入力ペイロード |
| 3 | `u32` | `out_len`(出力バイト数) |
| 4 | `u8[out_len]` | 出力ペイロード |

各部品のペイロード配置は `tests/preprocess/preprocess_golden.cpp` および `tests/preprocess/compare_preprocess_golden.py` が定義する。

## 部品

| 名前 | 部品 ID | 記録数 | ファイルサイズ (bytes) | 対象(C++) |
| --- | --- | --- | --- | --- |
| `s2a_avia` | 1 | 32 | 18125 | `Preprocess::avia_handler` |
| `s2a_ouster` | 2 | 33 | 35255 | `Preprocess::oust64_handler` |
| `s2b_downsample` | 3 | 32 | 35804 | `StableVoxelGrid`・`sort_by_time_and_remap`・`time_compressing` |
| `s3a_imu_init` | 4 | 32 | 41028 | `ImuProcess::Process`・`IMU_init` |
| `s3b_init_attitude` | 5 | 42 | 6782 | `init_attitude`・`ImuProcess::Set_init` |
