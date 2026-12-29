# iVox のゴールデン出力(L2)

iVox の範囲(`IVox`・`pointBodyToWorld`・S3c・S8)の 5 部品を、固定の入力で動かした C++(B)の出力。Rust(C)は同じ入力を読み、共通照合器で出力を比べる。定義は [ivox-definition.md](../../docs/ivox-definition.md)、基準は [metrics-preregistration.md](../../docs/metrics-preregistration.md) の付録。

## 出所と更新の規則

- 出所: B の C++ ソース(`51b61c2`。BL-010 `fff663e`・BL-012 `86911cb`・BL-018 `c4db749` 反映済み)。
- 生成: 2026-12-29(人の承認による)。`tests/ivox/run_ivox_golden.sh write` を固定イメージ(`point-lio-noetic:pinned`、イメージ ID `sha256:4ffccd043d071a088d7b09e80eb78cbef3b61d777e2b4f146768bac3def2dead`、`OMP_NUM_THREADS=1`、`--network none`、既定ビルド `-O3 -g` = 事前登録 V0)で実行した。生成直後に `tests/ivox/run_ivox_golden.sh check` で全 5 ファイルの `SHA256SUMS` 一致とバイト単位の自己照合通過を確認した。
- 注入確認: `bash tests/ivox/run_ivox_injections.sh golden/ivox ~/data/slamrun-runs/ivox-injections-20261229` を実行し、無注入対照(`baseline`)の全 5 ファイルバイト一致・通過と、全 7 障害注入(`perturb`・`lru_gt_capacity`・`lru_no_splice`・`knn_no_bl010_clear`・`knn_bad_tie_order`・`pbtw_f32_math`・`s8_le_boundary`)が狙いどおりの部品のみを落とすことを確認した。
- 更新: 人の承認を得てから、`tests/ivox/run_ivox_golden.sh write` で書き、理由と実行条件を添えて専用のコミットにする([testing.md](../../agents/rules/testing.md))。**注意**: 第 2 引数(`[ディレクトリ]`)を省略すると確認なしで承認済みの `golden/ivox/` を直接上書きするため、検証目的の書き出しには必ずリポジトリ外の別ディレクトリを指定する。
- 照合: C++(B) の自己照合は `tests/ivox/run_ivox_golden.sh check`(`SHA256SUMS` を確かめた後、同じ入力で計算し直し、ファイルとバイト単位で比べる)。Rust(C)からの生成と照合の入口は `rust/run_ivox_golden.sh <リポジトリ外の新しい出力ディレクトリ>`(詳細は [commands.md](../../agents/commands.md))。共通照合器を単独で呼ぶ場合は `python3 -B tests/ivox/compare_ivox_golden.py golden/ivox <候補ディレクトリ>` を使う。

## ファイル形式

各 `<名前>.bin` は 1 つの部品の全記録。リトルエンディアン。形式は `PLIVXG01` v1。

ヘッダ(20 バイト):

| 位置 | 型 | 内容 |
| --- | --- | --- |
| 0 | `u8[8]` | マジック `PLIVXG01` |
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

各部品のペイロード配置は `tests/ivox/ivox_golden.cpp` および `tests/ivox/compare_ivox_golden.py` が定義する。

## 部品

| 名前 | 部品 ID | 記録数 | ファイルサイズ (bytes) | 対象(C++) |
| --- | --- | --- | --- | --- |
| `ivox_add_lru` | 1 | 33 | 21129 | `IVox::AddPoints`・`Pos2Grid`・LRU/退避・`trace::hash_map` |
| `ivox_knn` | 2 | 36 | 35395 | `IVox::GetClosestPoint` 多点版・`KNNPointByCondition`・`distance2` |
| `point_body_to_world` | 3 | 32 | 16116 | `pointBodyToWorld`(`extrinsic_est_en: false`, `use_imu_as_input: false`) |
| `s3c_init_map` | 4 | 24 | 23857 | `init_map_frame` |
| `s8_map_incremental` | 5 | 33 | 31409 | `MapIncremental` |
