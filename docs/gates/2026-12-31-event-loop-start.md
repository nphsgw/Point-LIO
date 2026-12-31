# ゲート: イベントループの着手(2026-12-31)

状態: 判定済み(2026-12-31)
判定の基準: [計画書 §6](../rust-reimplementation-verification-plan.md)
対象のコミット: dev の `c579f5f` を基点とした着手準備。B 本体の変更なし。

## 1. 検査スクリプト

`python3 -B tests/docs/check_docs.py` は62文書・指摘0件、`python3 -B tests/docs/test_check_docs.py` は22件成功。ともに終了0。

## 2. 判定の基準ごとの状況

| 条件 | 状況 | 根拠 |
| --- | --- | --- |
| 1 定義 | 満たす | [プラン §3](../../agents/plans/event-loop.md)、[状態の定義](../state-definition.md)、[入力](../harness-input-format.md)、[v6 §4](../trace-format.md) |
| 2 台帳 | 満たす | [台帳](../bug-ledger.md)の BL-002・004・007・013〜017・019・021・023〜027。初期化中の IMU 累積を維持し、空フレームでは初期化中の BL-015 と処理中の BL-017 を区別。BL-016 の上限と BL-024 の ZeroMeanAcc を維持。未分類の扱いは6節 |
| 3 L1・L2 | 満たす | [ハーネス](../../agents/plans/ros-free-harness.md)の T5・6・13、[トレース試験](../../agents/records/trace-b.md)の出力、同期、時刻、異常終端試験。下記の完全トレースを L2 基準として使用 |
| 4 再現 | 満たす | [評価データ](../evaluation-data.md)の開発用 bag と PLIN 各2本で SHA256 一致。固定 noetic `sha256:4ffccd043d07…`、Rust `sha256:1aec8ce20e45…`、V0、OMP_NUM_THREADS=1。設定は eval/config/canonical、Cargo.lock と rust-toolchain.toml は基点のもの |
| 5 注入 | 満たす | [B 実施記録](../../agents/records/trace-b.md)の J1 時刻・欠落・順序、J2 の直前出力取り違え、J4 の quat-order。S9 の状態の取り違えと成分順はいずれも Avia call 4104、Ouster call 7705 で検出。C でも使用前に再確認する |

## 3. 実績

[推定器実施記録](../../agents/records/estimator.md)の B 完全再実行を再利用する。修正後 B で `56af7b7` の記録と S9 まで一致した。基準は `~/data/slamrun-runs/preprocess-b-trace-{avia,ouster}-20261228/trace.bin`。Avia・Ouster の順に S1a は 10,444・21,893、S1b は 490・1,991、S0 は 400,712・4,751,156、S9 は 487・1,985。推定器の最終 B 一括試験は C++ 29件、fixture 付き Python 97件を含め終了0。基点まで B の実装に変更がない。

## 4. 見通し

着手後は自走と段階再実行を区別し、S9 は[付録](../metrics-preregistration.md)に従う。B のタグは全範囲のフェーズ2の判定で別途確定する。C 全体の L3 は範囲完了後に残る。

## 5. 判断待ち

着手ゲート通過と[プラン](../../agents/plans/event-loop.md)承認を推奨する。2026-12-31 に人が S9 比較法と6節の対象範囲を承認済み。

## 6. 台帳の滞留と持ち越した未検証事項

仮説 BL-019・023・025・027 は各60日。2026-12-31、人の判断で分類は保留。BL-019 は LiDAR 720,000 件目の処理前に C を停止する。BL-025・027 の body 配信・PCD 保存は対象外。BL-023 は B の時刻比較を維持する。B 完全トレースの受理 IMU は Avia 9,953件、Ouster 19,902件で同時刻の連続は各0件。合成 repeated-full は459件中169件。同じ3本で S0 入口の非空キュー先頭と imu_next の rec 不一致は各0件で、仮説の再現には至っていない。BL-034 は ROS の終了処理。評価用入力更新、V0〜V4 感度分析は実施していない。

## 7. レビュー

独立レビューの必須2件は、プラン §7 に契約試験・注入位置の確認を、下記に S9 固定摂動の実測を追記した。推奨1件のモード別再現性も §7 に明記した。文書監査3件（N1 同時刻と空点群、N2 比較基準の正本、N3 件数上限の境界試験）は人の承認を受け全件反映した。

固定 Docker の `tests/harness/run_cpp_tests.sh` は T5・T6 両センサー、T13 が終了0。S9 は[比較器](../../tests/trace/event_s9.py)のテストを stub で失敗させてから実装した。B の完全トレースで状態ハッシュを照合し、無注入の自己比較後に各姿勢の最大絶対値成分へ相対 1e-9 を加えた。Avia 487件、Ouster 1,985件ですべて検出。C の結果は未使用。

追加レビューで、J4 本文に承認済みの S9 出力 q の扱いを明記し、許容境界とその直上の試験を追加した。

再レビューは必須0件。推奨1件は短縮 PLIN の S9 全11件を CLI で照合し、対照は終了0、2件目の q の順序変更は最初の該当 call 8152 で S9 不一致・終了1を確認した。

## 8. 判定

2026-12-31、人の承認で着手ゲート通過。条件1〜5、移植プランと S9 の比較条件を承認。B タグと C 全体の L3 は別判定。
