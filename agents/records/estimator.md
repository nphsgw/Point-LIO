# 実施記録: 推定器の着手準備

プラン: [estimator.md](../plans/estimator.md)
基点: `9c7de7c`
証拠の保存先: `~/data/slamrun-runs/estimator-preparation-2026-12-29/`

## B の入力境界

BL-014 は Avia の短縮 PLIN で配列に書く直前の検査を実行し、添字 0、両配列の size 0、capacity 642 を確認した。BL-016 は 100,000 点を受理し、100,001 点のバッファ準備を配列アクセス前に拒否する。いずれも [台帳](../../docs/bug-ledger.md)に人の判断を先に記録した(`16bbeae`)。

| 検証 | 結果 | 証拠ディレクトリ |
| --- | --- | --- |
| BL-014 Red、旧確保方法のサイズ検査 | 1 テストでサイズの検査 4 件に失敗、終了 1 | `bl014-red/` |
| BL-014 Green、本番呼び出しの変異 | 修正後の L1 31 件と短縮 Avia 通過。確保呼び出しを旧方式に戻すと本番のサイズ検査で終了 134 | `bl014-production-regression/` |
| BL-014 の開発用 B 回帰 | 2 本の `traj.tum`・`odom.bin`・`cloud.bin`・`cloud_frames.txt`・`params.txt` が元の B と一致 | `bl014-green/` |
| BL-016 Red、容量境界 | 100,001 点が拒否されないことを検出し終了 1 | `bl016-red/` |
| BL-016 Green と開発用 B 回帰 | L1 32/32。Avia・Ouster の各出力 5 件が BL-014 修正後と一致 | `bl016-green/` |

BL-014 の初回 R3 で本番経路の回帰を検出できない指摘を受け、フレームの配列サイズの不変条件と本番呼び出しだけを戻す変異試験を追加した。再レビューの必須指摘は 0 件。R2 は両入力の出力 10 件を独立に照合した。BL-016 の R3 の必須指摘は 0 件で、観測モデル呼び出し前の停止順を確認した。

## PLIN と RPE の試験

- PLIN の追加契約テストは実装前に終了 1、実装後に 90/90 通過。入力ファイルの同一時刻 IMU、欠落、静止サンプルと有限値の摂動を生成し、出力のレコード数・長さ・変更位置を確認した。`plin-red-contract/` と `plin-green-contract/`。
- RPE 1 s は承認済みの[評価方法](../../docs/metrics-preregistration.md#精度の指標)で集計した。解析解の 4 テストを通過。A の既存軌跡での算出は [A のベースライン](../../docs/a-baseline.md)に記録した。`rpe-green/` と `rpe-A-v1/`。

## 固定 B の部品基準と数値の確認

- `eigen-operations/` の固定イメージ内で GCC 9.4.0 の `-O3` と Eigen 3.3.7 を使った。平面フィットの列置換とランク 0 の非有限値、6×6・可変 29×29・30×30 の一般逆行列の特異入力を確認した。[推定器の定義](../../docs/estimator-definition.md#42-フィルタ更新と-s8-への出力)
- 修正後 B の `818a607` に部品試験を重ねた走行で、C++ 29/29 と Python トレース検査 97/97 を含む `tests/trace/run_trace_tests.sh` が終了 0。元の B と修正後 B の部品候補 8 件はバイト一致。結果は `trace-final-B/` と `golden-B-reproduction.log`。人の承認条件を確認して `8d161e5` で正式に書き出した。[部品ゴールデン](../../golden/estimator/README.md)
- S6・S7 の比較基準を `19532a8` で登録した。固定摂動は J4 のトレース契約試験で S6/S7 の `f64` と S7 世界座標の `f32` を確認した。実際の B の部品 8 件では無注入が通り、残差・状態・共分散・LiDAR の Jacobian から選んだ絶対値最大成分への `f64` 相対 `1e-9` の注入がすべて検出された。S6 の飽和マスク反転も全 5 件で検出された。
- 修正後 B の試験用コピーで実装を変異させ、S6 の飽和比較の境界と飽和軸の利得、S7 の 30 点の分岐と Jacobian の符号を変更する 4 ケースが、それぞれ該当する検査で終了 1 になることを確認した。無注入の部品出力は正式基準 8 件と一致した。
- 開発用 2 本について、`pointlio_trace_replay <PLIN> <正準YAML> <B完全トレース> --through-s9` を修正後 B(`818a607`)で実行し終了 0。古い B の完全トレース(`56af7b7`)に対し、Avia の S6 9,873 回・S7 400,712 回、Ouster の S6 19,847 回・S7 4,751,156 回を、間引き区間の共分散連鎖も含めて照合した。根拠は `final-B-full-replay.log`、テストを重ねたときの Git 状態とコマンドは `trace-final-B/manifest.json` と `commands.jsonl`、ビルドと部品出力の場所は `final-trace-dir.txt` に記録した。イメージ ID・PLIN・正準設定は[着手条件の照合](../../docs/estimator-definition.md#6-着手条件-15-の照合2026-12-29)の既存記録に従った。

- B の短縮 PLIN から得た 2 回の完全トレースを `compare_trace.py j3` と `j4` で比較し、それぞれ 7,240 件・14,664 件を照合して差は 0。B のトレース出力の契約試験では S4i・S4g の状態と S5 の共分散への固定摂動も検出した。予測の許容幅を使う部品比較は `tests/math/test_compare_math_golden.py` の実ゴールデンを使う無注入対照と固定摂動で確認した。C の段階 J4 で使う回転の接空間比較は移植時の試験に含める。
- 開発用の B 完全トレースを各比較の両側に与える無注入対照も終了 0。Avia の J3 は 412,058 件、J4 は 439,418 件、Ouster の J3 は 4,776,977 件、J4 は 4,895,276 件で、差はすべて 0。J4 は対象フィールドの非有限値も検査する。集計と終了コードは `reproduction/full-j34/`。修正後 B の再実行との一致は上記の `--through-s9` で確認した。
- [B トレース手順16](trace-b.md#手順16の実装と独立レビュー2026-12-09)の `dt-shift` を修正後 B と Avia 短縮入力で再実行した。無注入は J4 14,664 件一致。時刻差を一つずらすと `call=345 S4i OUT frame=3 group=37: state differs` で終了 1。位置 x 成分の差は `1.996e-7 m` で、登録された `predict_state` の同成分の許容幅 `1.129e-15 m` を超えた。ログは `reproduction/dt-shift/`。

| 注入の対象 | 判定と結果 |
| --- | --- |
| J3 の S6 飽和・S7 更新成否 | [トレース手順16](trace-b.md#手順16の実装と独立レビュー2026-12-09)で `saturation-flip` は S6 の `satu_check`、`valid-flip` は S7 の `valid` で停止した。今回の B 部品試験では飽和境界と 30 点分岐の実装変異を該当する離散契約で検出した。 |
| J4 の移植誤り 5 種 | [トレース手順16](trace-b.md#手順16の実装と独立レビュー2026-12-09)の無注入対照は一致し、`f32-accum` は S3a の平均、`boxplus-left` は S7 の世界座標、`quat-order` は S9 の姿勢、`jacobian-omit` は S5 の共分散、`dt-shift` は S4i の状態で停止した。今回の B 部品試験では、飽和軸の利得を共分散、S7 Jacobian の符号を該当成分で検出した。 |
| S4i・S4g・S5 の固定摂動 | B の実トレースの状態または共分散の最大成分を相対 `1e-9` 変えると、それぞれ S4i の呼び出し 231、S4g の 117、S5 の 233 で J4 が停止した。状態の差 `9.81e-9` は数学の登録幅 `1.39e-13`、共分散の差 `1.36e-11` は登録幅 `2.72e-12` を超えた。無注入の照合は 14,664 件一致。`reproduction/prediction-stage-controls/` |
| S6・S7 の固定摂動 | 実トレースの J4 無注入は 14,664 件一致。数値型ごとの最大絶対値成分への摂動は S6 の状態成分 32 の相対 `1e-9`、S7 の状態成分 35 の相対 `1e-9` と、S7 世界座標点の強度の 4 ulp。J4 が S6 の呼び出し 235 と S7 の 119 で検出した。部品出力 8 件も無注入は正式基準に一致し、最大成分への摂動を検出した。`reproduction/update-stage-controls/` |

## 再現手順

- 全段階再実行は固定 Docker イメージ ID `sha256:4ffccd043d071a088d7b09e80eb78cbef3b61d777e2b4f146768bac3def2dead` に `OMP_NUM_THREADS=1` を渡す。B `818a607` から `catkin_make pointlio_trace_replay --cmake-args -DCATKIN_WHITELIST_PACKAGES=""` でビルドし、開発用 2 本それぞれに `pointlio_trace_replay <PLIN> <正準YAML> <B完全トレース> --through-s9` を実行する。入力は `~/data/slamrun-input/<ID>.plin`、YAML は `eval/config/canonical/<ID>.yaml`、B の記録は[範囲定義 §6](../../docs/estimator-definition.md#6-着手条件-15-の照合2026-12-29) の `trace.bin`。再実行器が入力と設定の SHA256 をトレースのヘッダと照合する。開発用 bag 2 本と PLIN 2 本の正準 SHA256 は別途照合した。
- 最終の一括試験は `trace-final-reviewed/` と `pointlio-trace-tests.y6qpcZ/`。一括試験では部品の無注入対照と実出力への摂動を確認した。一括試験の最初の Docker 呼び出しでは部品試験にホストの OMP 設定を引き継がない。固定イメージと `OMP_NUM_THREADS=1` を指定して採用済みの部品 8 件を照合した無注入対照は、`estimator-implementation-injections/command.sh` を参照。
- 検証用ソースは `reproduction/validation.patch` を B `818a607` に適用して復元できる。部品ゴールデンは `8d161e5` の `golden/estimator/` を使う。差分および `compare_trace.py`・部品照合器・数学照合器の識別には `reproduction/SHA256SUMS` を使う。

## レビュー・監査

B の境界修正の結果は上記を参照。着手ゲートの独立レビュー、受け入れた監査指摘と対応は[ゲート §7](../../docs/gates/2026-12-29-estimator-start.md#7-レビュー)。独立な R2 の実行ログ照合と単体テストの再実行、R3 の固定差分・報告、文書監査 3 件の原文を `review-audit/` に保存した。
