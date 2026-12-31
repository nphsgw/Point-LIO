# イベントループの実施記録

2026-12-31、基点は dev の `04e154e`。[プラン](../plans/event-loop.md)と[着手ゲート](../../docs/gates/2026-12-31-event-loop-start.md)に従う。B のコード、評価入力、ゴールデン、比較器、許容幅は変更していない。

## 条件と再実行

[主要コマンド](../commands.md)の固定 Docker、Rust 1.99.0 release、OMP_NUM_THREADS=1。開発用 bag・PLIN 各2本と正準設定の SHA256 を照合。B は V0。[着手ゲート §3](../../docs/gates/2026-12-31-event-loop-start.md)の完全記録と一括試験の記録を再利用した。着手時にハーネス T5・T6・T13 を再確認した。

- `rust/run.sh test --release --locked --offline` は93件。これに `-p pointlio-estimator --example replay` を付けた試験は6件。[プラン §7](../plans/event-loop.md)の clippy と fmt は終了0。
- `rust/run_event_loop.sh <ID> <新規出力先> full` で自走。比較はプラン §7 の J1・J2。合成では Avia 設定で第4引数に一括試験の PLIN、第5引数に対応する B の trace.bin を指定する。synthetic は full-no-thin、modified は modified-full、repeated-imu は repeated-full、drop-imu・duplicate-imu・stationary-imu・fuzz-imu は同名のディレクトリ。BL-017 は bl017.plin と bl017-full を使う。
- `python3 -B tests/trace/event_s9.py <B完全記録> <新規入力ファイル>` で直前の S7 出力を抽出。状態ハッシュを確認し、`rust/run_event_loop.sh s9 <入力ファイル> <新規出力先>` で再実行。抽出コマンドに `--candidate <出力先>/s9.bin` を付けて[付録の S9 条件](../../docs/metrics-preregistration.md)で照合した。

ログと補助スクリプトの保管先は `~/data/slamrun-runs/event-loop-20261231/`。検証時の一時パスは /tmp/eloop。固定差分は r3b/changes.patch。完全記録のヘッダーは基点と dirty=1 を記録する。

補助試験はリポジトリ直下で `bash ~/data/slamrun-runs/event-loop-20261231/recheck.sh` を実行する。引数は不要。保存した files.py と damage2.py の一時パスを reference/trace.bin（B の full-no-thin）、outputs/（C の synthetic・s9-short・bl017・bld）に読み替える。保存後の再実行も終了0。

## L1 と L2

新規15件。同期・受信3、時刻2、地図3、出力4、トレース3。BL-019 は件数カウンターを境界直前に設定した試験。72万件の走行は行っていない。

| 自走 | J1 の記録数 | 姿勢数 | J2 |
| --- | ---: | ---: | --- |
| avia-quick-shack | 2,477,386 | 487 | 差0 |
| ouster-nc-quad-easy | 28,661,844 | 1,985 | 差0 |

J1 の差は両方0。ヘッダーを除く完全記録は順に1,056,762,260、9,325,740,348バイトで B と一致。合成7本は全て J1・J2 の差0。開発用2本と合成7本で traj.tum、odom.bin、cloud.bin、cloud_frames.txt が B とバイト一致した。BL-017 は rec 64、frame 3、S2b が15,050点から0点となり、完全・発散検査とも理由1、S0 前に停止した。

開発用各 ID で full と divergence を各2回、off を1回実行。各モード内でヘッダーを含む記録が一致し、全回の4出力は off とバイト一致した。発散検査の記録を compare_trace.py j5 で読み、Avia 831,044件、Ouster 9,561,854件で非有限0、終端理由0を確認した。

S9 は B の入口から開発用2本の2,472件と合成7本の75件（modified は9件、ほか6本は各11件）を再実行し全件一致。各姿勢で最大絶対値の成分へ相対 1e-9 を加え全件検出。先頭の時刻と q の順序を別々に壊すと Avia call 4104、Ouster call 7705、2件目に前フレームの状態ハッシュを与えると順に8152、15338で検出した。

合成の無注入対照後、test_compare_j1.py --trace は118フィールドと記録内3箇所、test_trace_step9.py の check_contract は15段階の破損を検出した。damage2.py で S4i の回転要素交換は call 231、S5 の共分散要素交換は233でハッシュ不一致。S9 の欠落・順序入れ替えは4104で連番不一致。q 順序の誤りは11件全て検出。これらは配線と記録の検査であり、前段の推定器の数値再実行は[推定器の記録](estimator.md)を参照。

## レビュー

- R1 は基点、入力 SHA256、実装12ファイルと agent 設定を確認。unsafe 追加なし。
- R2 は部品ごとに保存した Red 13件と追加の Red 2件を独立に再現。最初の13件は基点にテストとスタブを重ねた。編集履歴自体は未確認。初回の独立検証と反復試験で起動スクリプトの変更が実行中と重なり終了127となったため、両実行を無効にした。トレース書き込みの失敗ではない。固定後の R2 は終了0。93件と6件、clippy、fmt を再確認し、開発用2本の完全記録と4出力の計10ファイルを初回の正常な自走結果に対して cmp で照合した。全件一致のため J1・J2 の検査結果を適用した。
- R3 初回は必須2件、推奨1件。トレース作成・書き込み・flush 失敗を終了3に区別し、点 ID の上限では初期地図・通常挿入とも理由2で閉じる。合成入力では B の間引き間隔を継承する。再レビューは必須0件、推奨1件。
- R4 は /dev/full で終了コード変換、予約値で完全・発散検査の終端理由と記録件数、合成で間隔1と64を確認。非空出力の検査を勧めた再レビューに対し、files.py で合成11フレームの B の S7・S9 から4ファイルを独立に組み立て、C の全バイトと照合した。これには強度の位置と BL-004 のゼロ共分散を含む。補助試験は外部記録に保存した。

未検証の範囲は[プラン §9](../plans/event-loop.md#未検証の範囲)を参照。
