# D の診断用非有限値検査の省略（2026-12-31）

[設計](../plans/d-event-loop.md)の優先順位1。基点 `9607f74` の rust/ は C-v1 と同一。固定 Docker の Rust 1.99.0、OMP_NUM_THREADS=1。ログはローカル一時領域 `/tmp/d1231/` に保存した。

## 試験とレビュー

- R1 で Rust の差分は event-loop の lib.rs、mapping.rs、trace.rs に限定。新規 unsafe、演算順・スレッド・評価入力・ゴールデンの変更なし。
- 最初に Driver::outlet の試験で走査1回（期待0）を確認してから実装した。R3 初回の推奨に従い初期化と地図更新も試験に加えた。R2 初回は再現用コピーに golden がなく推定器で停止したため、基点の golden を展開して再実行した。
- R2 で基点に試験だけを追加した版は3経路とも1回で失敗（終了101）。変更後は設計7節の fmt・Clippy・test がすべて終了0、96件成功。full・divergence の状態 NaN と共分散 Inf のフラグ、終端、既存の出力エラー試験を含む。独立再実行ログは `r2/final/`。編集順の独立確認はしていない。
- R3 再レビューは指摘なし。R4 で3経路の回帰を個別に検出でき、記録時の検査を保つことを確認した。

## 開発用の出力

`rust/run_event_loop.sh <ID> <新規出力先> off` で [入力](../../docs/evaluation-data.md)と正準設定の SHA256 を照合。Avia と Ouster のログは avia.log と ouster.log。基点に実装差分を加えた作業ツリーで各1回実行し、その後の Rust 変更はテスト追加のみ。

`~/data/slamrun-runs/phase4-clock-20261231/formal.sha256` で照合した formal/ 以下の各 ID の C-0 と比較。avia-quick-shack と ouster-nc-quad-easy とも traj.tum、odom.bin、cloud.bin、cloud_frames.txt が cmp で一致した。

正式な C→D の時間・RSS・L3 集計、D の摂動と外部9本の再測定は未実施。速度改善の判定は保留する。
