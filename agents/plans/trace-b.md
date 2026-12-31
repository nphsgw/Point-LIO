# プラン: 内部トレースの B への実装

状態: 完了(2026-12-09。手順0〜17を完了。初版は 2026-11-01 承認済み、人の判断)。2026-11-18 に実施記録を [agents/records/trace-b.md](../records/trace-b.md) に分け、決めたことと未完了の引き継ぎを10・11節に移した(人の判断。文言は変えていない)。別セッションのレビュー2回(1回目: 必須8件・推奨13件・軽微7件、2回目: 必須3件・推奨6件・軽微8件)を反映した。2回目の反映の後のレビューはしていない
元資料: [トレースの仕様](../../docs/trace-format.md)(v6、承認済み。第4.5節に段階のくくり出しを追記済み)、[計画書](../../docs/rust-reimplementation-verification-plan.md) §5、[事前登録](../../docs/metrics-preregistration.md)(判定 J1〜J5、判定5節の注入、実行条件)、[改訂案](../../docs/history/metrics-preregistration-revision-proposal.md) 第4節(注入の表)、[codex-handoff.md](../codex-handoff.md)

行番号は `dev` の `3747389`(`src/`・`include/`・`CMakeLists.txt`・`eval/`・`tests/` は `085460f` と同じ)のもの。手順1のくくり出しで `process_measures` の行は動くので、この文書と仕様の行番号は改造の前のものとして読む。「仕様 §4.5」などの節の番号はトレースの仕様のもの。

## 1. 概要

B(C++)の `pointlio_offline` に、仕様のトレース(`trace.bin`。完全と発散の検査の2種類)を書く処理を入れる。あわせて、形式の検証器、B の段階の再実行の道具、照合器(J1・J2 と、J3・J4 の差の有無)を作り、仕様 §8 の完了条件1〜3を両 bag で確かめる。計画書のフェーズ0の「§5 のトレースの完了条件3つ」に当たる。

終わると、次のことができる。

- B の各段階の入口と出口を記録から読み、前処理から後の範囲の L2(J1〜J4)の基準にする
- C の範囲のプランで、C の書き手を同じ形式で作り、同じ検証器と照合器で B と比べる

## 2. 背景

- 仕様 v6 は承認済み(2026-11-01、人の判断)。2026-11-01 に第4.5節へ段階のくくり出しを追記した(人の承認)。
- スレッド数は `OMP_NUM_THREADS=1`(人の判断)。B と C の実行で同じ値にする(事前登録の6回目の改訂)。
- Codex への依頼は、codex-handoff.md §1 の「B の挙動を変えない改造」の行による(2026-11-01、人の承認)。この行と仕様 §4.5 の追記は、プランと同じブランチ(`plan/trace-b`)にあり、プランの承認の後に `dev` へマージしてから手順0に入る。
- 前提の B の修正は入っている: BL-007(`80d49a1`)、BL-010(`fff663e`)、BL-012(`86911cb`、`pid` と `next`)、BL-001(`d8290e9`)。
- `pointlio_offline` の `run.log` に出るのは、`lidar_type`、`first imu time`、`IMU Initializing`、`lidar loop back`・`imu loop back`、最後の `records imu=… lidar=… odometry=… cloud_frames=…` の行だけ。前処理の結果が空で捨てた件数と、フレームの数は出ない。
- `pointlio_offline` は1つのスレッドで、入力を1件読むたびに `sync_packages` と `process_measures` を回す(`src/offline_main.cpp` 50〜69 行)。`process_measures` は `src/laserMapping.cpp` 367 行からの1つの関数で、段階の多くはその中に直接書かれている。
- 今の終了コードは 0(正常)、1(例外。`src/offline_main.cpp` 75〜78 行ですべての例外を受ける)、2(使い方、21 行)だけ。
- `eval/run_offline.sh` は、`OMP_NUM_THREADS` を設定したときだけコンテナに渡す(7 行、43〜44 行)。既定は変えない。
- 改造の直前の B の出力として、`~/data/slamrun-runs/bl001-post-d8290e9`(`d8290e9`。`src/`・`include/`・`CMakeLists.txt` は `3747389` と同じ。`OMP_NUM_THREADS` 未設定)がある。完了条件1は同じスレッド数で比べるので、手順0で `OMP_NUM_THREADS=1` で取り直す。
- T8(`tests/harness/check_runs.py t8`)は、ROS の経路の出力を改造前の ROS の実行と比べる。今ある基準(`baseline-step0`)は A のもので、B とは出力が違う(BL-007・BL-012 などの修正による)。手順0で、改造の直前の B の ROS の実行を基準として取る(人の判断)。

## 3. 詳細設計

### 3.1 置き場所

| 対象 | 置き場所 | 内容 |
| --- | --- | --- |
| 段階のくくり出し | `src/laserMapping.cpp`(必要なら `src/mapping_core.h` に宣言) | 仕様 §4.5 の最後の項目。行を並べ替えずに関数にし、`process_measures` と道具の両方から呼ぶ。`Q_output`・`P_init_output`(311・313 行のファイル内の `static`)を取り出す関数 |
| 書き手 | `src/trace.h`、`src/trace.cpp`(新規) | 先頭、レコード、終わりのレコード、正規の並び(仕様 §4.1)、xxHash64、識別子の数え上げと `NONE` での停止、書き込みの失敗の検出 |
| 記録の呼び出し | `src/laserMapping.cpp`、`src/li_initialization.cpp`、`src/IMU_Processing.cpp`、`src/Estimator.cpp`、`src/preprocess.cpp`、`src/point_order.h`、`include/ivox/`、`include/IKFoM/IKFoM_toolkit/esekfom/esekfom.hpp` | 仕様 §4.5 の改造 |
| 実行時の引数 | `src/offline_main.cpp` | `--trace <full\|divergence> <ファイル>` と、先頭の値を渡す引数(3.3)。`header.seq` への `rec + 1` の代入。終了コード(3.2) |
| CMake | `CMakeLists.txt` | `src/trace.cpp` を `POINTLIO_CORE_SOURCES`(96〜98 行)と、ソースを別に並べている `pointlio_mapping`(88〜90 行)の両方に足す。新しい対象 `pointlio_trace_replay`(`POINTLIO_CORE_SOURCES` + `harness_input.cpp`・`yaml_params.cpp` + 道具)、`trace_preprocess_dump`、`trace_tests`(gtest。`math_tests` と同じく `if(GTEST_FOUND)` の中、118〜123 行)。既存の対象のフラグは変えない |
| 再実行の道具 | `tests/trace/trace_replay.cpp`(新規) | 仕様 §5.3 の再実行(3.5) |
| 検証器・照合器 | `tests/trace/trace_format.py`、`tests/trace/compare_trace.py`(新規、ホストの `python3`、標準ライブラリだけ) | 形式の検証、J1・J2 の照合、J3・J4 の差の有無、最初の不一致(3.6)。C の記録にも同じものを使う |
| 合成の入力 | `tests/trace/make_trace_inputs.py`(新規) | 開発用の入力ファイルの先頭を、レコードの区切りで切り出した小さな PLIN(手順2)。BL-017 の経路に入る PLIN(手順9)。3.7 |
| 前処理の期待値 | `tests/trace/preprocess_dump.cpp`(新規、CMake の対象 `trace_preprocess_dump`) | PLIN の各 LiDAR レコードを、`pointlio_offline` と同じ経路(`Preprocess::process`。T6 と同じ)に通し、点と、0点かを書く。S1a の空の破棄と S2a の点の期待値に使う |
| 単体テスト | `tests/trace/trace_tests.cpp`、`tests/trace/test_trace_format.py`、`tests/trace/test_compare_trace.py` | 5節 |
| 実行の手順 | `tests/trace/run_trace.sh`、`tests/trace/run_trace_tests.sh`(新規) | トレースつきの実行(3.3)と、単体テストの実行。`run_trace.sh` は開発用の2本の ID のほかに、`run_offline.sh` の `INPUT_FILE` と同じ形で任意の PLIN を受け、合成の入力では間引かない引数を書き手に渡す |

照合器を Python にするのは、数学の範囲の照合器(`tests/math/compare_math_golden.py`)と同じく、C++ と Rust のどちらにも属さない第三の実装で比べるため。完全な記録は 10 GB を超えうる(仕様 §6)ので、読みは逐次にする。

ハッシュの再計算は2つに分ける。

- 照合器の必須の項目: J2 に要る再計算。S2b の入口の点のハッシュ ← S2a の出口の点。S7 の入口の組の点のハッシュ ← S2b の出口の点の該当の範囲。S8 の入口の点と近傍点のハッシュ ← 各組の S7 の出口の `PW` と `NEAR`。共分散のハッシュ ← `COV` を書いた記録の中身
- 検証器の任意の項目: 同じレコードの中の全体とハッシュの整合(出口の `STATE` と状態のハッシュなど)

手順2で、必須の項目を含めた読みの速さを測る(要確認1)。

### 3.2 記録を有効にする仕組みと終了コード

- 書き手は、実行時の引数で作る1つの大域のオブジェクト(`g_trace`。無効なら null)にする。記録の呼び出しはどれも `if (g_trace) …` の形にし、無効のときは値を読まない。
- 有効と無効は同じバイナリで切り替える(仕様 §1)。分岐を足すので機械語は変わる。変わっても出力が変わらないことは完了条件1で確かめる。
- 終了コード。トレースの停止は専用の例外の型で伝え、`main` の既存の `catch`(1 を返す)より前で受ける。

| 終了コード | 意味 | 終わりのレコード |
| --- | --- | --- |
| 0 | 正常 | 理由 0 |
| 1 | 既存の例外(設定の誤りなど) | なし |
| 2 | 使い方の誤り | なし |
| 3 | トレースの書き込みの失敗(開けない、途中で書けない、閉じるときの失敗) | なし |
| 4 | トレースを有効にしたのに `OMP_NUM_THREADS` が未設定、または引数のスレッド数と食い違う。引数を読んだ直後、`readParameters`・`params.txt` の書き出し(`src/offline_main.cpp` 29 行)・`FileOutput`(47 行)より前に検査する | なし(`trace.bin` も出力のファイルも作らない) |
| 5 | 範囲外の経路での停止(BL-017 の経路、識別子が `NONE` に達した) | 理由 1 または 2 |

- `run_trace.sh` は、終了コード 3 のときだけ同じ条件で1回やり直し、やり直したことと理由を `meta.txt` に書く。やり直しても 3 なら、B の実行なので停止して報告する(仕様 §7)。終了コード 4 は手順の誤りなので、やり直さずに止まる。

### 3.3 先頭の項目の出所

| 項目 | 出所 |
| --- | --- |
| 記録の種類 | `--trace` の引数 |
| 書き手 | B なら 0(書き手が決める) |
| ソースのコミット、作業ツリーの差分の有無 | `run_trace.sh` が `git rev-parse HEAD` と `git status --porcelain` で調べて引数で渡す |
| ビルドの種類 | `run_trace.sh` が `V0` を渡す。`EXTRA_CXX_FLAGS` が空でなければ止まる(仕様 §1。B は V0 だけで記録する) |
| コンパイラの版、イメージの ID、CPU のモデル名 | `run_trace.sh` が調べて引数で渡す。コンパイラは仕様 §7 のとおり `g++ --version` の1行目(`run_offline.sh` の `meta.txt` は `c++ --version` なので、同じにしない)。イメージの ID と CPU は `run_offline.sh` と同じ調べ方 |
| スレッド数 | `run_trace.sh` が `OMP_NUM_THREADS` を必須にし、引数でも渡す。書き手は環境変数と引数の両方を読み、食い違えば終了コード 4 |
| 正準設定の YAML と入力の PLIN の SHA256 | `run_trace.sh` が `sha256sum` で計算して渡す。PLIN の SHA256 は、開発用の2本では docs/evaluation-data.md の値と照合する(`run_offline.sh` と同じ) |
| 間引きの規則 | 書き手の定数(64、100) |

### 3.4 識別子のあふれ

| 識別子 | 検査する場所 |
| --- | --- |
| `rec` | `offline_main.cpp` で `header.seq` に `rec + 1` を入れる前。`rec` が `NONE` に達したら(`rec + 1` が 0 に戻る前に)止まる |
| `frame`、`grp`、`call`、`s7` | 書き手が数え上げるとき |
| `pid` | iVox の `next_pid_`(`include/ivox/ivox3d.h` 114 行。あふれると黙って 0 に戻る)を、S3c・S8 の記録の時点で読み、`NONE` に達していれば止まる |

単体テストで数え始めの値を与える口は、書き手の識別子は書き手の中(`src/trace.cpp`)に、`next_pid_` は iVox に設定の関数を足す。iVox の口は本体の改造なので、完了条件1の対象にする。

### 3.5 段階のくくり出しと再実行の道具

- くくり出しは手順1で、記録より先に入れる(挙動を変えない改造なので、完了条件1のビット一致だけで確かめられる)。対象は、`process_measures` に直接書かれた S1b の最初のフレームの処理、S2b、S3b・S3c、S0、組の中の予測の前後の時刻の計算、S7 の後の点の変換。S9 は `publish_odometry`(274 行)がすでに関数なので、くくり出さない(道具の側で `MappingOutput` を用意する)。手順2〜6の記録は、くくり出した関数の中か、呼び出しの前後に置く。
- 道具は本体と同じ YAML を読み、`readParameters` と `mapping_init` を呼ぶ。先頭の YAML の SHA256 を照合してから再実行する。`Q_output`・`P_init_output` はくくり出しで足す関数から取る。
- 段階の与え方は仕様 §5.3 のとおり。S7・S8 の地図は仕様 §5.1 のとおり B の iVox に作る。

### 3.6 照合器

- 形式の検証器(`trace_format.py`): 先頭、各段階のペイロード(条件つきの項目を含む、仕様 §4.3)、終わりのレコードを読み、不正なファイルを落とす。段階の読み手は、その段階の記録を足す手順で足す。間引きの規則の検査(記録の中の `s7`・フレーム・分岐・点ごとの項目から仕様 §6 の規則を計算し直し、S7 の入口の「共分散を記録するか」と一致すること)もここに置く。
- `compare_trace.py`:
  - J2: 1つの記録の中の入口と出口を、仕様 §3.2 の対応で比べる(3.1 の必須の再計算を含む)
  - J1: 2つの記録の J1 の項目を `call` の順に比べる
  - J3・J4 の差の有無: 同じ段階について、記録の出口と、再実行の道具の出口の J3・J4 の項目が一致するかだけを見る。与え方は仕様 §5.4 のとおり、改変前の B の記録の入口を与えて段階を再実行する(完了条件3では、注入した写しからビルドした道具で再実行する)。自走の記録どうしでは比べない(前の段階の差が後の段階に伝わり、注入した段階が最初の不一致にならないため)。閾値と許容誤差は使わない(人の判断。本番の閾値での照合は、範囲ごとのプランで作る)。J3 の「例外」の項目(仕様 §4.3 の S7 の点ごとの表)は比べない
  - J5: 記録の NaN/Inf の有無の集計と、終わりのレコードの有無と理由(仕様 §1、§7)。完全と発散の検査のどちらの記録でも数える
  - 最初の不一致の `call` と段階を出す(仕様 §5.4)
- 浮動小数点の値はビット列で比べる(仕様 §5.4)。

### 3.7 合成の入力

- 小さな PLIN: 開発用の入力ファイルの先頭を、レコードの区切りで切り出す(PLIN はレコードの列なので、区切りで切っても正しいファイルになる。[harness-input-format.md](../../docs/harness-input-format.md))。IMU の初期化、初期地図、組のループ、S8 まで通る長さにする(長さは手順7で決める)。仕様 §6 により、合成入力では間引かない(書き手に「間引かない」の引数を足す)。
- BL-017 の経路: Avia の小さな PLIN から、初期地図の完成後に処理される LiDAR レコードの x 座標を NaN にした合成入力を作る。S2a で受理される点が残り、S2b のボクセル化ではすべて除外される。初期化中の続行も、初期地図への挿入を遅らせた一時設定と合成入力で確かめる。作成は `tests/trace/run_trace_tests.sh`、結果は[実施記録](../records/trace-b.md#手順9の修正と再レビュー2026-11-30)。

## 4. テスト影響範囲

- 維持する挙動: トレースを無効にした `pointlio_offline` の出力(`traj.tum`、`odom.bin`、`cloud.bin`、`cloud_frames.txt`、`params.txt`)が、改造の直前の B と両 bag でビット一致すること(完了条件1)。B の本体を変えた手順の終わりに、そのたびに確かめ、手順17で判定に使う B のコミットでもう一度確かめる。
- ROS の経路(`pointlio_mapping`)も同じソースを使う。手順0で取る改造の直前の B の ROS の実行を基準に、手順17で T8 を走らせる。
- 数学の L1(`math_tests`)とゴールデン出力の照合(`run_math_golden.sh check`)は、改造が `include/IKFoM/` と `src/Estimator.cpp` に入るので、手順ごとに走らせる。ゴールデン出力は変えない。
- ハーネスのテスト `run_cpp_tests.sh`(T5・T6・T13)を、手順1・3・17で走らせる。T6 は `Preprocess::process` を照合するので、S2a の改造の回帰に効く。
- T7・T9〜T12・T14 の基準は A のもので、このプランでは走らせない(報告に残す)。

## 5. 新規テストケース

期待値の出典は、改造の直前の B の出力(手順0)、記録とは別の出所(PLIN、`Preprocess::process` の出力、`odom.bin` など)、参照実装だけにする。C の結果と、書き手が自分で書いた値は期待値にしない。

| 要件 | 前提・入力 | 操作 | 期待結果 | 出典 | 種別 | 手順 |
| --- | --- | --- | --- | --- | --- | --- |
| くくり出しの不変 | 両 bag、`OMP_NUM_THREADS=1` | くくり出した B で実行 | 5つの出力ファイルが手順0の基準とビット一致。Red の代わりに、一時的な写しで1つの演算を変えた(例: S4g の dt に 1 ulp を足す)ビルドの出力が基準と不一致になることを先に確かめ、比較の手順が差を検出することを示す | 手順0 | 結合 | 1 |
| xxHash64 | 参照実装のテストベクトル | C++ と Python の実装で計算 | 参照の値と一致。1 ビット変えると不一致 | 参照実装の版を手順2で固定し、写した値を人が確かめる | 単体 | 2 |
| 正規の並び | 既知の状態・共分散・`h_x`・点 | 書き手で書き、Python の読み手で読む | 仕様 §4.1 の並びで値が戻る。Eigen の列優先のまま書く誤りを注入すると落ちる | 仕様 §4.1 | 単体 | 2 |
| 形式の検証器 | 正しい小さな記録と、壊した記録(終わりのレコードなし、途中で切れたレコード、ペイロード長と中身の食い違い、版の違い) | 検証器に通す | 正しい記録だけ通る | 仕様 §7 | 単体 | 2〜7 |
| 識別子のあふれ | 各識別子を `NONE` の手前から数える | 1件足す | 理由 2 の終わりのレコードと終了コード 5。`pid` は `next_pid_` を手前に置いて確かめる | 仕様 §2、§7 | 単体 | 2 |
| 書き込みの失敗 | 開けない出力先と、`/dev/full`(途中で書けない) | 書き手で書く | どちらも終わりのレコードなしで終了コード 3。`run_trace.sh` が1回だけやり直す | 仕様 §7 | 単体・結合 | 2 |
| スレッド数 | `OMP_NUM_THREADS` 未設定、引数と食い違う値 | トレースを有効にして起動 | 終了コード 4。`trace.bin` も出力のファイルも作らない | 仕様 §1 | 結合 | 2 |
| S1a・S2a | 両 bag | 完全な記録 | S1a の `rec` の列が PLIN のレコードの順と一致し、種別が PLIN と一致する。件数が `run.log` の `records imu=` と `lidar=` の和と合う。時刻の逆転の破棄の件数が `run.log` の `loop back` の件数(T12 と同じ数え方)と合う。空の破棄が `trace_preprocess_dump` で0点のレコードと一致する。S2a の点が `trace_preprocess_dump` の点と一致する | PLIN、`run.log`、`trace_preprocess_dump`(`Preprocess::process`) | 結合 | 3 |
| S1b・S2b | 両 bag | 完全な記録 | S1b の LiDAR の `rec` が、S1a で受理した LiDAR の `rec` を順に並べた列の先頭からの部分列になる。`lidar_beg_time` が PLIN のその LiDAR レコードのヘッダ時刻と一致する。S9 を書いたフレームの S2b の n' が `cloud_frames.txt` の点の数と一致する(仕様 §4.3 の S9 の下の対応) | PLIN、`cloud_frames.txt` | 結合 | 3 |
| S3c と地図の要約 | 両 bag | 完全な記録 | 挿入した点の数の合計と地図の要約のハッシュが、記録の点から Python で iVox の規則(仕様 §4.2)を作り直した値と一致する | 仕様 §4.2 | 結合 | 4 |
| 組の呼び出しの列 | 両 bag | 完全な記録 | S0・S4i・S5・S6・S4g・S7 の並びが仕様 §3.1 の順に従う。`dt_cov ≤ 0` の S5 がない | 仕様 §3.1 | 結合 | 5 |
| 発散の検査の `call` | 両 bag | 完全と発散の検査の記録 | S3b・S4i・S5・S6・S4g・S7 の OUT の (段階, `call`, `frame`, `grp`) の列と NaN/Inf の有無が一致し、終わりのレコードの `call` が一致する | 仕様 §7 | 結合 | 5 |
| 失敗の分類 | 合成の組(近傍点が足りない点だけ/平面が当たらない点と近傍点が足りない点/`p_norm` で落ちる点が1つと、ほかは近傍点が足りない点/`p_norm` で落ちる点と平面が当たらない点) | `h_model_output` を呼んで記録から分類 | それぞれ 1、2、3、3。当てはめる順を逆にする注入で落ちる | 仕様 §4.3 | 単体 | 6 |
| 間引きの規則 | 両 bag の完全な記録 | 検証器の間引きの検査 | 一致。間隔を 63 にした記録で落ちる | 仕様 §6 | 結合 | 6 |
| S9 と出力 | 両 bag | 完全な記録 | S9 の数と丸めた後の時刻が `odom.bin` の件数と時刻と一致する | `odom.bin` | 結合 | 7 |
| 完了条件1 | 両 bag | トレースを無効・完全・発散の検査で実行 | 5つの出力ファイルが手順0の基準とビット一致。`meta.txt` の `image_id` が手順0と同じ | 手順0 | 結合 | 本体を変えた手順、17 |
| 記録の決定性 | 両 bag の発散の検査と、合成の PLIN(手順2で作る)の完全な記録(手順2〜7)。両 bag の完全な記録(手順8、17) | 2回実行 | `trace.bin` が先頭を含めてバイト一致 | 仕様 §8 の1 | 結合 | 2〜8、17 |
| J2 の自己整合 | 両 bag の完全な記録 | 照合器の J2 | 不一致0件。前の段階の出口ではない値を渡す配線の注入で落ちる(Red) | 仕様 §3.2 | 結合 | 8 |
| 契約テスト | 合成の PLIN | `pointlio_offline --trace full` → 検証器と照合器。各段階の項目を1つずつ壊す | 壊さない記録は通り、壊すと落ちる | 仕様 §8 の3 | 結合 | 9 |
| BL-017 の経路 | 3.7 の PLIN | 完全な記録 | 理由 1 の終わりのレコードと終了コード 5。S3b・S3c で終わるフレームでは0点でも止まらない | 仕様 §1 | 結合 | 9 |
| 完了条件2 | 両 bag の完全な記録 | 道具で段階を再実行 | 出口が記録とビット一致。隠れた状態を1つ与えない再実行(S3a の `N`・`b_first_frame_`、S0 の `time_update_last`)は不一致になる | 仕様 §5.3、§8 の3 | 結合 | 10〜13 |
| 完了条件3 | B を改変した版(注入1件ずつ) | 記録を取り、改変前の B の記録と比べる | 注入した段階が最初の不一致になる(表は手順14〜16) | 改訂案 第4節、事前登録 判定5節、仕様 §8 の3 | 結合 | 14〜16 |

注入(完了条件3と、手順8の J2 の Red)は、前例の `tests/math/prepare_math_injections.py`・`run_math_injections.sh` と同じく一時的な写しに入れ、`src/` と golden/ を変えない。J1・J2 の注入は、注入した写しの自走の記録を改変前の B の記録と比べる。J3・J4 の注入は、注入した写しからビルドした道具で、改変前の B の記録の入口から段階を再実行して比べる(3.6)。J5 は記録の NaN/Inf と終わりのレコードで数える:

| 注入 | 落ちるべき判定 | 手順 |
| --- | --- | --- |
| IMU のヘッダ時刻の読み取りを +1 ms | J1 | 14 |
| LiDAR のヘッダ時刻の読み取りを +1 ms | J1 | 14 |
| レコードを1件読み飛ばす | J1 | 14 |
| 予測と更新の呼び出し順を入れ替える | J1 | 14 |
| ある段階に、出力元の段階の1つ前の出力を渡す(配線の誤り) | J2 | 15 |
| 飽和の閾値の向きを逆にする | J3 | 16 |
| 反復の `valid` を反転する | J3 | 16 |
| 格子座標の floor を trunc にする | J3 | 16 |
| iVox の容量を1つずらす | J3(退避)。開発用のデータでは退避が起きない見込みで、合成入力で起こせるかを試す。起こせなければ要確認6 | 16 |
| 状態または共分散に NaN を1つ | J4、J5(完全と発散の検査の両方の記録で) | 16 |
| f32 での累積、boxplus の左右の取り違え、クォータニオンの成分順、Jacobian の1項の欠落、dt の1つずれ、固定の摂動 | J4(差の有無) | 16 |

## 6. 実装順

各手順を Codex への依頼1回にする(codex-handoff.md §1 の「B の挙動を変えない改造」)。手順0と、Docker を使わない計測は Claude Code が行ってもよい。作業は `dev` から切ったブランチで行う。

どの手順も、5節の「手順」の列の行をテストとして先に書き、Red を確かめてから実装する。手順2〜7は、その段階のペイロードの読み手を `trace_format.py` に足し、段階の項目が欠けた記録を落とすこと(Red)を先に確かめる。B の本体(`src/`・`include/`)を変えた手順は、その終わりに完了条件1を両 bag で確かめる。手順10〜13で記録に漏れ(仕様 §5.3「第4.4節に足す」)や、くくり出しの不足が見つかったら、止めて報告する(仕様の変更は人の承認が要る)。

- [x] 手順0 基準(`d73a7ac`。[実施記録](../records/trace-b.md)の手順0): 改造の直前の B(`3747389`)で、両 bag の `pointlio_offline` を `OMP_NUM_THREADS=1` で実行し、`~/data/slamrun-runs/trace-base-3747389` に置く。`bl001-post-d8290e9`(未設定)とビット一致するかも記録する。同じ B の ROS の実行を、`OMP_NUM_THREADS=1 eval/run_cpp.sh` で両 bag 10回ずつ取り、`~/data/slamrun-runs/trace-base-ros-3747389` に置いて T8 の基準にする(手順は ros-free-harness.md の手順0と同じ)。10回の `traj.tum` と `odom` がビット一致したときだけ run01 を基準にし、一致しなければ止めて報告する(要確認4)。T8 の幅は `check_runs.py` の `TAU`(A の `tau_harness`)をそのまま使う。使ったイメージの ID を記録し、以後の比較で同じイメージを使う
- [x] 手順1 段階のくくり出しと、`Q_output`・`P_init_output` を取り出す関数(3.5)。記録はまだ入れない(`0c36973`。[実施記録](../records/trace-b.md)の手順1)
- [x] 手順2 土台(`a4196d5`。[実施記録](../records/trace-b.md)の手順2): xxHash64(C++ と Python)、書き手(先頭、レコード、終わりのレコード、識別子、終了コード、間引かない引数)、正規の並び、形式の検証器(先頭と終わりのレコード)、`--trace` の引数、`run_trace.sh`(任意の PLIN を含む)、合成の PLIN の切り出し(長さは仮に決める)、`trace_preprocess_dump`、CMake。先頭と終わりのレコードだけを書く。読みの速さを測る(要確認1)
- [x] 手順3 S1a・S1b・S2a・S2b(`29f9744`。[実施記録](../records/trace-b.md)の手順3)
- [x] 手順4 S3a・S3b・S3c と地図の要約(`53f4529`。[実施記録](../records/trace-b.md)の手順4)
- [x] 手順5 S0・S4i・S5・S6・S4g と、発散の検査の記録(`4aea7d9`。[実施記録](../records/trace-b.md)の手順5)
- [x] 手順6 S7(失敗の分類と間引きを含む)(`911e1a2`。[実施記録](../records/trace-b.md)の手順6)
- [x] 手順7 S9・S8。合成の PLIN が S8 まで通ることを確かめ、長さを確定する(`e1864f1`。[実施記録](../records/trace-b.md)の手順7)
- [x] 手順8 J2 の照合器。両 bag の完全な記録で、J2 の自己整合、記録の決定性、完了条件1のすべてを確認した。組の数、1フレームの点の数、`dt_cov > 0` の件数、記録の量を数え、仕様 §6 の間隔 64・最初の 100 件の妥当性を報告した(`3ea41b9`・`49f41ba`。[実施記録](../records/trace-b.md)の手順8)
- [x] 手順9 BL-017 の停止と初期化中の続行、15段階の契約テスト、J5 のトレース検査。NaN を入れた写しと不正な終端を使って検出を確認した([実施記録](../records/trace-b.md#手順9の修正と再レビュー2026-11-30))
- [x] 手順10 再実行の道具の土台と S1a・S1b の再実行。両 bag の完全トレースでビット一致を確かめた(`3231ab6`、[実施記録](../records/trace-b.md#手順10の実装とレビュー2026-11-30))
- [x] 手順11 S2a〜S3c の再実行。開発用2本の完全トレースでビット一致を確認した([実施記録](../records/trace-b.md#手順11の独立再レビュー2026-11-30))
- [x] 手順12 S0〜S6 の単独の再実行。開発用2本で照合し、S4i・S4g の実共分散による照合と代用行列による検査を分けた([実施記録](../records/trace-b.md#手順12の独立レビューと修正2026-12-01))
- [x] 手順13 S7・S8・S9 の再実行、共分散を記録していない S7 の連鎖(仕様 §5.3)、完了条件2の検出力(隠れた状態を与えない再実行)。開発用2本の照合と独立再レビューを確認した([実施記録](../records/trace-b.md#手順13の独立レビューと修正2026-12-01))
- [x] 手順14 J1 の照合器と、J1 の注入。合成入力と開発用2本で検証し、独立再レビューを通過した([実施記録](../records/trace-b.md#手順14の修正と独立再レビュー2026-12-08))
- [x] 手順15 J2 の注入(配線の誤り)。合成入力と開発用2本で5種の配線誤りを検証し、独立再レビューを通過した([実施記録](../records/trace-b.md#手順15の実装と独立レビュー2026-12-08))
- [x] 手順16 J3・J4 の差の有無の比較(手順10〜13の道具を使う)と、J3・J4・J5 の注入。合成入力と開発用2本で検証し、独立再レビューを通過した([実施記録](../records/trace-b.md#手順16の実装と独立レビュー2026-12-09))
- [x] 手順17 判定に使う B のコミット(`bf8afe6`)で、完了条件1のすべてと記録の決定性(完全・発散の検査)を両 bag で取り直し、回帰確認(トレース・数学 L1・数学ゴールデン・T5/T6/T13・T8)・仕様 §9 の実測記録・`AGENTS.md` と `docs/README.md` の更新を完了した([実施記録](../records/trace-b.md#手順17の最終検証と回帰確認2026-12-09))

手順は前の手順に依存するので、並列にはしない。

## 7. コミット前テスト実行

| 検証 | 実行場所 | コマンド | 前提条件 |
| --- | --- | --- | --- |
| ビルド | リポジトリ直下(Docker) | CLAUDE.md の「ビルド(C++)」の対象を絞った形に `pointlio_trace_replay` と `trace_tests` を足す | イメージ `point-lio-noetic` |
| トレースの単体テスト | リポジトリ直下(Docker とホスト) | `tests/trace/run_trace_tests.sh`(手順2で作る)、`python3 -B tests/trace/test_trace_format.py`、`python3 -B tests/trace/test_compare_trace.py` | — |
| 数学の L1 とゴールデン出力 | リポジトリ直下(Docker) | `tests/math/run_math_tests.sh`、`tests/math/run_math_golden.sh check` | `golden/math/SHA256SUMS` の一致 |
| 完了条件1 | リポジトリ直下 | `OMP_NUM_THREADS=1 eval/run_offline.sh <ID> <出力>`(無効)と `OMP_NUM_THREADS=1 tests/trace/run_trace.sh <full\|divergence> <ID> <出力>`。5つの出力ファイルの SHA256 を手順0の基準と比べ、`meta.txt` の `image_id` が手順0と同じことを確かめる | 入力ファイルの SHA256 一致。完全な記録は 10 GB を超えうるので、出力先の空き容量を確かめる(2026-11-01 の時点で約 553 GB) |
| ハーネス | リポジトリ直下 | `tests/harness/run_cpp_tests.sh`。手順17で `OMP_NUM_THREADS=1 eval/run_cpp.sh` を両 bag 10回ずつと `check_runs.py t8 <bag> <手順0の run01> <出力>...` | 作業用 venv、bag |
| 文書 | リポジトリ直下 | `python3 -B tests/docs/check_docs.py` | — |

完了時に実行結果と未検証の範囲を追記する。実行予定を、実行済みの結果として書かない。

### 完了時の検証結果(`bf8afe6`、2026-12-09)

詳細は[手順17の実施記録](../records/trace-b.md#手順17の最終検証と回帰確認2026-12-09)。固定イメージ `point-lio-noetic:latest` = `:pinned`(`sha256:4ffccd043d071a088d7b09e80eb78cbef3b61d777e2b4f146768bac3def2dead`)、`OMP_NUM_THREADS=1`、`git_dirty=0` で実行。

- 完了条件1・記録の決定性: 両 bag とも無効・完全×2・発散検査×2 の全5出力ファイルが手順0基準(`trace-base-3747389`)と SHA256 ビット一致、`image_id` 一致。完全・発散検査の `trace.bin` は各2回バイト一致し、すべて `trace_format.py check` を通過。
- 回帰テスト: `run_trace_tests.sh`(`trace_tests` 27件 + Python 96/10/6/7/8件 + 契約・BL-017)、`test_compare_trace.py`(15件)、`run_math_tests.sh`(`math_tests` 30件 + `ub_tests` 3件)、`run_math_golden.sh check`(13項目)、`run_cpp_tests.sh`(T5・T6・T13)すべて終了 0。
- ROS 経路 T8(各10回、`trace-base-ros-3747389/<ID>/run01` 基準): 両 bag とも10回すべて `exact=True`、`first_diff=None`、`traj.tum` SHA256 ビット一致、`loop back` 0件。Avia は `check_runs.py t8` `PASSED`。Ouster は `check_runs.py t8` が `FAILED` となったが、A の軌跡由来の `TAU` に対する `evo` 丸め誤差の超過であり、手順0基準 `run01` 同士の自己比較でも同一値(`ATE=7.385e-15`, `RPE10m_t=6.902e-16`, `RPE10f_t=1.183e-16`)で `FAILED` になることを確認した(`TAU` は変更していない)。

## 8. スコープ外

- C(Rust)の書き手と、C の記録との比較。C の範囲ごとのプランで行う
- J3・J4 の本番の閾値と許容誤差の登録。範囲ごとの付録への登録で行う。このプランの J3・J4 は差の有無だけを見る
- 前処理の L1 テストとゴールデン出力、前処理の (a, r) の登録
- ROS の経路(`pointlio_mapping`)での記録。仕様 §1 で記録しない
- T7・T9〜T12・T14 を B の基準で取り直すこと
- J6 の注入(改訂案 第4節の、時刻に比例する並進のずれ)。J6 は出力の軌跡で見るので、トレースの範囲外
- 台帳の BL-025〜027(パディング)の修正。記録のコードが同じ問題を持ち込まないことだけを、記録の決定性のテストで確かめる

## 9. 要確認

1. 照合器と検証器を Python にするか。完全な記録は 10 GB を超えうるので、純粋な Python では J2 の必須の再計算に長くかかる見込み(推測、未計測)。手順2で読みと xxHash64 の速さを測る。遅すぎれば、照合器の一部を C++ にする案を報告し、人が決める。
2. 間引きの間隔 64・最初の 100 件。手順8で数えた件数と記録の量を報告し、値を変えるかを人が決める(C の結果を見る前に確定する。仕様 §6)。
3. 完了条件3の J4 の注入は、許容誤差なし(差の有無)で確かめる(人の判断)。前処理から後の範囲の (a, r) を登録した後に、登録した値でもう一度確かめる。
4. T8 の基準(手順0)が実時間の再生で揺れた場合。ros-free-harness.md の手順0では A の ROS の実行が44回でビット一致したが、B では確かめていない。10回が一致しなければ止めて報告し、中央値実行の選び方と幅を人が決める(広げて合格にしない)。
5. BL-017 の経路に入る入力(3.7)は、手順9で作成して結合テストに使った。
6. iVox の容量の注入で、退避を起こせる合成入力が作れるか(仕様 §6、§9)。作れなければ、J3 の退避の検出力は未検証として残す。

## 10. 実装で決めたこと

仕様とこのプランの3節にない細部で、指示書で Claude Code が決めて人に示したもの。手順ごとの[実施記録](../records/trace-b.md)から移した(2026-11-18、文言は変えていない)。以後の手順の指示書とレビューの基準に含める。新しく決めたら、その手順の節をここに足す。

### 手順1

- 道具を書くときの注意: 次の条件と分岐は呼び出し側に残っている。行を並べ替えずには関数に入れられない(S0 の条件は S4i〜S6 のループも囲む)ので、道具は同じ条件を本体と同じ形で書く。
  - `time_current` の計算(`group_begin` の前)。仕様 §4.3 で S0 の入口の項目なので、関数の外に置いた
  - `advance_imu_queue` を呼ぶ条件 `imu_en && !imu_deque.empty()` と、その中の S4i〜S6 のループ
  - S7 の更新の成否の分岐(成功したときだけ `transform_group_points` を呼ぶ)

### 手順2

- 書き手は大域の `g_trace`(無効なら null)。`frame`・`call`・`s7` は書き手が数える。`rec` と `pid` は検査の関数だけを用意し、呼び出しは `rec` が手順3(`header.seq` の代入)、`pid` が手順4・7(S3c・S8)で入れる。iVox に `next_pid_` を読む関数と設定する関数を足した(単体テスト用。本体の変更なので完了条件1の対象)。
- 識別子が `NONE` に達したとき(人の判断): 次に振る番号が `NONE` になったら、そのレコードを書かずに止まり、理由 2 の終わりのレコードの `call` に `NONE` をそのまま書く。`NONE − 1` は予約しない。検証器は `call` が `NONE` の終わりのレコードを理由 2 のときだけ許す。`frame`・`s7` も同じ扱い。仕様の文の読み方を決めたもので、仕様は編集していない。
- `pid` の検査は、挿入の前に入れる点の数 n(u64)を受け取り、`next_pid + n > NONE` なら止まる(`pid` が `NONE` の点を作らない)。`NONE − 1` から1点は止まらず、続く1点で止まる(`call` と同じく、`NONE` を振ることになる時点で止まる)。
- 引数: 3つの位置引数の後は順不同のオプション。`--trace <full|divergence> <ファイル>` のときは `--trace-commit` など先頭の値の9つのオプションを必須にし、欠けや形式の違いは終了コード 2。`--trace-no-thin` は先頭に間隔 1・最初の件数 100 を書く(間隔 1 なら仕様 §6 の規則のまますべての S7 が選ばれる)。`--dump-params ""` は終了コード 2(改造の前は開けずに 1。黙って 0 にしないため)。
- 終了コード: 書き込みの失敗は 3(終わりのレコードを書かない)、範囲外の経路は 5(終わりのレコードを書く)、`OMP_NUM_THREADS` が未設定・空・正の10進整数でない・`--trace-threads` と食い違うときは 4(書き手・`readParameters`・出力のファイルより前に検査)。ペイロード長が u32 を超えるのは決定的な限界なので、3 ではなく既存の `catch` の 1 にした。記録ごとの `fflush` はせず、`fwrite` の戻り値と `ferror`、`finish` の `fflush`・`fclose` で失敗を検出する。
- `run_trace.sh`: `run_offline.sh` を写して作った(`run_offline.sh` は変えていない)。`INPUT_FILE` を与えたら合成の入力とみなして `--trace-no-thin` を渡す。`EXTRA_CXX_FLAGS` が空でない、`OMP_NUM_THREADS` が不正、出力先が空でない既存のディレクトリのときは止まる。CPU は `lscpu` の `Model name` の1行目。終了コード 3 のときだけ1回やり直し、`meta.txt` に `trace_retry=1 reason=trace_write_failure exit_code=<n>` を書き、1回目の `run.log` を `run-attempt1.log` に残す。テスト用の書き先は `POINTLIO_TRACE_TEST_FILE`(設定されていれば `meta.txt` に `trace_test_file=` を書く)。
- 合成の PLIN: `make_trace_inputs.py cut <入力> <出力> <N>` で先頭 N 件目の LiDAR レコードまでを写す(一時ファイルから hard link で置き、既存の出力は上書きしない)。長さは仮に N=15(avia。`odometry=` が10以上になる最小。N=15 で `records imu=290 lidar=15 odometry=11 cloud_frames=11`、N=14 で `odometry=10`)。確定は手順7。
- `trace_preprocess_dump` の出力は、LiDAR レコードごとに `rec`(u32)、点の数(u32)、`PL` の列。時刻が逆転して本体が捨てるレコードも出す。
- xxHash64 のテストベクトル: Cyan4973/xxHash のタグ `v0.8.2`(上流のコミット bbb27a5efb85b92a0486cf361a8635715a53f6ba)の `tests/sanity_test_vectors.h` から、シード 0 の長さ 0・1・5・17・32・63・64・100(8357・8359・8367・8391・8421・8483・8485・8557 行)を写した。Claude Code と R3 がそれぞれ原本を取得して8件の一致を確かめ、値と出所を人に示してコミットの承認を得た。

### 手順3

- `header.seq` への `rec + 1` の代入は、`pointlio_offline` でトレースの有効・無効によらず常に行う。`header.seq` を読む処理はない。`rec` の上限の検査は有効のときだけ行う。
- LiDAR の `rec` は `lidar_seq_buffer`(`time_buffer` と同じ順に積み下ろす deque)で持ち回す。S1b の LiDAR の `rec` と、足した IMU の件数・先頭は大域の変数に写す。`MeasureGroup` は変えない。この deque と変数への書き込みは、トレースが有効なときだけ行う(差し戻しで決めた)。ROS の経路と無効の経路は改造の前と同じ動きになる。
- 元の添字、ボクセルの割り当て、時刻のソートの写像は、出力先のポインタを渡したときだけ集める。写像を求めるときは添字の列を同じ比較で安定ソートし、点もその写像で並べ替えるので、記録する写像と実際の並べ替えは同じものになる。
- トレースが有効なときは、`space_down_sample` が偽、`imu_en` が偽、`use_imu_as_input` が真、LiDAR が avia・ouster 以外の設定を、開始時に終了コード 1 で拒む(差し戻しで決めた)。検査は書き手を作った後なので、先頭だけの `trace.bin` が残る。トレースが無効なら今までどおり進む。
- 外部の出所との照合は `tests/trace/check_trace_sources.py` に置く。S2b の点の数は、S9 が手順7まで記録されないので、`cloud_frames.txt` の時刻と、S1b の `lidar_end_time` を ROS の丸め方で丸めた値で対応を取る。
- 開発用の bag には時刻の逆転も0点の点群もないので、`make_trace_inputs.py` に `reverse`(1件の時刻を前の記録より前にする)と `blind`(1件の点をすべて原点に置く)を足し、合成の PLIN で破棄の記録を確かめる。

### 手順4

- `Set_init` と `init_attitude` は分岐の出力先 `uint8_t*`、`AddPoints` と `init_map_frame` は退避の出力先を受ける(既定は null)。退避の出力先は完全な記録のときだけ渡す。
- 地図の要約は、`IVox` の LRU の順にたどる関数と `IVoxNode` の `pids()` を使い、`trace.h` のテンプレート関数でハッシュを計算する。呼ぶのは完全な記録で地図を作ったときだけ。
- `check_pid_insertion` は `init_map_frame` の中の `AddPoints` の直前に置く。止まると S3c の IN の後に理由 2 の終わりのレコードが来る。
- 形式の検証器は、S1b → S3a の対(0か1回)→ S2b の対 → S3b の対(0か1回)→ S3c の対(0か1回)の順と、段階の有無、S1b の `need_init` と直前の S3a の結果の一致、`trigger_rec`・`lidar_rec` と S1a の列の照合を課す。開いたフレームの段階 8 以降は、地図がないときと S3c があるフレームで落とす。
- `check_trace_sources.py` の引数の最後に正準設定の YAML を足す(`init_map_size`、格子の大きさ、外部パラメータ、`extrinsic_est_en` を読む)。S3a の平均は PLIN の値から Python の f64 で作り直してビットで比べ、地図の要約は記録の点から作り直す。S3b の入口の状態は既定値・設定の値とビットで比べる。
- S3b の `rot`・`acc` の数値と S3c の世界座標の点は、許容誤差を持ち込まないためこの手順では照合せず、手順11の再実行でビット一致を確かめる。
- `trace_tests` のソースに `src/IMU_Processing.cpp` を足した(`Set_init` を単体テストから呼ぶため)。ほかの対象とフラグは変えていない。

### 手順5

- `update_iterated_dyn_share_IMU` に、飽和の判定と残差 `z_IMU` の出力先(既定は null)を足した。反復の中で `h_dyn_share_modified_2` の直後に写す。`maximum_iter` は 1 に固定なので、どの反復の値かの曖昧さはない。出力先は完全な記録のときだけ渡す。
- S0 の OUT は `advance_imu_queue` の後に書く。IMU がないか待ち行列が空のときは、`group_begin` の直後に書く。待ち行列の4値は S0 と S4g で同じ関数で作る。
- 検証器は、組に入るフレーム(地図ができていて、S3b・S3c で終わらないフレーム)で組の数が `len(time_seq)` に合うこと、組の段階の順(S0 → S4i と、`dt_cov > 0` のときだけ S5 → S6 の繰り返し → S4g)、S0 の `idx`・`is_first_frame`、対の中の時刻の関係(S4i・S4g の `predict_last`・`dt`、S5 の `update_last`・`dt_cov`。完全一致)、OUT の `state_hash`・`cov_hash` と本体の一致を課す。`time_update_last` は S0 と S5 の OUT から追い、`dt_cov` は C++ と同じ f64 の引き算と `> 0.0` で比べる。発散の検査の記録には時刻の検査を課さない。組の終わりの判定は1か所にまとめた(手順6で S7 の OUT に移す)。

### 手順6

- 関数の中にしかない量は、既定が null の出力先で外へ出す。`update_iterated_dyn_share_modified` は分岐(0: `n > dof_Measurement`、1: それ以外、2: `valid` が偽)と `z`・`h_x`。`GetClosestPoint` は近傍点の `pid` と距離、範囲外の候補の最小の距離(`KNNPointByCondition` の距離のループで、出力先があるときだけ求める)。次の候補は BL-012 の `next`。`h_model_output` の点ごとの項目は、大域の `trace_s7_observation`(完全な記録の S7 の間だけ設定する)に書く。範囲内の候補の選び方と並びは変えていない。
- 記録する経路は `GetClosestPoint` に `5.0` を直に渡し、記録しない経路は既定の引数(5.0)を使う。値は同じ。
- S7 の入口の項目と共分散は呼び出しの前に読んで保持し、出口で間引きが決まってから IN、OUT の順に書く(`call` の順は IN・OUT のまま)。保持の間にほかの記録は書かない。
- 「フレームの最初・最後の S7」は `k == 0`・`k + 1 == time_seq.size()`。まれな分岐の数え上げは、`valid` が真なら分岐 0・1、偽なら失敗の分類 1〜3 の5つの枠で、ほかの規則で選ばれたかによらず数える。
- 失敗の分類は、`esti_plane` が真の点があれば 3、平面を当てはめた点があれば 2、それ以外は 1。
- 平面の残差の最大は、5点すべてを `esti_plane` と同じ f32 の式で計算し、NaN が1つでもあれば NaN を記録する(仕様に NaN の扱いがないため「最大は NaN を伝える」と読んだ。仕様は変えていない)。
- 検証器は、S7 の項目の復号、組の終わりを S7 の OUT にした組の順、`s7` の連続、`idx`・`k`・n と S0・`time_seq` の一致、最初の S7 と地図の要約の有無、IN と OUT の「共分散を記録したか」の一致、`valid`・分岐・有効点の数・採否の整合、点ごとの形式の整合(近傍点と次の候補の距離 < 25、範囲外の候補 ≥ 25、(距離, `pid`) の昇順、次の候補があれば近傍点は5点)、OUT のハッシュと本体の一致、記録から計算し直した間引きと IN の「記録するか」の一致を課す。
- 手順5から引き継いだ3件(S5 の IN の `cov_hash`、S4i の `imu_time < time_current`、組の後のフレームの段階の文言)を行った。

### 手順7

- S9 は `publish_odometry` の `set_posestamp` の直後に書き、位置・クォータニオンと丸めた時刻は実際に出力するメッセージから読む。Shoemake の分岐は同じ状態の回転行列から Eigen と同じ厳密比較・同値時の添字順で求める。
- `publish_odometry_without_downsample=true` は、トレース有効時だけ開始時に拒む(S7 の IN の保留中に S9 の `call` が入るため)。無効時の経路は変えない。
- S8 の挿入添字と退避セルは `MapIncremental` の省略可能な出力先で集める。`pid` の上限は完全・発散の検査とも `AddPoints` の直前に検査する。呼ばない S8 も IN の `call` を進め、OUT は作らない。
- `Nearest_Points` は pid を持たないので、完全な記録の探索時に pid と実際の近傍点の `PW` を対応させて保持する。S8 の入口で、実際に読む `Nearest_Points` の件数・順序・正規値が保持したものとバイト一致することを検査してから、pid の列をハッシュにする。座標・順序・件数を変える負例を置いた。
- 検証器は、S9・S8 の全項目、組の完了数、S9 → S8 の順、呼ばない場合の OUT の禁止、挿入添字と pid の範囲を検査する。正常なフレームの末尾で S9 または S8 が欠ける記録も拒む。既存の Group・S7・Source のテスト入力には、必要な S9・S8 を足した(以前は未実装のため末尾を省略していた)。
- `check_s8_s9.py` は、S9 と `odom.bin` の件数・丸めた時刻・位置・姿勢のバイト一致、S9 と最後の S7 の状態ハッシュ、S8 の入口と同じフレームの S7 の世界座標・近傍 pid のハッシュ、挿入 pid の連続を検査する。J2 全体の照合器は手順8のまま。
- 合成 PLIN の長さは avia の先頭 LiDAR 15 件で確定した。S9・呼んだ S8 が各11件、間引く完全な記録の共分散を記録しない S7 が6,545件あることを確認した。自動テストは前二者が各10件以上、後者が1件以上を要求する。従来の仮の長さで必要な経路を通るため、切り出す件数そのものは変更しない。
- S8 の単体テスト(実際の `MapIncremental` の挿入添字・退避・挿入なし・`pid` の上限)は、`laserMapping.cpp` をリンクする対象が要るので、`trace_tests` ではなく `math_tests`(`TraceS8.ActualInsertionIndicesEvictionsAndPidOverflow`)に置いた。`run_trace_tests.sh` だけでは走らず、`tests/math/run_math_tests.sh` で走る(R3 の軽微4)。
- S8 の入口で、保持した近傍点と実際に読む `Nearest_Points` が食い違ったときは `std::runtime_error` を投げ、既存の catch で終了コード 1(終わりのレコードなし)になる。B の内部の不整合の検出なので、3.2 の表の 1(既存の例外)に含める(R3 の軽微5)。

### 手順12

- `pointlio_trace_replay <入力 PLIN> <設定 YAML> <完全トレース> --through-s6` は、S0・S4i・S5・S6・S4g を記録した入口から単独で再実行する。S6 の `G_m_s2` は最初の S1b EV から復元する。全体の形式と段階間の配線は `trace_format.py check` と `compare_trace.py j2` で確かめる。
- S7 OUT に共分散があるときは記録の共分散を使う。間引き後の S4i・S4g は状態・時刻のビット一致、非ゼロの代用行列の不変、記録間の共分散ハッシュと非有限フラグの一致を確かめ、別に集計する。間引いた区間で再計算した共分散を用いる照合は手順13で行う。

### 手順13

- `pointlio_trace_replay <入力 PLIN> <設定 YAML> <完全トレース> --through-s9` は S9 EV と、それに続く S8 IN・OUT まで照合する。S7 では S2b OUT の点と組の区切りを復元し、各フレームの最初の更新前に iVox の要約ハッシュを照合する。S8 は S7 OUT で記録した世界座標と、記録された近傍 pid に一致する iVox の点を使う。確認済みの挿入と退避が次のフレームの地図になる。S9 の時刻は S1b EV、状態は最後の S7 OUT から与える。
- S7 IN に共分散がある場合は記録の値を使う。共分散を記録していない S7 の実行結果は次の段階へ引き継ぎ、S4i・S4g・S7 の状態、共分散ハッシュ、非有限フラグを実際の計算結果で照合する。各段階に与える状態は記録から復元する。

### 手順14

- 通常の判定では完全トレース2本を `python3 -B tests/trace/trace_format.py check <トレース>` で検証してから、`python3 -B tests/trace/compare_trace.py j1 <基準の完全トレース> <比較する完全トレース>` で照合する。J1 は入力・設定の SHA256 とスレッド数を照合し、呼び出しの識別子と仕様 §4.3 の J1 欄を `call` の順にビット列で比べる。最初の不一致の `call` と段階、および分かる場合は項目を報告する。段階間の対応は J2 照合で確認する。
- `bash tests/trace/run_j1_injections.sh <新しいリポジトリ外の出力先> [データ ID]` を使う。データ ID を省くと Avia の先頭 LiDAR 15件、指定すると正準 PLIN 全体を固定 Docker で実行する。一時コピーで注入した版と、同じコピーで注入を無効にした版をそれぞれ元の B と比べる。時刻の注入対象は、基準トレースで予測に使った IMU と S9 を出した LiDAR の `rec` から選ぶ。最初の不一致と、予測の時刻・dt および出力時刻への伝播を確認する。終了3は無効として記録し、同じ条件で一度再試行する。

### 手順15

- `bash tests/trace/run_j2_injections.sh <新しいリポジトリ外の出力先> [データ ID]` を使う。データ ID を省くと Avia の先頭 LiDAR 15件、指定すると正準 PLIN 全体を固定 Docker(`OMP_NUM_THREADS=1`、`--network none`)で実行する。一時コピーの `src/laserMapping.cpp` に5種の配線誤り(`s2b-points`・`s6-imu`・`s4g-cov`・`s7-state`・`s9-state`)を注入し、実計算の入力を本来の出力元より1つ前の出力へ差し替える。
- 無注入対照は基準に対して J2・J1 の不一致0件および4出力ファイル(`traj.tum`・`odom.bin`・`cloud.bin`・`cloud_frames.txt`)のビット一致を確認する。各注入は形式検証(`trace_format.py check`)の通過、該当 `call` で実際に1つ前の出力が渡されたこと、`compare_trace.py j2` が期待する `call`・段階・`frame`・`group` で最初の不一致を報告することを確認し、`s9-state` では `odom.bin`(352バイト/件)の姿勢変化と S9 EV との一致も確認する。終了3は無効として記録し、同条件で1回再試行する。

### 手順16

- `pointlio_trace_replay <入力 PLIN> <設定 YAML> <基準トレース> --through-s9 --write <出力トレース>` を追加した(`--write` は `--through-s9` 併用時のみ許可)。基準トレースの各段階の入口から独立に再実行し、レコード識別子の一致を確認しながら再実行結果を書き出す。`--write` 非指定時の既存挙動は変えていない。
- `compare_trace.py` に `j3` と `j4` を追加した。`j3` は仕様 §4.3 の離散項目を完全一致で比べ、S7 OUT の点ごとの「例外」項目は除外する。`j4` は仕様 §4.3・§5.4 に従い共分散非記録(`selected=0`)の S7 OUT を除外したうえで、浮動小数点項目をビット列で比較し、候補側の非有限値(NaN/Inf)を無条件に拒否する。
- `bash tests/trace/run_j345_injections.sh <新しいリポジトリ外の出力先> [データ ID]` を使う。固定 Docker(`OMP_NUM_THREADS=1`、`--network none`)で一時コピーに12種の注入(J3 4種・J4 8種・J5 2種×完全/発散検査)を入れ、無注入対照の形式検証・J3/J4/J5 通過と各注入の検出を確認する。`ivox-capacity` の退避検証は合成入力でテスト用容量上書き(`POINTLIO_IVOX_CAPACITY=16`、注入時 15)により行う。

## 11. 次の手順への引き継ぎ

前の手順のレビューで残し、まだ行っていないもの。行った手順の実施記録に「行った」と書き、ここから消す。

## 完了時に記録するもの

- **改造したファイルと記録のための分岐の数**(`3747389..bf8afe6` のトレース関連コミット):
  - 新規追加(2ファイル): `src/trace.h`、`src/trace.cpp`
  - 既存変更(16ファイル): `CMakeLists.txt`、`include/IKFoM/IKFoM_toolkit/esekfom/esekfom.hpp`、`include/ivox/ivox3d.h`、`include/ivox/ivox3d_node.hpp`、`src/Estimator.cpp`、`src/Estimator.h`、`src/IMU_Processing.cpp`、`src/IMU_Processing.h`、`src/laserMapping.cpp`、`src/li_initialization.cpp`、`src/li_initialization.h`、`src/mapping_core.h`、`src/offline_main.cpp`、`src/point_order.h`、`src/preprocess.cpp`、`src/preprocess.h`
  - 記録のための分岐の数(本体既存ファイル内、新規 `src/trace.*` を除く): `if (g_trace ...)` トップレベル分岐 38か所(`src/li_initialization.cpp` 18、`src/laserMapping.cpp` 17、`src/IMU_Processing.cpp` 2、`src/offline_main.cpp` 1)、`g_trace->full()` 等の内側分岐 15か所(`src/laserMapping.cpp` 14、`src/offline_main.cpp` 1)、省略可能出力ポインタ等の分岐 22か所(`esekfom.hpp` 9、`src/preprocess.cpp` 4、`src/point_order.h` 3、`src/offline_main.cpp` 3、`src/Estimator.cpp` 2、`include/ivox/ivox3d.h` 1)。
- **判定に使う B のコミット**: `bf8afe6`(`src/`・`include/`・`CMakeLists.txt`・`tests/trace/` の最終版。手順17のコミットは文書・コマンド表の更新のみ)。タグを打つかは人の判断。
- **完了条件1〜3の結果(両 bag)**:
  - 完了条件1・決定性: 手順17で `bf8afe6` にて両 bag の無効・完全×2・発散検査×2 を再確認し、すべて手順0基準とビット一致・2回バイト一致。
  - 完了条件2: 手順10〜13で両 bag の全15段階(S1a〜S9・S8、間引き区間の共分散連鎖を含む)を再実行しビット一致を確認。隠れた状態を与えない負例で不一致を確認。
  - 完了条件3: 手順14(J1 4種)・手順15(J2 配線5種)・手順16(J3 4種・J4 8種・J5 2種×2モード)で、合成入力・両 bag において形式検証通過のうえ期待した最初の不一致を検出することを確認(Ouster の `j5-*-nan-cov` は下記未検証)。
- **記録の量・手順8の件数・仕様 §9 の実測値**(`bf8afe6`):
  - Avia(`avia-quick-shack`): 完全 1,056,762,560 B(2,477,386 レコード)、発散検査 16,621,203 B。S2b フレーム 490(処理フレーム・S9 は 487)、ダウンサンプル後点数 `n'` は最小 0 / 中央値 654.5 / 最大 1,674 / 合計 402,142。組(S0=S7) 400,712 件(間引き選択 7,614 件)、`dt_cov > 0` の IMU 更新(S5) 9,873 件。
  - Ouster(`ouster-nc-quad-easy`): 完全 9,325,740,648 B(28,661,844 レコード)、発散検査 191,237,403 B。S2b フレーム 1,991(処理フレーム・S9 は 1,985)、ダウンサンプル後点数 `n'` は最小 0 / 中央値 6,637 / 最大 7,591 / 合計 12,808,029。組(S0=S7) 4,751,156 件(間引き選択 78,605 件、うち有効点30以上 149/1,829、失敗1 83/83)、`dt_cov > 0` の IMU 更新(S5) 19,847 件。
  - 仕様 §9 の第4.4節「隠れた状態の漏れ」は、手順10〜13の完了条件2で両 bag 全段階ビット一致を確認し漏れがないことを確かめた。
- **手順0の T8 の基準の揺れ**: 手順0で両 bag 10回ずつ `traj.tum` の SHA256 が完全一致(揺れ0。ただし ouster 最初の run07 のみ `rosbag record` 失敗で取り直し)。手順17の `bf8afe6` でも両 bag 10回すべて手順0基準と `exact=True`・`traj.tum` ビット一致。
- **未検証の範囲**:
  - 仕様 §9 の残り: (a) OpenMP 有効ビルドで Eigen 行列積が並列になる大きさがあるか・和の順が変わるか(現行は `OMP_NUM_THREADS=1` 固定のため未計測)、(b) 既定容量 1,000,000 セルを埋めて iVox 退避を起こす合成入力(手順16は一時コピーのテスト用容量上書き `16 -> 15` で退避検出を確認、要確認6)、(c) S9 の比べ方と Shoemake 分岐の扱い(付録登録時に人の承認で確定)。
  - 固定摂動 `fixed-perturb` の全段階・登録済み `(a, r)` での再確認(要確認3。各範囲の `(a, r)` 登録後に実施)。
  - Ouster 全区間の `j5-*-nan-cov`(共分散 NaN 注入による近傍探索の $O(N^2)$ 劣化のため手順16で未完走。合成・Avia で確認済み)。
  - T7・T9〜T12・T14 の B 基準での取り直し(スコープ外)。`check_runs.py` の `TAU` を B 基準に更新するかは未判断。
