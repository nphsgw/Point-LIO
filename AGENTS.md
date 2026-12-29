通常作業の開始・交代・終了検査は [共通手順](agents/handoff/workflow.md) に従い `python3 -B agents/tools/session_start.py` を実行する。独立レビューは依頼書の範囲だけを読む。

# プロジェクトの地図

## 概要

Point-LIO(LiDAR-慣性オドメトリ。本リポジトリは grid-map 付きの fork)を Rust で再実装し、精度・性能・安全性がどれだけ変わるかを測る検証プロジェクト。全体計画は [docs/rust-reimplementation-verification-plan.md](docs/rust-reimplementation-verification-plan.md)。進捗・次の作業・文書の関係は [docs/README.md](docs/README.md)(進捗の正本はここだけ)。

比較は A→B、B→C、C→D で行う。A→B の差がバグ修正の効果、B→C の差が移植の効果(言語・数値ライブラリ・メモリ配置・探索順を含む。言語だけの効果とは言わない)、C→D の差が設計変更・最適化の効果。A→C を直接比べない。

- A: 現状の C++(上流 `4b86a46` + 挙動を変えないハーネス化。タグ `A-v1`)
- B: C++ でバグ修正したもの(台帳で承認された修正だけ。メモリ/UB 系も含む)
- C: Rust 実装(B のアルゴリズム・演算順・スレッド構成を保つ)
- D: C を改良した Rust(C の完成後にだけ作る)

## 技術スタックと構成

C++14 / ROS1(catkin)/ Eigen3 / PCL 1.8 / OpenMP(任意)。READMEの動作確認環境は Ubuntu 20.04 + noetic。地図は ikd-tree ではなく iVox。状態推定は IKFoM(MTK)。

| パス | 責務 |
| --- | --- |
| src/ | C++ 本体(laserMapping, Estimator, IMU_Processing, preprocess, li_initialization)。ROS ノードは laserMapping_node.cpp、ファイル駆動の `pointlio_offline` は offline_main.cpp |
| include/ivox/ | iVox 地図 |
| include/IKFoM/ | 状態推定(多様体 ESEKF) |
| config/, launch/ | センサ別設定(avia, horizon, ouster64, velody16) |
| eval/ | 評価用の実行スクリプト、評価 bag 向けの起動・設定の上書き、正準設定(eval/config/canonical) |
| tests/ | 検証テスト(harness: T1〜T14、math: 数学 L1・TSan 回帰、preprocess: 前処理 L1・ゴールデン照合・注入確認、ivox: iVox L1・ゴールデン照合・注入確認、trace: トレース J1〜J5・契約テスト、docs: 文書整合・作業状態棚卸し) |
| docs/ | 計画・仕様 |
| agents/ | 開発ルール・手順・移植ごとのプラン |
| rust/ | Rust 実装(C)。Cargo のワークスペースで、範囲ごとに crate を置く。範囲ごとの状態は [docs/README.md](docs/README.md) の1節 |

bag は `~/data/slamrun`、ハーネスの入力ファイルは `~/data/slamrun-input`、実行結果は `~/data/slamrun-runs`(いずれもリポジトリ外。[docs/evaluation-data.md](docs/evaluation-data.md))。ゴールデン出力は golden/(数学と状態の表現は golden/math、前処理は golden/preprocess)。

## 主要コマンド

| 操作 | 実行場所 | コマンド・参照先 | 前提条件 | 使わないもの(理由) |
| --- | --- | --- | --- | --- |
| ビルド(C++) | リポジトリ直下(Docker) | 初回のみ `docker build -t point-lio-noetic -f docker/Dockerfile docker` と `docker/check_packages.sh`(全パッケージの版を `docker/packages.lock` と照合)。ビルドは `docker run --rm -v "$PWD":/ws/src/point_lio:ro point-lio-noetic bash -c '. /opt/ros/noetic/setup.sh && . /ws/devel/setup.sh && cd /ws && catkin_make --cmake-args -DCATKIN_WHITELIST_PACKAGES=""'`。ネットワークなしでは対象を絞る(例 `catkin_make math_tests math_golden pointlio_offline --cmake-args -DCATKIN_WHITELIST_PACKAGES=""`) | Docker。イメージに ROS noetic・glog・livox_ros_driver 入り。この表でタグを書かない `point-lio-noetic` は `:latest`。`point-lio-noetic:pinned` は固定した Dockerfile から一度だけ作ったイメージ(ID `sha256:4ffccd04…`)で、作り直さない([計画書](docs/rust-reimplementation-verification-plan.md) の決定事項(2026-10-31)の7)。`:pinned` があるときは初回の `docker build` をやり直さず、`:latest` が `:pinned` と同じ ID であることを `docker image inspect` で確かめる。全体ビルドはネットワークが要る: livox_ros_driver の CMake が Livox-SDK を版の指定なしで毎回 GitHub から clone する(既知の問題で、版は固定していない。`docker/packages.lock` の照合の対象外。point_lio が使うのはメッセージ型だけ) | ホスト直での `catkin_make`(ホストは noetic 環境ではない)。引数なしの `catkin_make`(イメージのキャッシュの `CATKIN_WHITELIST_PACKAGES=livox_ros_driver` を引き継ぎ、終了0でも point_lio をビルドしない)。成果物は `--rm` で消える |
| 実行(C++) | リポジトリ直下 | `eval/run_cpp.sh <avia-quick-shack\|ouster-nc-quad-easy> <出力ディレクトリ>`(ビルド・bag 再生・記録・TUM 変換まで。出力は `traj.tum`、`cloud.bag`、`meta.txt`、各ログ。決定性の確認用に環境変数 `PLAY_RATE`・`RVIZ=1`) | Docker イメージ `point-lio-noetic:latest`、bag が `~/data/slamrun`(SHA256 不一致なら中止) | `mapping_<sensor>.launch` の直接実行(rviz が起動する。Ouster は `scan_line` が 64 のままで OS0-128 に合わない)。実時間再生なので性能の数値には使わない |
| 入力ファイルの作成 | リポジトリ直下(Docker) | `docker run --rm -v "$PWD":/ws/src/point_lio:ro -v ~/data/slamrun:/data:ro -v ~/data/slamrun-input:/input point-lio-noetic bash -c '. /opt/ros/noetic/setup.sh && . /ws/devel/setup.sh && python3 /ws/src/point_lio/eval/extract_input.py /data/<bag> /ws/src/point_lio/eval/config/canonical/<ID>.yaml /input/<ID>.plin'` | bag の SHA256 一致(コマンドは照合しない)。既存の `.plin` を上書きしないよう、`/input` には新しいディレクトリをマウントし、作成後の SHA256 が docs/evaluation-data.md と一致してから `~/data/slamrun-input` へ移す | `~/data/slamrun-input` を書き込み可でマウントした作成(`extract_input.py` が既存の `<ID>.plin` を置き換える) |
| 実行(ファイル駆動) | リポジトリ直下 | `eval/run_offline.sh <ID> <出力ディレクトリ>`(ビルドと `pointlio_offline` の実行。出力は `traj.tum`、`odom.bin`、`cloud.bin` など。形式は src/offline_output.h) | Docker イメージ `point-lio-noetic:latest`、入力ファイルが `~/data/slamrun-input`(SHA256 不一致なら中止)。全体ビルドを走らせるのでネットワークが要る(ビルド(C++)の行) | — |
| トレースの取得(B) | リポジトリ直下 | `OMP_NUM_THREADS=1 tests/trace/run_trace.sh <full\|divergence> <avia-quick-shack\|ouster-nc-quad-easy> <出力ディレクトリ>`(出力は `trace.bin` と `run_offline.sh` と同じ出力群。合成入力は `INPUT_FILE=<plin>` を渡す)。形式検証 `python3 -B tests/trace/trace_format.py check <trace.bin>`、照合 `python3 -B tests/trace/compare_trace.py <j1\|j2\|j3\|j4\|j5> ...` | Docker イメージ `point-lio-noetic:latest`（`:pinned` と同じ ID を確認）、`~/data/slamrun-input` の入力ファイル(`.plin`)と `docs/evaluation-data.md` の SHA256 一致(合成入力は `INPUT_FILE=<plin>`)、`OMP_NUM_THREADS` 必須、`EXTRA_CXX_FLAGS` 空(V0 固定)、出力先は空または新規。完全トレースは 10 GB 規模になるため空き容量を確認。全体ビルドを走らせるのでネットワークが要る | 既存の非空ディレクトリへの出力(`run_trace.sh` が拒否)。`EXTRA_CXX_FLAGS` の指定 |
| トレースのテスト | リポジトリ直下(Docker とホスト) | 一括 `tests/trace/run_trace_tests.sh`(C++ `trace_tests` 27件 + 合成入力の結合 + Python 単体・契約テスト)。ホスト単体 `python3 -B tests/trace/test_trace_format.py`、`python3 -B tests/trace/test_compare_trace.py`、`python3 -B tests/trace/test_compare_j1.py`、`python3 -B tests/trace/test_j2_injections.py`、`python3 -B tests/trace/test_compare_j3_j4.py`、`python3 -B tests/trace/test_trace_step9.py`。注入確認 `bash tests/trace/run_j1_injections.sh <出力先> [ID]`、`run_j2_injections.sh`、`run_j345_injections.sh` | `run_trace_tests.sh` は Docker イメージ `point-lio-noetic` と `avia-quick-shack.plin`(SHA256 一致)が必要。S8 の C++ 単体テスト(`TraceS8`)は `tests/math/run_math_tests.sh` で走る | — |
| ハーネスのテスト | リポジトリ直下 | 抽出 `tests/harness/run_extract_tests.sh`(T1〜T4)、C++ `tests/harness/run_cpp_tests.sh`(T5・T6・T13)、設定 `tests/harness/run_t11.sh <ID> <run_offline の出力>`、結合 `~/clone/slamrun/.venv/bin/python -I tests/harness/check_runs.py <t7\|t8\|t9\|t10\|t12\|t14> ...`(引数はファイル先頭の説明)、注入確認 `bash tests/harness/run_harness_injections.sh <出力先>` | 入力ファイル、bag(`run_cpp_tests.sh` と `run_extract_tests.sh` は入力ファイルの SHA256 を照合しないので、走らせる前に docs/evaluation-data.md の値と照合する)。作業用 venv `~/clone/slamrun/.venv`(evo 1.37.1・rosbags・scipy。内容の記録は tests/harness/venv.lock で、そこから作り直す手順は未検証)。T7・T8 の基準の run01 は [ros-free-harness.md](agents/plans/ros-free-harness.md) の手順0の記録(`~/data/slamrun-runs/baseline-step0`)。C++ と T11 のスクリプトは全体ビルドを走らせるのでネットワークが要る | — |
| 数学の L1 テスト | リポジトリ直下(Docker) | `tests/math/run_math_tests.sh`(gtest の引数を渡せる)。BL-002 TSan 回帰は `tests/math/run_tsan_tests.sh` | Docker イメージ(libgtest-dev 入り)。全体ビルドを走らせるのでネットワークが要る | — |
| サニタイザ付きビルド(ASan+UBSan・TSan) | リポジトリ直下(Docker) | 上記ビルドの `catkin_make` を、ASan+UBSan は `catkin_make --cmake-args -DCATKIN_WHITELIST_PACKAGES="" -DCMAKE_CXX_FLAGS_DEBUG="-g -fsanitize=address,undefined,float-cast-overflow -fno-omit-frame-pointer" -DCMAKE_EXE_LINKER_FLAGS="-fsanitize=address,undefined,float-cast-overflow"`、TSan は `catkin_make pointlio_mapping --cmake-args -DCATKIN_WHITELIST_PACKAGES="" -DCMAKE_CXX_FLAGS_DEBUG="-g -fsanitize=thread -fno-omit-frame-pointer" -DCMAKE_EXE_LINKER_FLAGS="-fsanitize=thread -B/usr/lib/gcc/x86_64-linux-gnu/10"` に替える。`docker run --rm` は成果物が消えるため同一コンテナ内でビルドから実行まで通し、実行時は `--security-opt seccomp=unconfined` と `setarch $(uname -m) -R` を付ける(ROS 経路の `detect_leaks=0`・bag マウント・起動手順の詳細は[実行記録](docs/phase1-static-and-sanitizer-validation.md)) | 同上。確認の状況は [docs/README.md](docs/README.md) 1節のフェーズ1 | `CMAKE_CXX_FLAGS` への指定(CMakeLists.txt が `-O3` で上書きする)。MSan は固定イメージの環境制約(GCC 9 のみ・未計装ライブラリ)で未実行 |
| 文書の整合性の検査 | リポジトリ直下(ホストの `python3`) | `python3 -B tests/docs/check_docs.py`(終了0で指摘なし。検査 D1〜D10 の内容は docs/README.md の5節)。契約テスト `python3 -B tests/docs/test_check_docs.py`。作業状態・ブランチ棚卸し `python3 -B tests/docs/check_workspace.py`(契約テスト `python3 -B tests/docs/test_check_workspace.py`)。hook 有効化 `git config core.hooksPath .githooks`(`.githooks/pre-commit`) | git | — |
| ゴールデン出力の検証 | リポジトリ直下(Docker) | 数学と状態の表現: `tests/math/run_math_golden.sh check`(形式と出所は golden/math/README.md)。前処理: `tests/preprocess/run_preprocess_golden.sh check`(形式と出所は golden/preprocess/README.md)、L1 テスト `tests/preprocess/run_preprocess_tests.sh`、注入確認 `bash tests/preprocess/run_preprocess_injections.sh golden/preprocess <出力先>`。iVox: L1 テスト `tests/ivox/run_ivox_tests.sh`、部品ゴールデン `tests/ivox/run_ivox_golden.sh check <ディレクトリ>`、照合器契約テスト `python3 -B tests/ivox/test_compare_ivox_golden.py`、注入確認 `bash tests/ivox/run_ivox_injections.sh <基準ディレクトリ> <出力先>` | Docker イメージ(数学のスクリプトはタグなし=`:latest` を使い全体ビルドでネットワークが要る。前処理・iVox は `:pinned` を照合・`--network none`・対象絞りビルド)。`write`・`check` の前に `:latest` が `:pinned` と同じ ID であることを確かめる。`golden/math/SHA256SUMS` および `golden/preprocess/SHA256SUMS` の一致(`golden/ivox/` は着手ゲート承認後に作成) | `write`(人の承認と専用コミットが要る。`run_preprocess_golden.sh write`・`run_ivox_golden.sh write` は第 2 引数省略時に確認なしで承認済み `golden/` を直接上書きするため、検証書き出しは必ず別ディレクトリを指定する) |
| Rust ビルド・テスト(共通) | リポジトリ直下(Docker) | 初回のみ `docker/build_rust_image.sh`(土台 `point-lio-noetic:pinned` のイメージ ID とパッケージを照合してから `point-lio-rust` を作る)。ビルド `rust/run.sh build --release --locked --offline`。テスト `rust/run.sh test --release --locked --offline`。clippy `rust/run.sh clippy --release --locked --offline --all-targets -- -D warnings`。fmt `rust/run.sh fmt --all -- --check`。`rust/run.sh` の引数はそのまま `cargo` へ渡す(`--network none`、成果物は `--rm` で消える) | Docker イメージ `point-lio-rust`。Rust 1.99.0 を `rust/rust-toolchain.toml` で固定。依存クレートなし | ホストの `cargo`(ホストの glibc の libm が混ざり、B→C の差に libm の版の違いが入る)。`RUSTFLAGS`・`target-cpu` の指定(FMA が入り、B の V0 と演算が変わる) |
| Rust 数学ゴールデン照合・手順6検査 | リポジトリ直下(Docker + ホスト `python3`) | 数学ゴールデン照合 `rust/run_math_golden.sh <リポジトリ外の新しい出力ディレクトリ>`(既定は実計算。ホストの共通照合器を使用)。単一部品は `POINTLIO_MATH_COMPONENT=<名前>`(部分照合と明記)、Red の再現は `POINTLIO_MATH_STUB=nan`(終了2)または `zero`(終了1)を照合コマンドに付ける。手順6の検査 `bash rust/check_math_step6.sh <リポジトリ外の新しい出力先>`([検証記録](docs/math-step6-validation.md)。終了0だけでは逆アセンブルの確認を通過とみなさない)。照合器の契約テスト `python3 -B tests/math/test_compare_math_golden.py` | Docker イメージ `point-lio-rust`、`golden/math/SHA256SUMS` の一致、ホストの `python3`。手順6にはホストに Rust v0 の名前を復元できる binutils が必要(2.42 で確認) | 同上(ホストの `cargo`、`RUSTFLAGS`・`target-cpu` の指定) |
| Rust 前処理ゴールデン・実トレース照合 | リポジトリ直下(Docker + ホスト `python3`) | 前処理ゴールデン照合 `rust/run_preprocess_golden.sh <リポジトリ外の新しい出力ディレクトリ>`(Red 再現は `POINTLIO_PREPROCESS_STUB=nan`(終了2)または `zero`(終了1))。前処理実トレース照合 `rust/run_preprocess_trace_replay.sh <avia-quick-shack\|ouster-nc-quad-easy> <Bトレース出力先> <リポジトリ外の新しい出力ディレクトリ>`(4 段階リプレイ Red は `POINTLIO_PREPROCESS_REPLAY_STUB=<s2a\|s2b\|s3a\|s3b>` を付与、終了1) | Docker イメージ `point-lio-rust`、ホストの `python3`。ゴールデン照合は `golden/preprocess/SHA256SUMS` 一致。実トレース照合は `~/data/slamrun-input/<ID>.plin`(SHA256 一致)と、上の「トレースの取得(B)」の `full` モードで取った B 完全トレース(`mode=0, writer=0`) | リポジトリ内の出力先(`output must be outside the repository` で終了2)。ホストの `cargo`、`RUSTFLAGS`・`target-cpu` の指定 |

未記入のコマンドは推測して実行しない。必要な操作について確認する。

## 作業前に読むもの

[agents/README.md](agents/README.md) で対象に合うルールを選ぶ。複数該当したらすべて読む。

- テストの追加・ゴールデン出力・許容誤差: [agents/rules/testing.md](agents/rules/testing.md)
- Rust への移植・数値の等価性・unsafe: [agents/rules/rust-port.md](agents/rules/rust-port.md)
- B のバグ修正・B の挙動を変えない改造・Rust への移植の実装: [agents/codex-handoff.md](agents/codex-handoff.md)(製品名は共通手順の担当に読み替える)

矛盾する指示や未確定の仕様は、該当箇所を示して確認する。

## 依頼の範囲

- 頼まれた範囲だけを変更する。気づいた改善や別の不具合は手を付けず、報告に挙げる(バグは台帳への起票候補として報告する)
- 取り消せる細かな判断は妥当な仮定を置いて進める。次は必ず確認する: 許容誤差の変更、ゴールデン出力・評価データの更新、バグを「直す／仕様として固定」のどちらにするかの決定
- 返事がないことを承認とみなさない

## ブランチ

- 基準のブランチは `dev`。作業は `dev` から切ったブランチで行い、`dev` へマージする
- マージは手元で行う(GitHub のプルリクエストは使わない)。マージ済みの作業ブランチは消してよい
- `point-lio-with-grid-map`(fork 元の上流)と `master` にはマージしない
- `.gitignore` や共通ツールの修正などタスク非依存の変更は作業ブランチに混ぜず、単独で `dev` へすぐ反映する
- 承認待ちで止まる準備作業(ゲート下書き・テスト追加など `src/` 非変更のもの)はブランチを長期滞留させず、先に `dev` へ統合して判定待ちを記録する

## ユーザーへの応答

結論から端的に答える。判断に必要な根拠と未確認の事項は省かない。

## プランと作業の完了

Rust への移植はモジュール単位で [agents/plans/template.md](agents/plans/template.md) をもとにプランを作る。小さな修正までプランを要求しない。

範囲の条件・系統・フェーズの状態が変わる作業では、同じコミットで [docs/README.md](docs/README.md) の1〜2節と「最終更新」を直す(5節「日々の更新」)。計画書やプランに全体の進捗を書かない。

変更内容、実行した検証と結果、未検証の範囲を報告する。実行していないテストや走らせていない実データでの確認を、通過扱いにしない。
