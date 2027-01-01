# Point-LIO の C++ 実装と Rust 移植の比較

Point-LIO は、LiDAR の点群と IMU の加速度・角速度から、センサの位置と姿勢を推定し、周囲の地図を作ります。このリポジトリでは、地図に iVox を使う C++ 版を Rust に移植し、同じ観測データで軌跡の精度、処理時間、メモリ使用量、安全性を検証しています。

| 目的 | 読むところ |
| --- | --- |
| データを用意せずに動作を確かめる | [環境の準備とテスト](#環境の準備とテスト) |
| 記録済みのセンサデータから軌跡を得る | [C++ で ROS bag を再生する](#ros-bag-を再生する) |
| 同じ入力を C++ と Rust に渡す | [ファイルから実行する](#ファイルから実行する) |
| 移植や最適化の効果と限界を知る | [検証結果のサマリー](#rust-移植で変わったこと) |
| 実装や検証の根拠をたどる | [文書一覧と進捗](docs/README.md) |

## Rust 移植で変わったこと

修正済みの C++ 版（B）と移植直後の Rust 版（C）を比較すると、**外部データ9本すべてで出力軌跡がバイト単位で一致し、最大常駐メモリ（RSS）は81.1〜92.6%減りました。** 地図の点群間の距離（対称 Chamfer 距離）も全9本で 0 m でした。

一方、1フレームの処理時間の中央値（p50）は、入力によって増減しました。

| 入力 | 最大 RSS | フレーム処理時間（p50） |
| --- | ---: | ---: |
| Flatwall（8本） | 90.5〜92.6%減 | 5.8〜25.3%増 |
| maths-hard（1本） | 81.1%減 | 17.3%減 |

各入力で両版を10組ずつ測定しました。[移植の比較結果](docs/phase4-external.md)には、数値ライブラリやメモリ配置、実行時の依存関係の違いも含まれます。

**移植後の最適化（C → D）** では、診断用の走査と近傍探索を見直し、外部9本で入出力を含む全体の処理時間を移植直後から **20.53〜47.88%短縮**しました。開発用を含む全11本で、軌跡・オドメトリ・点群・フレーム表はバイト単位で一致しました。

[最適化の測定結果](docs/phase5-comparison.md)と[精度・安全性・検証の限界を含む総括](docs/verification-summary.md)に詳細があります。

## 環境の準備とテスト

Linux（x86-64）、Git、Bash、Docker を使います。ROS 1 Noetic とビルドツールはコンテナ内で動きます。初回のイメージ作成と C++ の全体ビルドにはネットワーク接続が必要です。

```bash
git clone --branch dev https://github.com/nphsgw/Point-LIO.git
cd Point-LIO
```

以下はリポジトリ直下で実行します。手元の Docker イメージに応じて準備を選びます。

- **初めて C++ 環境を作る場合**は次のコマンドでビルドします。[パッケージ一覧](docker/packages.lock)との照合に成功すると `ok:` が表示されます。差分が出た場合はそこで止めてください。

  ```bash
  docker build -t point-lio-noetic -f docker/Dockerfile docker &&
    docker/check_packages.sh
  ```

- **固定イメージがある場合**は作り直さず、次のコマンドで `:latest` と `:pinned` の ID が一致することを確認してください。

  ```bash
  docker image inspect --format '{{.Id}}' point-lio-noetic:latest point-lio-noetic:pinned
  ```

### データ不要のテスト

C++ の回転計算や状態推定のテストを実行します。スクリプトがビルドも行います。

```bash
tests/math/run_math_tests.sh
```

Rust のテストには `point-lio-rust` を使います。初回の作成には、[作成スクリプト](docker/build_rust_image.sh)が指定する ID の `point-lio-noetic:pinned` が必要です。新しくビルドした C++ イメージにタグを付けても ID は変わりません。固定イメージがない場合も、C++ のテストと実行は試せます。

```bash
# 固定の C++ イメージがあり、Rust イメージがない場合に一度だけ実行
docker/build_rust_image.sh
```

```bash
rust/run.sh test --release --locked --offline
```

## ROS bag を再生する

C++ 版で約50秒の Livox Avia の記録を再生します。bag はリポジトリに含まれません。[評価データの出所](docs/evaluation-data.md#出所)から取得し、次の場所に置いてください。

```text
~/data/slamrun/avia/2020-09-16-quick-shack.bag
```

次のコマンドで入力の SHA256 を照合し、ビルド、ROS の起動、bag の再生、軌跡の保存まで行います。結果は毎回、新しいディレクトリに保存します。

```bash
mkdir -p "$HOME/data/slamrun-runs" &&
  run=$(mktemp -d "$HOME/data/slamrun-runs/avia.XXXXXX") &&
  eval/run_cpp.sh avia-quick-shack "$run"
```

成功すると `done:` に続いて軌跡ファイルのパスが表示されます。`traj.tum` の各行は時刻、位置、姿勢の順（`秒 x y z qx qy qz qw`）です。登録した点群は `cloud.bag`、実行条件は `meta.txt` に残ります。実時間で再生するため、性能の計測には[評価手順](docs/phase4.md)を使います。

Ouster OS0-128 では[データ一覧](docs/evaluation-data.md)に従って bag を配置し、実行時の ID を `ouster-nc-quad-easy` に替えます。[評価用の起動ファイル](eval/launch/run_ouster_nc.launch)が走査線数を128に設定します。

## ファイルから実行する

ROS を起動せずに処理するには、bag から LiDAR と IMU の記録を抽出した **PLIN** ファイルを使います。[Avia の変換手順](docs/evaluation-data.md#avia-の-bag-を-plin-に変換する)に従い、`~/data/slamrun-input/avia-quick-shack.plin` を用意します。

以下は個別に実行できます。入力の SHA256 が一致しない場合は中止してください。

```bash
# C++
mkdir -p "$HOME/data/slamrun-runs" &&
  run=$(mktemp -d "$HOME/data/slamrun-runs/cpp.XXXXXX") &&
  OMP_NUM_THREADS=1 eval/run_offline.sh avia-quick-shack "$run"
```

```bash
# Rust（off は内部トレースの記録を無効化）
mkdir -p "$HOME/data/slamrun-runs" &&
  run=$(mktemp -d "$HOME/data/slamrun-runs/rust.XXXXXX") &&
  rust/run_event_loop.sh avia-quick-shack "$run/output" off
```

C++ 版の出力先は `$run`、Rust 版は `$run/output` です。Rust 版は出力先を新規作成するため、存在しないディレクトリを指定します。[実行スクリプト](rust/run_event_loop.sh)は Rust イメージの ID と設定ファイルも照合します。どちらの実装も `traj.tum`、`odom.bin`、`cloud.bin`、`cloud_frames.txt` を出力します。[出力形式](src/offline_output.h)で各項目を確認できます。

## 比較の読み方

上の実行例はチェックアウト中のコードを使います。移植直後の Rust 版はタグ `C-v1`、単一スレッドで改良した版はコミット `bd90fd9` です。検証結果を再現する場合は、[総括の再現手順](docs/verification-summary.md#再現するには)にある版と条件を使います。

| 比較 | 調べる変更 |
| --- | --- |
| A → B | 基準の C++ 版に[台帳](docs/bug-ledger.md)で承認したバグ修正を適用 |
| B → C | 修正後のアルゴリズムと演算順を保って Rust に移植。数値ライブラリやメモリ配置、探索順による差も含む |
| C → D | Rust 版の内部記録や近傍探索などを単一スレッドで最適化 |

## リポジトリの構成

| 場所 | 内容 |
| --- | --- |
| [src/](src/)・[include/](include/) | C++ 本体。入口は [ROS ノード](src/laserMapping_node.cpp)と[ファイル駆動版](src/offline_main.cpp) |
| [rust/](rust/) | 数学、前処理、iVox、推定器、[イベントループ](rust/pointlio-event-loop/)の各クレート |
| [config/](config/)・[launch/](launch/)・[rviz_cfg/](rviz_cfg/) | センサ別の ROS 設定、起動、可視化 |
| [docker/](docker/)・[eval/](eval/) | ビルド環境、[比較用の設定](eval/config/canonical/)、データ変換、実行、集計 |
| [tests/](tests/)・[golden/](golden/) | テストと照合用の基準出力 |
| [docs/](docs/README.md)・[agents/](agents/README.md) | 検証計画・仕様・結果と、開発手順・[コマンド一覧](agents/commands.md) |

## 出典とライセンス

上流の Point-LIO は Dongjiao He と Wei Xu が開発しました。[原論文](https://doi.org/10.1002/aisy.202200459)、[上流リポジトリ](https://github.com/hku-mars/Point-LIO)、[上流の英語版 README](docs/upstream/README.md)、[ライセンス](LICENSE)も参照してください。
