# プラン: ROS 非依存の実行ハーネス

状態: 手順0〜6 を実施し、T1〜T14 はすべて通過(2026-10-26、§10)。手順6の差分レビュー(2026-12-28、§11)と T1・T3・T4・T11・T13(+ T10・T12 の未確認分岐)の注入確認(2026-12-28、[harness-injection-validation.md](../../docs/harness-injection-validation.md))も完了。§9 の要確認はすべて解消済み。§11 の推奨・軽微事項が残っている
元資料: [計画書 フェーズ0 項目2](../../docs/rust-reimplementation-verification-plan.md)、[指標と許容誤差の事前登録](../../docs/metrics-preregistration.md)、[評価データ](../../docs/evaluation-data.md)

「確認済み」はコードを読んだ範囲(ビルド・実行はしていない)、「要確認」は未決定または未検証を指す。

## 1. 概要

評価 bag 2本から点群と IMU を時刻順にファイルへ書き出し、C++ と将来の Rust の双方に同じ入力を渡せる実行経路を作る。C++ 側は `ros::init`・購読・`spin`・発行を使わずに、ファイルを読んで最後まで走り、軌跡(と地図)をファイルに出す。

完了条件は2つ。

1. ファイル駆動の実行が、改造前の ROS 実行と、事前登録の規則で決めた幅の中で一致する。
2. 改造後の ROS 経路(`pointlio_mapping`)が、改造前と同じ結果幅に収まる。

これは計画書フェーズ0の項目2であり、フェーズ0の項目4(A の10回実行)の前提になる。

## 2. 背景

- 事前登録は、性能の数値をハーネスができるまで登録対象にしないと決めている。実時間の `rosbag play` は再生速度の影響を受ける。
- 以前、同じ bag の avia で終点と始点の距離が 0.04 m と 0.071 m に変わったことがある。rviz 付きの `mapping_<sensor>.launch` での観測で、`eval/run_cpp.sh` とは条件が違う(原因は未確認)。
- 手順0(2026-10-25、HEAD `29f045e`、`eval/run_cpp.sh`、Docker、実時間の `rosbag play`、16 コア機)では、各 bag の10回の `traj.tum` が SHA256 で一致した(姿勢数 avia 487、ouster 1985。`loop back` は全 run で 0 件)。この条件では、少なくとも10回に限って ROS 経路は決定的だった。10回で一致しても、1回あたり揺れる確率が約 26% 未満(95%)と言えるだけで、まれな競合は排除できない。
- 手順0b(2026-10-25、HEAD `a64d93c`。C++ のソースは `29f045e` と同じ)では、各 bag で再生速度 0.5 倍・2 倍(`PLAY_RATE`)と、全コアに busy loop を16本走らせた条件を各3回、計18回実行し、すべて手順0の `traj.tum` と SHA256 で一致した(`loop back` は全 run で 0 件)。負荷条件の実際の CPU 使用率は測っていない。
- rviz 付きの条件(2026-10-26、HEAD `80161cf`、`RVIZ=1`。C++ のソースは `29f045e` と同じ)では、各 bag 3回、計6回とも手順0の `traj.tum` と SHA256 で一致した(`loop back` は全 run で 0 件)。rviz は `mapping_<sensor>.launch` と同じ引数(`nice`、`loam_livox.rviz`)でコンテナ内に起動し、`/cloud_registered` などを購読していることを確認した。ただしイメージの Mesa がホストの AMD GPU に対応せず、GPU での描画は失敗している(おそらくソフトウェア描画)。avia は `eval/launch/run_avia.launch` と `mapping_avia.launch` の差が `rviz:=false` だけなので、起動設定の差も同時に確かめたことになる。上の 0.04/0.071 m の揺れは、手順0b のどの条件でも再現していない。原因は未確認のまま残る(候補: ホスト直のビルド・実行環境、当時のソースの版、GPU 描画の rviz)。
- 丸めなしの照合(2026-10-26、`eval/hash_run.py`): 上の一致は `traj.tum`(`odom_to_tum.py` が `%.9f` に丸める)の比較なので、1e-9 までの一致しか示していなかった。そこで手順0・0b の44回すべての記録を、丸めずに照合した。`/aft_mapped_to_init` は、時刻・位置・クォータニオン・共分散36個を float64 のまま比べて、44回すべてビット一致した。`/cloud_registered` は、各点の fields(x, y, z, intensity, normal_x/y/z, curvature。いずれも float32)のバイトと、ヘッダの時刻・seq が44回すべて一致した。一方、点群メッセージの生バイトは毎回異なる。`point_step` 48 バイトのうち fields に載らないパディング16バイトが毎回変わるためで、未初期化メモリがそのまま送られているとみられる(バグ台帳の起票候補。値には影響しない)。したがって、この条件の ROS 経路は、出力の値の範囲ではビット単位で決定的である。
- 決定的に見える理由の仮説(未検証。2 倍速と負荷でも揺れなかったため、これだけでは説明しきれない): 実時間再生では1フレームの処理が次のフレームの到着前に終わり、`sync_packages` の時点のキューの状態が毎回同じになる。rviz などの負荷でメインループが遅れると、IMU の溜まり方が変わって揺れる、という説明と上の観測は矛盾しない。
- コードを読んで確認した、非決定性の候補:
  - `main()` は `AsyncSpinner(0)` を起動し、同じループで `ros::spinOnce()` も呼ぶ。購読コールバック(`lidar_buffer`、`time_buffer`、`imu_deque` に書く)と、メインループ(同じキューを読んで `pop_front` する)が別スレッドで動く。
  - 排他制御はない。`mtx_buffer` の lock は [li_initialization.cpp](../../src/li_initialization.cpp) のコールバックでコメントアウトされている。データ競合の疑いであり、バグ台帳の起票候補。ここでは直さない。手順0の条件では結果に表れなかったが、疑いは消えていない。
  - スレッド数: CMake がビルド時に `nproc` から `MP_EN`・`MP_PROC_NUM` を定義する(16 コアの本機では 4)。ただし `src/`・`include/` のどこにもこれらの参照、`#pragma omp`、`omp_set_num_threads` はなく、使われている OpenMP 関数は `omp_get_wtime` だけである(確認済み)。したがって、OpenMP によるコード内の並列化は非決定性の原因ではない。Eigen や PCL が `-fopenmp` のもとで内部的に OpenMP を使うかは未確認。手順0で `OMP_NUM_THREADS=1` と既定値の差を実測して報告する予定だったが、未実施(`eval/run_cpp.sh` はコンテナに `OMP_NUM_THREADS` を渡さない)。事前登録の「`MP_PROC_NUM` を固定」の扱いは、この結果とともに人に報告して決める(§9)。

## 3. 詳細設計

### 3.1 構成(決定: ノード機構のみ除去)

ROS 型は残し、ノード機構だけを外す。

| 層 | 内容 |
| --- | --- |
| 抽出器 | bag → 入力ファイル。Python。ROS 環境(Docker)内で実行 |
| 入力ファイル | 1つの順序付きバイナリ。形式は §3.2 |
| 共有ライブラリ | 既存の前処理・IMU 処理・推定・iVox。購読・発行から切り離す |
| `pointlio_mapping`(既存) | ROS ノード。挙動を変えない |
| `pointlio_offline`(新規) | 入力ファイルと設定 YAML を読み、軌跡を書く |

`pointlio_offline` は `sensor_msgs`・`livox_ros_driver` のメッセージ型と `ros::Time` にはリンクするが、roscore もノードも使わない。メッセージ型の完全除去は今回の範囲に入れない。理由は、前処理(`pcl::fromROSMsg`、`PointCloud2` のフィールド走査)を作り直すことになり、等価性の検証範囲が大きく広がるため。Rust 版は入力ファイルから直接読むので、C++ 側の型は Rust の入力の妨げにならない。

### 3.2 入力ファイル形式(決定: 案 A の独自バイナリ)

| 案 | 長所 | 短所 |
| --- | --- | --- |
| A. 独自の単純バイナリ(採用) | C++・Rust とも依存なしで読める。仕様が小さい | 仕様書と読み書きの実装を自前で持つ |
| B. MCAP | 既存規格、ツールあり | 依存が増える。ROS1 メッセージの解釈が結局要る |
| C. テキスト(CSV 等) | 目で確認しやすい | 点群が巨大(Ouster 1991 フレーム)。浮動小数の往復で値が変わる恐れ |

案 A の内容(メッセージを時刻順に並べた列。各レコードは種別・ヘッダ時刻(sec, nsec)・ペイロード長・ペイロード):

- IMU: 角速度、線加速度、ヘッダ時刻。`orientation` と共分散はコードが読まない(確認済み: [IMU_Processing.cpp](../../src/IMU_Processing.cpp) は `linear_acceleration`・`angular_velocity`・`header.stamp` だけを使う)。ただし保存は全フィールドとし、T2 は全フィールド一致で照合する。
- `PointCloud2`: `height`、`width`、`point_step`、`row_step`、`is_bigendian`、`fields`(名前、offset、型、count)、生の `data`。型ごとの前処理を Rust 側も移せるよう、前処理前の生データを保存する。
- Livox `CustomMsg`: `timebase`、`point_num`、`lidar_id`、各点の `offset_time`、`x`、`y`、`z`、`reflectivity`、`tag`、`line`。前処理が使うのは `offset_time`・`x`・`y`・`z`・`reflectivity`・`tag`・`line` とヘッダ時刻。`timebase`・`point_num`・`lidar_id` の使用は未確認だが、保存はする。
- 並び順の基準は bag の記録時刻(ヘッダ時刻ではない)。種別をまたいだ順序も保存する。ヘッダ時刻は検証対象なので書き換えない。
- 時刻の逆転したメッセージは、入力ファイルから除かずそのまま残す。ROS 経路と同じく、受信処理側で捨てる(§3.4)。

### 3.3 設定

ROS の設定は launch のインライン `<param>` と YAML に分かれる。同じ値を保証するため、ROS 実行中に `rosparam dump /laserMapping` で得たものを、センサごとの正準設定として `eval/config/` に置く。`pointlio_offline` はこれを読む。`readParameters(ros::NodeHandle&)` の `nh.param` 呼び出しを、読み込み元を差し替えられる形にする。YAML の読み込みには yaml-cpp を使う(イメージに libyaml-cpp-dev 0.6.2 が入っていることを確認済み)。

### 3.4 送り込みの方針と、ROS 経路から引き継ぐ挙動(要確認)

ROS 実行では、コールバックとメインループが並行し、メインループは 500 Hz でポーリングする。ファイル駆動では、レコードを1件ずつ決まった順序で積み、積むたびにメインループの本体を1回回す。この方式は ROS 実行の「再生が十分遅く、ループが追いつく」状態に近いが、同一とは限らない。IMU の先読みに依存する分岐(`imu_deque` が空かどうか、`laserMapping.cpp` 739 行付近など)で差が出うる。差の大きさを §5 の試験で測り、事前登録の規則で受け入れ可否を決める。

ROS 経路から変えずに引き継ぐ挙動(確認済み。いずれもコードを読んだ範囲):

- `imu_cbk` は IMU 時刻から `timediff_imu_wrt_lidar` と `time_lag_IMU_wtr_lidar` を引く(今回の設定では 0.0)。この処理は受信処理側に残し、ファイルの時刻は生のまま保つ。
- 時刻が逆転した LiDAR・IMU メッセージは、コールバックが黙って捨てる(LiDAR は `scan_count` を先に増やす)。この判定と `scan_count` の増え方をそのまま保つ。ファイル駆動で捨てた件数を ROS 経路と比べる(T12)。
- `cut_frame_init`・`con_frame` は両 config で無効なので、今回の bag では通らない。分岐は壊さずに残すが、検証はしない(未検証の範囲に記録)。
- `flg_reset` は `true` を代入する箇所がなく、リセット経路は到達しない(死んだコード)。挙動を変えずに残す。
- 終端: 最後の LiDAR フレームは、`last_timestamp_imu >= lidar_end_time` になるまで `sync_packages` が `false` を返し続ける。入力が尽きた時点で処理されていないフレームは、ROS 経路と同じく処理しない。件数は T10 で ROS 経路と比べる。

### 3.5 出力

- 軌跡: ROS 版が `/aft_mapped_to_init` に出す姿勢と同じ時刻・値を、TUM 形式で書く。`publish_odometry` は3箇所(`laserMapping.cpp` 714、907、1007 行)から呼ばれ、`static tf::TransformBroadcaster` による `tf` 送信も含む。書き出し先に差し替える対象は、`tf` 送信も含めて切り離す。
- 地図: 事前登録の Chamfer 距離のため、「最終地図」を次のとおり定義する(決定。§9)。事前登録の文言は改訂済み(`b626613`)。
  - 内容(累積は `scan_pub_en`・`pcd_save_en` と独立に常に行う。ROS 側の呼び出し条件 `scan_pub_en || pcd_save_en` を引き継がない): `publish_frame_world` が呼ばれる各フレームの `feats_down_world`(ダウンサンプル済みのワールド点)を全フレーム累積し、最後に1回だけ書く。iVox の内容は使わない。
  - 初期地図の構築中のフレームは `continue` で `publish_frame_world` に届かないため、含まれない(挙動をそのまま引き継ぐ。ROS 経路の `pcd_save` と同じ範囲)。
  - 既存の `pcd_save` の挙動(判明していること、確認済み):
    - 書き出しは `publish_frame_world` の中にあり、ROS の発行処理と同じ関数にある。ハーネスは書き出しを切り離し、累積だけを `pointlio_offline` 側に置く。
    - `pcd_save_interval = -1` では `scan_wait_num >= -1` が毎回真になり、毎フレーム `ROOT_DIR/PCD/scans_N.pcd` を書いて消す。`config` のコメント(-1 は1ファイル)と異なる。実行では未確認。ハーネスはこの挙動を流用しない。
    - 終了時の `scans.pcd` は、積んだ点が残っている場合しか書かれない(上の挙動では通常は書かれない)。
  - 未確認: `publish_frame_world` を呼ぶ時点の `feats_down_world` が、更新後の姿勢で変換された点か。T14 の前に確認する。
  - 性質: 点は推定姿勢で変換しただけなので、Chamfer は軌跡の差にほぼ従属する(ATE/RPE と情報が重なる)。
- 書き込み先は引数で指定する。`open_file()` が `ROOT_DIR/Log/` に書く(読み取り専用マウントでは黙って失敗する)ため、デバッグ出力の出力先も切り離す。`Log/pos_log.txt`(`fopen` の戻り値を検査していない。`runtime_pos_log` が真だと NULL で落ちうる)も同様に扱い、`pointlio_offline` では `runtime_pos_log` を偽に固定する。

### 3.6 差異・注意

| C++ の対象 | 変更 | 注意 |
| --- | --- | --- |
| `src/laserMapping.cpp`(`main`、`publish_*`) | ループ本体を関数にくくり出し、発行先を差し替え可能にする | 約630行(約 398〜1040 行目)のループが発行・状態と絡む。行の並べ替えをしない |
| `src/li_initialization.cpp`(コールバック) | 受信処理を、型を受けて積む関数に分ける | 時刻の逆転判定、`lidar_type` 分岐を保つ |
| `src/parameters.cpp` | 読み込み元を差し替え可能に | 既定値を変えない |
| `CMakeLists.txt` | `pointlio_offline` を追加 | 既存ターゲットのフラグを変えない |

## 4. テスト影響範囲

- 維持する挙動: `pointlio_mapping` の入出力、トピック名、パラメータ名と既定値。
- 既存のテスト・ゴールデン出力は未整備なので、影響を受けるものはない。
- 改造前の ROS 実行を、基準として先に保存する(§6 の手順0)。改造後の ROS 経路の判定は、この保存結果との比較で行う。

## 5. 新規テストケース

許容誤差は結果を見る前に決める。下の幅は、事前登録の「基準幅 τ」の規則(10回実行どうしの全組の最大値)を、改造前 ROS 実行に適用して得る。数値はここでは置かない。

手順0の実行結果を見る前に、次を固定する(このプランの時点で決めた)。

- 中央値実行: 10回のうち、他の9回との ATE の中央値が最小の1回(事前登録と同じ規則)。
- 指標: ATE(SE(3) 整列、スケールなし)、RPE 並進・回転の区間 10 m と 10 フレーム(evo に秒単位がないための代用。事前登録の「1 s」と異なる点は報告に明記する)。基準幅は指標ごとに、組ごとの値の最大値。
- 命名: この幅は `tau_harness`(ハーネス検証用)と呼び、事前登録の τ と区別する。`tau_harness` の値は、事前登録の τ の代わりに使わない。
- `tau_harness` が、評価精度に比べて大きく、検出力が乏しい場合(目安は ouster の ATE と同程度以上)は、合否の意味を限定して報告する。何を「大きい」とするかは、手順0の結果を見る前に決められないため、そのときに人に確認する。

手順0の結果と、それを受けた扱い(2026-10-25、人の判断。§9 の決定6):

- 各 bag の10回の出力は、丸めなしでもビット一致した(§2。当初は `traj.tum` の SHA256 で確かめたが、これは 1e-9 までの一致であり、後に `eval/hash_run.py` で float64 のまま確認した)。全組の ATE は avia 約 1e-16 m、ouster 約 7e-15 m、RPE は 0〜1e-15 台。入力が同一なので、これは実行間の差ではなく evo の整列計算の丸めである。
- 事前登録の規則5(τ が0に近くても下限を設けず、そのまま使う。ビット一致までは求めない)をそのまま適用する。`tau_harness` は上の実測値(指標ごと、bag ごとの全組の最大値)とする。結果を見た後に下限を置くこと、負荷をかけた条件の揺れで幅を広げることはしない。
- T7・T8・T14 は、`tau_harness` を超えたら不合格とする。不合格の場合は、最初に食い違う姿勢を特定して、原因(送り込み順序の差(§3.4)か、改造・移植の誤りか)を報告する。
- 中央値実行は、全10回が同一のため、どれを選んでも同じ(run01 を使う)。
- 基準の保存先は `~/data/slamrun-runs/baseline-step0/<bag>/run01`〜`run10`(リポジトリ外)。`traj.tum` の SHA256 は avia `4a919f928cf6a677e009501bcaf92b791bb145fe524a4612d2d4d1873ddf2538`、ouster `152864f3a3abc3095cbe448610a0f93ac9572c0d9c60e68bcd4f197c364a32dd`(各10回共通)。基準を使う前に、この値と照合する。手順0b の記録は `~/data/slamrun-runs/step0b/` にある。
- 実測値の一覧(bag・指標ごとの、45組の最大値。evo 1.37.1 の Python API、RMSE。ATE は SE(3) 整列・スケールなし、RPE は整列なし。入力は `~/data/slamrun-runs/baseline-step0` の run01〜run10。45組とも同じ値だった):

  | bag | ATE [m] | RPE 10 m 並進 [m] | RPE 10 m 回転 [deg] | RPE 10 フレーム 並進 [m] | RPE 10 フレーム 回転 [deg] |
  | --- | --- | --- | --- | --- | --- |
  | avia-quick-shack | 1.086e-16 | 3.103e-17 | 0 | 1.242e-17 | 0 |
  | ouster-nc-quad-easy | 6.602e-15 | 6.733e-16 | 0 | 1.051e-16 | 0 |

| 要件 | 前提・入力 | 操作 | 期待結果 | 出典 | 種別 |
| --- | --- | --- | --- | --- | --- |
| T1 抽出の件数 | 2 bag(SHA256 一致) | 抽出し、種別ごとに数える | avia: IMU 9953、LiDAR 491。ouster: IMU 19902、LiDAR 1991 | `rosbag info`(確認済み) | 結合 |
| T2 抽出の完全性 | 同上 | 先頭・末尾・等間隔の各 N 件を、bag の値と全フィールド比較 | 全フィールドがビット一致 | bag 自体 | 結合 |
| T3 抽出の決定性 | 同上 | 2回抽出 | ファイルの SHA256 が一致 | — | 結合 |
| T4 時刻の単調性 | 入力ファイル | 種別ごとのヘッダ時刻を検査 | 単調非減少 | 性質 | 性質 |
| T5 読み込みの往復 | 入力ファイル | C++ リーダで全件を読み、T2 と同じ照合 | 全フィールド一致 | bag 自体 | 単体 |
| T6 前処理の同値 | 同じメッセージ | ROS メッセージ経由と、ファイル経由で `Preprocess::process` を実行 | 全フレームの出力点群(座標・`curvature`)がビット一致 | 改造前の C++ | 結合 |
| T7 ファイル駆動 vs ROS | 各 bag | `pointlio_offline` の軌跡と、改造前 ROS 10回の中央値実行を比較 | ATE と RPE(上の区間)が、いずれも `tau_harness` 以下 | 事前登録の規則を適用 | 結合 |
| T8 ROS 経路の不変 | 各 bag | 改造後の `pointlio_mapping` を10回実行し、改造前の中央値実行と比較 | ATE と RPE が、いずれも `tau_harness` 以下 | 同上 | 結合 |
| T9 ファイル駆動の再現性(計測。合否にしない) | 各 bag | 同一ビルドで10回 | 実行間の ATE の最大値を報告するだけ | — | 計測 |
| T10 健全性 | 各軌跡 | 検査 | NaN/Inf なし。姿勢数が、手順0の ROS 10回の実測の範囲内(範囲が揺れる場合は、広げて合格にせず報告)。隣接姿勢の並進 10 m 以下 | 事前登録の発散定義、手順0の実測 | 性質 |
| T11 設定の同値 | 各センサ | ROS 実行中の `rosparam dump /laserMapping` と、`pointlio_offline` が `readParameters` 後にグローバルへ入れた値を、全キーで比較(ダンプ関数を付ける) | 全キー一致。キー数を検査する | ROS のパラメータサーバ | 結合 |
| T12 積み順と捨て件数 | 各 bag | ファイルのレコード種別列を、bag の先頭 N 件の種別列と照合。ファイル駆動で時刻逆転により捨てた LiDAR・IMU の件数を、ROS 経路と比較 | 種別列が一致。捨てた件数が一致 | bag 自体、ROS 経路の実行ログ | 結合 |
| T13 軌跡出力の書式 | 固定した姿勢列(時刻・位置・クォータニオン、既知の値) | 軌跡の書き出し関数に通し、出力ファイルを検査 | 行数が入力と一致、時刻は `lidar_end_time` の値を 1 ns 以下の差で再現、列の並びが TUM 形式(`t x y z qx qy qz qw`)。ROS 経路との値の比較は T7 が担う(ROS 経路は条件によって揺れうるため、ここでは比べない) | `publish_odometry` の出力(時刻の選択は `publish_odometry_without_downsample` による) | 単体 |
| T14 地図出力 | 各 bag | `pointlio_offline` が書く累積点群と、改造後の ROS 経路が発行する `/cloud_registered`(`scan_publish_en: true` の既定のまま `rosbag record`)の全フレームを累積した点群を比較(点数、ボクセル 0.1 m で間引いた Chamfer 距離)。基準は `pcd_save` を使わない(全 config で `pcd_save_en: false`。有効にすると正準設定とずれ、T11 と矛盾する) | 点数は T10 と同じ扱い(揺れる範囲を報告)。Chamfer は `tau_harness` と同様に、改造前 ROS 10回の幅以下(規則5を適用。幅は手順0の `/cloud_registered` の記録から算出するが、未算出。ただし点の fields の値は10回で一致しているので(§2)、幅は Chamfer の計算の丸め程度になる見込み)。点群の比較は fields の値で行い、生バイトでは比べない(パディングが未初期化で毎回変わる) | 事前登録の Chamfer の定義。`/cloud_registered` は `publish_frame_world` が毎フレーム発行する同じ点 | 結合 |

「修正を戻すと落ちる」ことの確認:
- T2・T5: リーダの1フィールドを壊した版で落ちること。
- T6: 前処理の入力から時刻フィールドを落とした版で落ちること。
- T7: IMU を1件遅れて積む版、またはヘッダ時刻をずらした版で落ちること(落ちなければ `tau_harness` が大きすぎて検出力がない証拠として報告する)。
- T10: 姿勢列に NaN を1つ混ぜた版で落ちること。
- T12: 種別を1件入れ替えた版で落ちること。
- T14: 1フレーム分の点を累積から落とした版で落ちること。

ループ内の照合は、件数も検査する(空の入力で通らないように)。

## 6. 実装順

0a. **記録対象の追加**: 基準の保存の前に、`eval/run_cpp.sh` が `/aft_mapped_to_init` に加えて `/cloud_registered` も `rosbag record` するよう変えて、専用コミットにする(基準保存の後に直すと、地図の基準を取り直すことになる)。
0. **基準の保存**: §5 冒頭の固定事項を先にコミットする。現 HEAD(0a の後)で `eval/run_cpp.sh` を各 bag に10回実行し、結果(TUM、`/cloud_registered` の記録、`meta.txt`、`build.log`、`node.log`)を保存する。`node.log` から `lidar loop back`・`imu loop back` の件数が取れるか(T12 の基準)を、ここで確認する。`tau_harness` をここで確定する。併せて、avia で `OMP_NUM_THREADS=1` と既定値の差を実測する(報告のみ)。これは A のベースライン(フェーズ0項目4)の予行を兼ねるが、事前登録の τ そのものではない(§9)。
0b. **決定性の頑健さの確認**(§9 の決定8): 改造前の HEAD のまま、各 bag で再生速度 0.5 倍・2 倍(`PLAY_RATE`)と、全コアに負荷をかけた条件を、各3回実行する。手順0の基準と `traj.tum` の SHA256 を比べ、一致しない場合は ATE・RPE と最初に食い違う姿勢を記録する。rviz 付きの条件は、ホストの X をコンテナに渡して実施した(`RVIZ=1`)。結果は §2 に書き、`tau_harness` には使わない。
1. **正準設定**: `rosparam dump` を取り、`eval/config/` に置く。
2. **抽出器と形式の仕様書**: T1〜T4 を先に書く。Red は、抽出器と入力ファイルが無い状態でテストを走らせて失敗する(ファイル不在をスキップや成功にしない)ことで確認し、その後に実装する。
3. **C++ リーダ**: T5。
4. **発行・購読の切り離し**: まず発行側(`publish_*` を出力先の差し替えに)、次に購読側。1段ごとに ROS 経路で簡易確認を行う。判定は、姿勢数が手順0の範囲内、かつ最終位置が手順0の10回の最終位置の範囲内(競合により揺れるため、この確認は途中の目安であり、T8 の代わりにしない)。
5. **`pointlio_offline`**: T6、T11、T12、T13、T14、T7、T10、T9。
6. **レビュー**: プランを別セッションでレビュー(実装前。1回目は実施済み、修正後に再レビュー)。差分を別セッションでレビュー(実装後)。

並列作業は想定しない。`laserMapping.cpp` と `li_initialization.cpp` を同時に触る作業は直列にする。

## 7. コミット前テスト実行

実行場所は、いずれもリポジトリ直下から Docker 内。

| 検証 | 実行場所 | コマンド | 前提条件 |
| --- | --- | --- | --- |
| 抽出(T1〜T4、T12 の種別の列) | リポジトリ直下(Docker) | `tests/harness/run_extract_tests.sh` | bag の SHA256 一致、`~/data/slamrun`、入力ファイルが `~/data/slamrun-input` |
| リーダ・前処理・軌跡の書式(T5、T6、T13) | リポジトリ直下(Docker) | `tests/harness/run_cpp_tests.sh` | 同上 |
| ROS 経路(基準の保存、T8) | リポジトリ直下 | `eval/run_cpp.sh <avia-quick-shack\|ouster-nc-quad-easy> <出力ディレクトリ>` を10回 | Docker、bag の SHA256 一致 |
| 軌跡の比較(T7、T8) | 作業用 venv(`~/clone/slamrun/.venv`) | `evo_ape tum <基準> <比較> -a --t_max_diff 0.01`、`evo_rpe tum <基準> <比較> -r trans_part\|angle_deg --delta 10 --delta_unit m`(および `--delta 10 --delta_unit f`) | evo 1.37.1(venv の実際の版。以前の記載 1.38.1 は誤り。`tau_harness` もこの版で算出) |
| ファイル駆動の実行(T7、T9、T10、T12、T14 の入力) | リポジトリ直下(Docker) | `eval/run_offline.sh <ID> <出力ディレクトリ>` を10回 | 入力ファイルの SHA256 一致 |
| 設定の同値(T11) | リポジトリ直下(Docker) | `tests/harness/run_t11.sh <ID> <run_offline の出力>` | 同上 |
| 結合の判定(T7〜T10、T12、T14) | 作業用 venv | `python -I tests/harness/check_runs.py <t7\|t8\|t9\|t10\|t12\|t14> ...`(evo の指標は上の evo_ape・evo_rpe と同じ定義を Python API で計算) | evo 1.37.1、rosbags、scipy |

スレッド数は、`build.log` の `core for MP` の行と手順0の実測を、結果に添えて記録する。実行予定を、実行済みの結果として書かない。完了時に実行結果と未検証の範囲を追記する。

## 8. スコープ外

- Rust 側の入力リーダ(フェーズ3で書く。形式の仕様書は今回渡す)。
- 見つかったデータ競合(§2)の修正。バグ台帳への起票候補として報告する。
- スレッド数の制御(CMake の変更や `OMP_NUM_THREADS` の扱い)。`MP_PROC_NUM` がコードで使われていないため、変更の必要性自体が手順0の実測次第である。事前登録の扱いとともに §9 で人に確認する。
- 性能計測(フレーム単位の時間、メモリ)。出力の差し替え点は計測を足せる形にするが、計測自体は入れない。
- メッセージ型の除去、ROS ノードの構造改善、最適化。
- 事前登録の改訂。人の承認が要る。(a) RPE 1 s を evo で出せない件。(b) の「最終地図」の定義の明記は、承認を得て反映済み(`b626613`)。

## 9. 決定事項と要確認

決定(2026-10-24、人の判断):

1. 入力ファイルの形式は独自バイナリ(案 A)。
2. ROS 型を残す範囲は、ノード機構のみ除去。
3. T7・T8 の許容幅に、改造前 ROS 10回の幅(tau_harness)を、ハーネス検証用の別枠として使う。事前登録の τ(A の10回実行から導く)とは別物として扱い、混ぜない。ハーネス完成後の A の経路をファイル駆動にするかは、τ を導く時点で改めて決める。
4. 設定の読み込みに yaml-cpp を使う。
5. 「最終地図」は、各フレームのダウンサンプル済みワールド点の全フレーム累積(iVox の内容ではない)。事前登録の文言は改訂済み(`b626613`)。

決定(2026-10-25、人の判断):

6. 手順0で ROS 経路が10回ビット一致したため(§2)、`tau_harness` は事前登録の規則5をそのまま適用し、0 近傍の実測値を下限なしで使う(§5)。事後に下限を置くことと、負荷をかけた条件の揺れを幅に使うことはしない。
7. 競合による揺れを避ける決定的な基準の追加は、不要とする(手順0の ROS 経路がすでに決定的なため)。
8. 実装の前に、ROS 経路の決定性が条件に頑健かを確かめる(手順0b)。T8 が改造と無関係な環境要因で落ちないかを見るため。結果は §2 に記録し、`tau_harness` には使わない。

要確認(人の判断が必要):

- 事前登録の「スレッド数(`MP_PROC_NUM`)を固定して記録する」「A は既定値と1スレッド」の扱い。`MP_PROC_NUM` はコードで使われていない。手順0の `OMP_NUM_THREADS` の実測を添えて報告し、改訂するか(承認と専用コミット)を決める。→ 2026-10-26 の事前登録 2 回目改訂で解消済み([metrics-preregistration.md](../../docs/metrics-preregistration.md))
- 事前登録の τ の扱い(このプランの範囲外。A のベースラインを取る前までに判断)。A も決定的なら τ は 0 近傍になり、規則5のもとでは B→C(浮動小数の演算順が違う)はほぼ確実に不通過になる。規則5のまま進めるか、改訂するか。改訂する場合は、手順0で τ の見込みが実質的に見えていることを明記する。2026-10-26 の代理実験([fp-order-sensitivity.md](../../docs/history/fp-order-sensitivity.md))で、A を `-march=native` でビルドしただけで ATE が τ の 1e13 倍以上になった。規則5のままでは B→C はほぼ確実に不通過になる。→ 2026-10-26 の事前登録 2 回目改訂で解消済み([metrics-preregistration.md](../../docs/metrics-preregistration.md))

要確認(実装中に確定):

- 送り込みの方針(§3.4)。T7 が `tau_harness` を超えた場合の対処(方針の見直しか、差の原因調査か)は、そのとき報告して決める。→ §10 の T7 通過(ビット一致)で確定済み
- Eigen・PCL が内部で OpenMP を使うか(§2)。→ 結果には影響しない: `OMP_NUM_THREADS=1` でも両 bag の出力が基準とビット一致した(§10)。使うかどうか自体は確認していない。

## 10. 実施結果(2026-10-26)

### 手順0の残り

- `OMP_NUM_THREADS=1`(`run_cpp.sh` から渡せるようにした、`26b8f1e`): 両 bag で1回ずつ実行し、姿勢・点群とも手順0の基準とビット一致した。
- T14 の Chamfer 幅: 0。手順0の10回は点の fields の値が一致しているので、45組すべて 0(run01 と run02・run10 で計算)。`eval/chamfer.py` が差を検出できることは、`-march=native` 版との比較(avia 0.050 m、ouster 0.020 m)で確認した。

### 実装(コミット)

| 手順 | コミット | 内容 |
| --- | --- | --- |
| 1・2 | `add3cf1` | 正準設定(`eval/config/canonical/`、`eval/dump_params.sh`)、抽出器(`eval/extract_input.py`)、形式の仕様書([harness-input-format.md](../../docs/harness-input-format.md))、T1〜T4 |
| 4 | `501c9e9` | `main()` を `mapping_init`・`process_measures`・`mapping_finish` に分け、発行を `MappingOutput` 経由にした。ROS ノードの `main` は `laserMapping_node.cpp`。`readParameters` は `ParamSource` から読む |
| 3・5 | `3dc49bc` | リーダ、YAML の読み出し元、出力、`pointlio_offline`、T5・T6・T13 |
| 5 | `69441d5` | T7〜T12・T14 の判定(`tests/harness/check_runs.py`、`run_t11.sh`) |

設計上の判断(プランに書いていなかった細部):

- 入力ファイルのペイロードは、bag に記録された ROS1 のシリアライズのバイト列そのまま(§3.2 の案 A の容れ物の中身として)。値の変換がないので、bag とビット単位で同じになる。Rust 側はこの形式を読む(仕様書に各型の並びを記載)。
- 受信処理(`li_initialization.cpp` のコールバック)は変更していない。ファイルから復元した型付きのメッセージを、そのままコールバックに渡す。
- `readParameters` の本体は変えず、引数を `ParamSource` にした。ROS 側の読み出しは `NodeHandle::getParam`(`NodeHandle::param` と同じ結果)、YAML 側は PyYAML の型判定と roscpp の型変換を写した。
- `pointlio_offline` は、`runtime_pos_log_enable` が真、`scan_publish_en` が偽、`con_frame`・`cut_frame` が真のときは、実行せずに失敗する。§3.5 は「`runtime_pos_log` を偽に固定」「累積は `scan_pub_en` と独立に常に行う」としていたが、黙って挙動を変えるより、正準設定(両 bag とも条件を満たす)で止めるほうを選んだ。ROS 経路の呼び出し条件は変えていない。
- 軌跡の TUM の時刻は、`header.stamp` を `秒.ナノ秒` でそのまま書く(`odom_to_tum.py` は `to_sec()` を `%.9f` で書くため、1.6e9 秒台では末尾の桁が異なる。位置・姿勢の桁は同じ)。丸めのない比較は `odom.bin` で行う。
- `check_runs.py` の `tau_harness` は、§5 の表(4桁に丸めた値)ではなく丸めない実測値を使う。丸めた値では、同一の軌跡でも RPE 10 m 並進が「超えた」と判定された。許容幅の定義は変えていない。

### テストの結果

| 要件 | 結果 |
| --- | --- |
| T1 | avia: IMU 9953・LiDAR 491、ouster: IMU 19902・LiDAR 1991。通過 |
| T2・T12(種別の列) | 全レコードのペイロード・記録時刻・種別が bag と一致。各 bag 200件超を復元した値でも照合。通過 |
| T3 | 2回の抽出で SHA256 一致。通過 |
| T4 | 種別ごとのヘッダ時刻は単調非減少。通過 |
| T5 | 全レコード(avia 10444、ouster 21893)を C++ で復元し、rosbag の C++ API で読んだ bag のメッセージと `operator==` で一致。通過 |
| T6 | 全 LiDAR フレーム(avia 491 フレーム・約905万点、ouster 1991 フレーム・約3695万点)で、bag 経由とファイル経由の `Preprocess::process` の出力がビット一致。通過 |
| T7 | `pointlio_offline` の10回すべてで、姿勢(`odom.bin`)が改造前 ROS の中央値実行とビット一致。ATE・RPE は `tau_harness` 以下。通過 |
| T8 | 改造後の `pointlio_mapping` の10回すべてで、姿勢・点群が改造前とビット一致。通過。avia の7回目は `rosbag record` が何も記録せず(ノードは処理していた。記録の失敗として扱い、判定から外した)、同じ条件でやり直した1回(`run07-retry`)を10回目に数えた。原因は未確認(同時に別の検証を走らせていた) |
| T9 | ファイル駆動の10回は、両 bag とも姿勢のハッシュが1種類。実行間の ATE の最大値は avia 1.086e-16 m、ouster 6.602e-15 m(evo の整列の丸め) |
| T10 | NaN/Inf なし、姿勢数は avia 487・ouster 1985(手順0と同じ)、隣接姿勢の並進の最大は 10 m 以下。通過 |
| T11 | ROS ノードと `pointlio_offline` の読み込み後の値が、全56キーで一致。通過 |
| T12(捨て件数) | 時刻逆転で捨てた件数は、両経路とも LiDAR 0・IMU 0。通過 |
| T13 | 書式・桁・時刻(`lidar_end_time` との差 1 ns 以下)。通過 |
| T14 | フレームごとの時刻と点数が一致し、点の fields のバイトのハッシュも一致。Chamfer 0。通過 |

「壊すと落ちる」ことの確認(いずれも落ちた):

- T2: ペイロードの1バイトを反転した入力。T12: 1件の種別を入れ替えた入力。
- T5: リーダが記録時刻のナノ秒に秒を読む版(確認後に戻した)。
- T6: ファイル経由の入力で点の時刻を 0 にした版(Livox は `offset_time`、Ouster は `t` の値)。Ouster では、フィールド名を変えるだけでは落ちなかった。PCL 1.10 の `createMapping` は、配置が構造体と同じなら隣り合うフィールドを1回の `memcpy` にまとめ、名前の対応しないフィールドのバイトも写すため。
- T7: 1件の IMU のヘッダ時刻を 1 ms ずらした入力(最初に食い違う姿勢は 243番目、ATE 7.9e-6 m)。一方、IMU を1件、直後の LiDAR の後ろへ遅らせた入力では、出力はビット一致のままだった。`sync_packages` が `lidar_end_time` を越える IMU の到着を待つため、到着順のこの程度の違いは結果に影響しない(ROS 経路が条件によらず決定的だったことの説明とも合う)。
- T10: 姿勢列に NaN を1つ混ぜた版。T14: 累積点群から1フレーム分の点を落とした版。

### 未検証の範囲

- `cut_frame`・`con_frame`・`use_imu_as_input`・`imu_en: false`・`publish_odometry_without_downsample` の経路(両 config で通らない)。`pointlio_offline` は前2つを拒否する。
- `flg_reset` の経路(到達しない)。
- `publish_frame_world` を呼ぶ時点の `feats_down_world` が更新後の姿勢か(§3.5)。T14 は両経路の同じ出力を比べるだけなので、この点は確かめていない。
- 性能(フレーム単位の時間・メモリ)。計測は入れていない。
- 別の機械・コンパイラでの再現。

### 起票候補(バグ台帳)

- `/cloud_registered` の点のパディングに、未初期化メモリが入って送られる(§2)。→ BL-001 として起票済み
- `mtx_buffer` のデータ競合(§2)。今回の条件では結果に表れていない。→ BL-002 として起票済み
- PCL の `fromROSMsg` は、フィールド名が合わなくても配置が同じならバイトを写す。仕様として知っておくべき挙動で、バグとは限らない。→ BL-003 として起票済み

## 11. 差分レビュー(手順6、2026-12-28)

文脈を持たない独立サブエージェント(`research` 役割)が、`26b8f1e..69441d5`(特に `add3cf1`・`501c9e9`・`3dc49bc`・`69441d5`)および `4b86a46..3dc49bc` の `src/`・`include/`・`CMakeLists.txt` を基準文書と照合レビューした(`agents/records/`・コミット本文・作業経緯は渡していない)。

結論: `4b86a46..3dc49bc`(`A-v1`)の C++ 本体変更に、数値演算や出力を壊す重大な改造は見つからなかった(初期化フレームの `continue;` → `return;` による軽微な制御フロー差のみ)。`69441d5` に対する必須指摘 1 件と推奨 1 件は後続の `01673bd` で修正済み。

| 区分 | # | 指摘(`69441d5` / `3dc49bc` 時点) | 扱い・現状(`8b49a38` 時点) |
| --- | --- | --- | --- |
| 必須 | 1 | `check_runs.py` の T7・T8 が件数・時刻一致・丸めなし一致を合否に使っていない | `01673bd` で修正済み(姿勢数と各姿勢の時刻の一致を `fail(...)` に追加)。空入力の明示検査は未対応 |
| 推奨 | 2 | `eval/run_offline.sh` が `OMP_NUM_THREADS` と詳細な `meta.txt` を記録していない | `01673bd` で修正済み(`OMP_NUM_THREADS`・CPU・コンパイラ版・`git_diff.patch`・`git_status.txt` を追加)。設定 YAML の SHA256 は未追加 |
| 推奨 | 3 | `check_runs.py` の T14(空入力、`ho == hr` 未判定、`cloud.bin` サイズ整合)・T12(空ログで `(0,0)==(0,0)`)・T10(共分散有限性)の抜け穴 | 未修正(ハーネス強化候補として記録。T10 の共分散は BL-004 のためトレース側で検査) |
| 推奨 | 4 | `src/offline_main.cpp` が `cut_frame_init || con_frame` を検査し、`common/cut_frame` を拒否しない(メッセージは `cut_frame`) | 未修正(上流も `cut_frame_init` のみ参照するため実行挙動は同一。`cut_frame` 未使用は仕様確認・起票候補) |
| 推奨 | 5 | `run_cpp_tests.sh` の SHA256 未照合、`run_extract_tests.sh` が `$input` を書き込み可でマウント | 未修正(今回の注入スクリプトは `:ro` + SHA256 照合で実施。既存スクリプトの改善候補) |
| 推奨 | 6 | `run_t11.sh` の期待キー数算出が `src/parameters.cpp` の `DUMP(` 数に自己依存 | 未修正(改善候補。`t11_missing_key` 注入で 55 vs 56 の検出は確認済み) |
| 軽微 | 7 | `src/laserMapping.cpp` の初期化フレームで `continue;` → `return;` になり `ros::ok(); loop_rate.sleep();` を毎回実行 | 許容(開発用2本で T8 ビット一致。厳密一致が要る場合のみ対応) |
| 軽微 | 8 | `src/yaml_params.cpp` の `.inf`/`.nan`・`!!str`・`strtoll` 範囲検査・負の小数の丸め | 潜在(正準設定2本には該当値なし) |
| 軽微 | 9 | `src/harness_input.cpp` の `rec.payload.resize(...)` が残ファイルサイズ未検査 | 潜在(ファズ入力導入前に対応検討) |
| 軽微 | 10 | `src/offline_output.cpp` / `check_runs.py` の `PointCloud2` 境界・offset 重複・型検査 | 潜在(現在の `PointXYZINormal` 出力では問題なし) |
| 軽微 | 11 | `test_extract.py` の予約3バイト(`3x`)・全レコード `payload[4:12]` 照合漏れ | 改善候補 |
| 軽微 | 12 | `harness_tests.cpp` T13 が `odom.bin` の中身と `cloud_registered` 出力を未検査 | 改善候補 |
| 軽微 | 13 | `check_runs.py` `t9` で引数不足時に `fail()` 後 `return` せず `ValueError` | 改善候補 |
| 軽微 | 14 | `run_t11.sh` / `dump_params.sh` の `until` タイムアウト欠如と `mktemp -d` 後始末漏れ | 改善候補 |

レビューの未確認事項: ビルド・実行(レビュー制約)、`roscpp` の `getParam` 丸め実装、`eval/run_cpp.sh`・`eval/hash_run.py`・`eval/odom_to_tum.py`、`eval/config/canonical/*.yaml` と実 `rosparam dump` の再一致、`eval/chamfer.py` 本体(空点群時)。

## 完了時に記録するもの

- `unsafe` の箇所数と行数(今回は C++ のみなので該当なし)
- 許容誤差内に収まったか。収まらなかった場合は差分の大きさと推定原因
- 未検証の範囲
