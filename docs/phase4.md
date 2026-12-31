# フェーズ4の評価準備

## 比較対象と報告方法

2026-12-31 承認。基準は A-v1 (`3dc49bc`)、B-v1 (`9d4fa41`)、C-v1 (`4d6d13b`)。同一機体・同一固定イメージで PLIN 全区間を記録順に処理する。各入力・各構成で10回ずつ実行し、A→B は修正の効果、B→C は数値ライブラリ等を含む移植の効果として報告する。A→C は比較しない。

[最終評価用](evaluation-data.md#最終評価用)の9本は報告専用の外部検証とする。[事前登録](metrics-preregistration.md)の精度・安定性・性能の定義と計算法を使う。開発用の J1〜J6 の合否や第7回改訂の例外は適用しない。各回の差・発散・欠測理由を残し、最小・最大・標準偏差を示す。異常終了も母数に含める。A では内部トレースによる L2 や状態・共分散の非有限値は観測不能と明記する。B・C の内部検査は性能計測とは別に行う。

正解との座標系・外部変換・時刻対応は下記のデータ別の根拠を使う。flatwall の同期には第10回改訂で承認した実測確認を用いる。時刻の重なりだけでは対応とみなさない。地図の対称 Chamfer 距離と性能の比・分布を比較ごとに示す。ツールの版と実行条件も保存する。

## 入力の確認

[元ファイルの SHA256](evaluation-data.md) 17件（最終評価用13件と開発用4件）を照合した。最終評価用は `~/data/slamrun-input/phase4-4d6d13b/` に新規生成した。[PLIN 一覧](../eval/phase4.sha256)は開発用2本を含む。リポジトリ直下で以下を実行し、不一致なら停止する。

```sh
(cd ~/data/slamrun-input && sha256sum -c "$OLDPWD/eval/phase4.sha256")
```

[抽出コマンド](../agents/commands.md)と[連結仕様](harness-input-format.md)を使う。flatwall は各 bag から avia-quick-shack 設定で /livox/lidar と /livox/imu を採る。maths-hard は ouster-nc-quad-easy 設定で /os_cloud_node/points と /os_cloud_node/imu を採り、2本目を `--append-bag` で指定する。正準設定名はトピック選択用であり、推定器パラメータの適合は別途確認する。

| PLIN | LiDAR | IMU | 正解行数 |
| --- | ---: | ---: | ---: |
| glim-flatwall-01 | 186 | 3755 | 729 |
| glim-flatwall-02 | 137 | 2775 | 466 |
| glim-flatwall-03 | 145 | 2935 | 568 |
| glim-flatwall-04 | 132 | 2674 | 493 |
| glim-flatwall-05 | 141 | 2861 | 552 |
| glim-flatwall-06 | 89 | 1801 | 347 |
| glim-flatwall-07 | 90 | 1820 | 352 |
| glim-flatwall-08 | 122 | 2469 | 477 |
| ncd-maths-hard | 2440 | 24398 | 2438 |

抽出コマンドの設定名には上記の開発用設定名を、出力 ID には表の PLIN 列を使う。新規出力先に9本を揃え、リポジトリ直下から次のように照合する（`stage` は新規出力先の絶対パス）。9件すべての一致を確認してから専用の配置先 `~/data/slamrun-input/phase4-4d6d13b` にディレクトリ単位で配置する。配置先が存在する場合は停止し、再生成分で置換しない。

```sh
sed -n 's|  phase4-4d6d13b/|  |p' eval/phase4.sha256 | (cd "$stage" && sha256sum -c -)
```

全48,970件の記録・ヘッダ時刻とペイロードを元の bag と照合した。正解は flatwall の8列、maths-hard の8列と秒・ナノ秒を分けた9列を検査した。全行有限で時刻は厳密に増加した。maths-hard の両形式は位置・姿勢の数値が一致し、秒換算後の最大時刻差は約 0.48 µs。

開発用と外部検証には共通の[性能測定設計 §3](../agents/plans/phase4-variable-clock.md#3-測定設計案)を適用する。外部検証に開発用の合否は適用しない。

## flatwall の精度評価

[配布者の説明](https://staff.aist.go.jp/k.koide/projects/glimsupp/flatwall.html)によると AprilTag 観測から得た正解は LiDAR 姿勢。[Avia の正準設定](../eval/config/canonical/avia-quick-shack.yaml)に従い、未変換の traj.tum の各 IMU 姿勢に LiDAR → IMU（単位回転、並進 [0.04165, 0.02326, -0.0284] m）を右から掛ける。姿勢ごとに並進を回転して加算し、スキャン終端の出力時刻は保つ。

正解の隣接姿勢から求めた概算角速度と中間時刻付近のジャイロを比較した。全8本で補正なしの差の RMS は約 0.012〜0.025 rad/s。±50 ms、±100 ms の比較ではいずれも 0.11 rad/s 以上だった。カメラの同期方式と微小な時刻差は未確認であり、結果にこの制約を明記する。

[第10回改訂](metrics-preregistration.md#対象データ)に従い [専用集計](../eval/flatwall_metrics.py)を使う。ATE は evo の時刻対応を使い、欠測中の正解を生成しない。1 s RPE は共通範囲内の候補のうち欠測にかかる組を除く。正解の間隔が 100 ms を超えるのは 02 の395行目直後（約714 ms）と435行目直後（約1,116 ms）、04 の399行目直後（約641 ms）。有効組がないときは理由を添えて誤差を null とする。各正解の累積距離は約2.23〜4.77 m なので 10 m RPE は計算しない。

動作確認では正解8本を IMU 姿勢に逆変換した合成入力を使用した。正解と同じ標本時刻の場合、02 は80組、04 は40組、ほかは0組を除外した。実際の除外件数は推定時刻ごとに集計する。

## maths-hard の較正設定

[第9回改訂](metrics-preregistration.md#対象データ)に従い [専用ビルド](../eval/build_phase4.sh)に第3引数 ncd-maths-hard を付ける。出典は ~/data/slamrun/newer_college/os_imu_lidar_transforms.yaml（SHA256 f84daf669b266603e620e0240a2d60478d9301fe7746e719c48667b3e22e50e9、全コレクション共通）。点群は os_sensor、内蔵 IMU は os_imu。両者の並進を推定中の初期地図と観測更新に反映する。

出力先ごとに `sha256sum -c build.sha256` を実行し、3構成の config/ncd-maths-hard.yaml が同一であることを確かめる。A・B の起動にはこの YAML を渡す。C はビルド時に同じ値を埋め込み、起動時のセンサー選択は ouster-nc-quad-easy を使う。calibration.patch の YAML 差分は開発用設定から専用設定への変更を表し、C だけ mapping.rs の定数差分も含む。通常版と計測版の差分は instrumentation.patch に分ける。開発用ランチャーでは使用しない。

[公式の正解定義](https://ori-drs.github.io/newer-college-dataset/ground-truth/)は Multi-Cam で Base を使う。上記較正の os_sensor_to_base と os_imu_to_os_sensor の合成から、評価時は IMU 姿勢の右に Base → IMU の変換（単位回転、並進 [0.013, -0.012, -0.106] m）を掛ける。これは推定中の較正とは別の操作。gt_state_hard.csv の全2,438時刻は LiDAR ヘッダの3件目以降と ns 単位で一致した。推定はスキャン終端の出力時刻を保持し、行番号で対応させない。

専用 YAML の SHA256 は全構成で 2b902e25780ebefc0cf97a60b2457d6f06d241cddae11530c26eeaa46a0c102b。calibration.patch は A・B が b006b49863483ca6b46addc9fd43a099d77409643191c59e97103164af8c0134、C が 3b2f61b0062db0b98eda28976ffb53b2cd973eb674cc5a0664c9b5768bede987。

## maths-hard の精度評価

[専用集計](../eval/maths_metrics.py)は上記の Base 変換を各推定姿勢に適用する。[実行手順](../agents/commands.md)の第1引数には秒と ns が別列の正解を渡す。1 s RPE は整数 ns の時刻で既存の補間処理を使う。flatwall の欠測規則は適用しない。10 m RPE と ATE は evo 1.37.1 の既定の時刻対応（最大差 0.01 s、補正なし）を共有する。開発用の [metrics_of](../tests/harness/check_runs.py) と同様に推定軌跡から連続する距離区間を選び、並進 m・回転 deg の RMSE を計算する。ATE のみ SE(3) 整列する。JSON に指標別の組数を残し、対応不足・整列不能の場合は該当値を null として理由を付ける。

配布正解の全2,438姿勢を SciPy の回転で IMU 姿勢に逆変換し、TUM 経由で再集計した。ATE 2,438組、1 s 2,428組、10 m 31組。並進 RMSE はすべて 1.1×10⁻¹⁴ m 未満、回転 RMSE は 8×10⁻¹⁵ deg 未満。これは座標変換と集計の往復確認で、実機入力での推定精度を表さない。

## 最終評価の実行経路と容量

2026-12-31 に [開発用ランチャー](../eval/phase4_clock.py)を確認した。対象 ID、PLIN の配置と SHA256 の照合、ビルドのファイル一覧・メタデータが開発用に限定されている。最終評価では9本の ID とセンサー指定を分け、maths-hard は専用設定・較正差分を照合する。C の起動には既存のセンサー指定を渡す。異常終了時に残りの試行をどう継続し母数に記録するかも確認する。現行の開発用実行は失敗で停止する。

保存先 ~/data/slamrun-runs の空きは確認時約57.5 GiB。開発用の正式出力（通常1回と計測10回を3構成）と B の全トレース（b-v1-l3-20261231/T）を、Avia は1,042/487、Ouster は2,440/1,985の LiDAR 件数比で換算した。9本の出力は約16.4 GiB。B・C が各入力で1回ずつ同程度の全トレースを残す想定なら trace.bin だけで約25.6 GiB を追加する。内部検査用の点群等、ビルド、集計中の一時ファイルは別。点数や処理の進み方で変わるため、実行前に空きを再確認し、最初の出力で残量を再見積もりする。

## 開発用の計測手順

1. [主要コマンド](../agents/commands.md)に従い外部に空の親ディレクトリを用意し、各タグの通常版と計測版を作る。イメージ ID は [ビルドスクリプト](../eval/build_phase4.sh) に固定した。build.meta、build.log、差分、実行ファイルと設定のハッシュを保存する。初回に A の10個・B の11個のオブジェクトが全てコンパイルされたことをログで確認する。今回 C++ は -O3、Rust は opt-level=3。明示的な native と fast-math 指定はない。
2. 容量は開発用1回の出力約13 MiB と392 MiB を基に3構成×通常1回と計測10回で約14 GiB を見込む。最終評価の出力・トレースは未測定。空き約96 GiB (準備時) を全試行分の保証に使わず、保存先と容量を実行前に確認する。
3. 入力ごとにランチャーを1回呼ぶ。各構成で通常版を1回、計測版を pilot なら1回、variable または fixed なら10回実行する。出力先は入力・モード別に新しく指定する（例 `/tmp/avia-pilot-01` と `/tmp/ouster-pilot-01`）。正式時は同じ論理 CPU を単独で使う。variable は通常の周波数制御を保ち、管理者権限を要しない。fixed を追加で使う場合だけ管理者が元の上下限を記録して周波数を固定し、終了・異常時に復元して読み戻す。固定と復元を事前に実機で確認する。fixed は上下限不一致なら拒否する。スクリプト自体は設定を書き換えない。各起動の前後で上下限を再確認し、監視値と設定を各実行に対応させる。設定値と実効周波数を区別する。
4. OMP_NUM_THREADS=1、CPU を指定して実行する。通常版と同一構成の計測版で軌跡・オドメトリ・点群・フレーム表（C++ は設定出力も）をバイト比較する。performance.json に同期先頭10件を除いた処理時間の p50・p95・p99、子プロセスの最大 RSS と平均 CPU 使用率を記録する。差異や途中終了があれば、その組を正式値に使わない。ランチャーは開発用2本専用である。

### 実行と再集計

ホストの Python 3.12 と固定 Docker を使う。作業場所はリポジトリ直下。ビルドログを含む新しい build.sha256 が必要なので、旧形式のビルドは使わない。事前検査では対象の PLIN、ビルド成果物、最適化フラグ、設定、タグとイメージの識別子を照合する。選択した論理 CPU の周波数ポリシーとブーストが読め、同じ物理コア以外に監視用 CPU が必要になる。各回の前後でポリシーが変われば停止する。

以下の例は開発用 Avia の可変クロック測定用。B と C を含むビルドは手順1で作成済みとし、build と out はそれぞれ外部のビルド親と未使用の出力先に設定する。Ouster は ID を ouster-nc-quad-easy に替え、別の出力先を指定する。

```sh
bash eval/run_phase4_profile.sh 2 "$build" avia-quick-shack "$out" variable
python3 -B eval/phase4_clock.py summary "$out" | cmp - "$out/summary.json"
```

preflight.json が事前検査の結果、environment.json は全試行共通の条件とハッシュを持つ。A-0 は通常版、A-1 は第1組の計測版を表す。各回の .meta.txt は実行情報、.jsonl は開始・終了時と約1秒ごとの監視記録。performance.json を含む出力先全体を保存する。再集計は .meta.txt の性能値、監視ログ、子プロセスの開始・終了記録、odom.bin と環境記録を使う。summary.json の sequence は実行順で、組の比と監視値を併記する。loadavg は1分負荷、busy_percent は /proc/stat の先頭8項目に占める idle・iowait 以外の増分の割合。温度は k10temp の Tctl（千分の1℃）、周波数は scaling_cur_freq（kHz）を使う。取得不能と異常終了を区別し、停止時にはログを保全する。再集計の一致だけで全10組が有効とは判断せず、groups、各指標の n、missing、attempts と監視値を点検する。

## 準備時の検証

CPU 2 の上下限は 613954・5662016 kHz。管理者認証が必要で変更せず、可変時の fixed 拒否と模擬ファイルでの例外時復元を確認した。初回の予備実行ではシェルの環境設定分が子プロセス統計に混入したため、計測プロセスを分離した。CPU 3 で再実行し、全構成で通常版と計測版が一致した（Avia は各487出力・計測対象480件、Ouster は各1,985出力・計測対象1,981件）。予備実行は動作確認専用であり、負荷の重なる時間帯を含む。最終評価用の推定器は実行していない。

抽出 T1〜T4、連結3件、計測関連5件が通過。R1 で対象範囲と基点を確認し、R2 で連結・計測の Red と Green、固定拒否と PLIN 11本の照合を再現した。編集順の独立確認はできなかった。R3 の必須指摘は0件。R4 では再コンパイルの推奨に対し、初回ビルドログで全件のコンパイルを確認した。ログは `~/data/slamrun-runs/phase4-prep-20261231/` に保存する。
