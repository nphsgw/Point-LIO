# フェーズ1: 静的解析・TSan・ROS 経路サニタイザの実行記録

2026-12-28、`dev`(`f215db7`)から切った `feat/phase1-static-sanitizers` ブランチ上で、計画書フェーズ1の未実行手段(TSan、ROS 経路の ASan+UBSan、MSan 制約確認、`cppcheck`、`clang-tidy`)を実行した。`src/`・`include/` の変更や、新しい台帳項目の起票は行っていない。

- 対象コミット: `f215db7`(`git_dirty=1`: 未追跡の `rust/target/` のみ)
- イメージ: `point-lio-noetic:latest` = `point-lio-noetic:pinned`(`sha256:4ffccd043d071a088d7b09e80eb78cbef3b61d777e2b4f146768bac3def2dead`)
- 完了後のイメージ整合: `docker/check_packages.sh` で `packages.lock`・`livox_ros_driver` と一致(`ok`)
- 開発用2 bag: `avia-quick-shack`、`ouster-nc-quad-easy`([evaluation-data.md](evaluation-data.md) の SHA256 と一致確認済み)。封印済みの最終評価用データは触れていない

## 1. TSan(BL-002 の再現と競合調査)

- 記録先: `~/data/slamrun-runs/phase1-tsan-20261228`(`meta.txt`、`build.log`、`tsan_smoke.46`、`tsan_avia.849`、`tsan_ouster.1083`、`node_*.log`、`odom_*.bag`、`traj_*.tum`)
- コンパイラ: `c++ (Ubuntu 9.4.0-1ubuntu1~20.04.2) 9.4.0`
- ビルドフラグ:
  - `CMAKE_CXX_FLAGS_DEBUG="-g -fsanitize=thread -fno-omit-frame-pointer"`
  - `CMAKE_EXE_LINKER_FLAGS="-fsanitize=thread -B/usr/lib/gcc/x86_64-linux-gnu/10"`
  - 注記: Ubuntu 20.04 の `libtsan0` が GCC 10 由来(`10.5.0-1ubuntu1~20.04`)のため、`libtsan_preinit.o` が `/usr/lib/gcc/x86_64-linux-gnu/10/` にある。`-B` を付けない初回リンクは `cannot find libtsan_preinit.o` で失敗した。
- 実行条件: `--security-opt seccomp=unconfined`、`setarch $(uname -m) -R`、`OMP_NUM_THREADS=1`、`PLAY_RATE=1`、`TSAN_OPTIONS="halt_on_error=0:second_deadlock_stack=1:log_path=/out/tsan_<id>"`
- 検出力の確認: 意図的なデータ競合を含む最小プログラム(`tsan_smoke`)を同フラグでリンク・実行し、`ThreadSanitizer: data race` の検出を確認した(`tsan_smoke=detected`)。

### 結果

| bag | 出力姿勢数 | ノード生存 | 警告総数 | Point-LIO 内 data race | その他 data race | signal-unsafe / errno |
| --- | --- | --- | --- | --- | --- | --- |
| `avia-quick-shack` | 374(通常 487) | yes | 70 | 23 | 5 | 37 / 1 |
| `ouster-nc-quad-easy` | 515(通常 1985) | yes | 86 | 23 | 21 | 37 / 1 |

- **BL-002 を両 bag で再現した**: ROS の `AsyncSpinner(0)` コールバックスレッド(`livox_pcl_cbk` / `standard_pcl_cbk` / `imu_cbk`)とメインスレッド(`sync_packages` / `process_measures`)の間で、以下への非同期アクセスが TSan により直接検出された。
  - `lidar_buffer`: `src/li_initialization.cpp:107, 200, 249, 308`(`400` 付近の破棄・操作を含む)
  - `time_buffer`: `src/li_initialization.cpp:108, 201, 307`
  - `imu_deque`: `src/li_initialization.cpp:239, 297, 362`、`src/laserMapping.cpp:925`
  - `last_timestamp_imu`: `src/li_initialization.cpp:241`(書込) ⇔ `333`(読出)
  - 未同期の `lidar_buffer` を介して渡される `PointCloudXYZI`: `src/preprocess.cpp:50`(`livox_pcl_cbk` 163 行 / `standard_pcl_cbk` 69 行) ⇔ `src/li_initialization.cpp:318, 319`
- **その他の TSan 検出(Point-LIO 由来・起票候補)**:
  - `SigHandle(int)`(`src/laserMapping.cpp:54`): `ROS_WARN` と `sig_buffer.notify_all()` をシグナルハンドラ内で呼んでいることによる `signal-unsafe call inside of a signal`(各 bag 37 件)および `signal handler spoils errno`(各 bag 1 件)。
- **Point-LIO 外の検出(参考)**: `libOpenNI2.so.0` の `unlock of an unlocked mutex`(各 3 件)、`liblog4cxx.so.10` の `lock-order-inversion`(各 1 件)、`libroscpp.so` / `tsan_new_delete.cpp` の data race(`avia` 5 件、`ouster` 21 件)。
- **注意**: TSan の負荷により `PLAY_RATE=1` の再生がノード処理を追い越したため、処理姿勢数は通常時より少ない(`avia` 374/487、`ouster` 515/1985)。

## 2. ROS 経路の ASan + UBSan

- 記録先: `~/data/slamrun-runs/phase1-ros-asan-ubsan-20261228`(`meta.txt`、`build.log`、`node_*.log`、`odom_*.bag`、`traj_*.tum`)
- ビルドフラグ(`pointlio_offline` での BL-015/BL-018 検証と同じ):
  - `CMAKE_CXX_FLAGS_DEBUG="-g -fsanitize=address,undefined,float-cast-overflow -fno-omit-frame-pointer"`
  - `CMAKE_EXE_LINKER_FLAGS="-fsanitize=address,undefined,float-cast-overflow"`
- 実行条件: `--security-opt seccomp=unconfined`、`setarch $(uname -m) -R`、`OMP_NUM_THREADS=1`、`PLAY_RATE=1`、`ASAN_OPTIONS="halt_on_error=0:detect_leaks=0:log_path=/out/asan_<id>"`、`UBSAN_OPTIONS="print_stacktrace=1:halt_on_error=0:log_path=/out/ubsan_<id>"`
- 結果:
  - `avia-quick-shack`: **487 / 487 姿勢**完了、`node_alive_avia=yes`、ASan **0 件**、UBSan **0 件**。
  - `ouster-nc-quad-easy`: **887 / 1985 姿勢**処理(ASan+UBSan の負荷で `PLAY_RATE=1` 再生が追い越し途中までの到達)、`node_alive_ouster=yes`、ASan **0 件**、UBSan **0 件**。
  - 注記: `detect_leaks=0` のためリーク検査は無効(ROS 終了時の静的シングルトン由来のリーク報告を避けるため)。

## 3. MSan の制約確認

固定イメージ `point-lio-noetic:pinned`(`docker/packages.lock`)には **GCC 9 のみ**が入り、`clang++` および MSan 計装済みのシステムライブラリ(libstdc++・Boost・PCL・ROS Noetic)が含まれないため、MSan はこの固定環境では実行できない(未実行。通過扱いにしない)。

## 4. 静的解析(`cppcheck`・`clang-tidy`)

記録先: `~/data/slamrun-runs/phase1-static-20261228`

### 4.1 `cppcheck`(ホスト 2.13.0)

```bash
cppcheck --enable=warning,performance,portability --std=c++14 --language=c++ \
  --inline-suppr -I include -I src --suppress=missingIncludeSystem \
  --template='{file}:{line}:{severity}:{id}:{message}' <target>
```

| 対象 | 出力ファイル | 行数 | 主な内容・制約 |
| --- | --- | --- | --- |
| `src/` | `cppcheck_src.txt` | 9 | `include/common_lib.h:25` の `MTK_BUILD_MANIFOLD` 展開で `syntaxError` となる制約あり(`-DMTK_BUILD_MANIFOLD(...)=` でもヘッダ側 `#define` により解消せず)。`src/preprocess.h:29` で `orgtype::dista` / `angle`、`src/preprocess.cpp:10` で `time_unit_scale` / `time_unit` / `disB` / `vx` / `vy` / `vz` の未初期化メンバ警告 |
| `include/ivox/` | `cppcheck_ivox.txt` | 6 | `ivox3d_node.hpp:361,364,377,380,390,397` の後置 `++` 性能注意のみ(範囲外の `IVoxNodePhc`) |
| `include/IKFoM/` | `cppcheck_ikfom.txt` | 17 | `mtkmath.hpp:231` の `S2_w_expw_` で `return` 文欠落、`mtkmath.hpp:134` の符号付き `r>>31`(`normalize`、未使用)、`esekfom.hpp:104` のメンバ未初期化警告など |

### 4.2 `clang-tidy`(LLVM 10.0.0、使い捨てコンテナ内)

`point-lio-noetic:pinned` を一切変更しないため、`docker run --rm` の使い捨てコンテナ内で `compile_commands.json` を生成し、`apt-get` で `clang-tidy` を一時導入して `src/*.cpp` 12 ファイルすべてを解析した(`--checks='-*,bugprone-*,clang-analyzer-*,misc-*,performance-*'`、`--header-filter='/ws/src/point_lio/(src|include/ivox)/.*'`)。終了後に `docker/check_packages.sh` が `ok` であることを確認済み。

- 出力: `clang_tidy_src.txt`(延べ 693 件、ユニーク 139 件。致命的パースエラーなし)
- ユニーク件数の内訳:
  - `misc-non-private-member-variables-in-classes`: 88(スタイル)
  - `bugprone-narrowing-conversions`: 28(主に `preprocess.cpp`・`laserMapping.cpp:333-334`・`li_initialization.cpp:85,178`・`ivox3d.h:338-340`)
  - `misc-unused-parameters`: 9
  - `clang-analyzer-deadcode.DeadStores`: 6(`preprocess.cpp:322,377,540,546,686,687`)
  - `performance-unnecessary-value-param`: 5
  - `clang-diagnostic-c++11-narrowing`: 1(`include/ivox/ivox3d.h:340`、`IVox::StatGridPoints()` 内の `int → float` 初期化子リスト狭小化。未使用関数)
  - `bugprone-branch-clone`: 1(`src/parameters.cpp:138`、未知 `ivox_nearby_type` の `else` が `NEARBY18` にフォールバック)
  - `clang-analyzer-core.UndefinedBinaryOperatorResult`: 1(`src/preprocess.cpp:950`、`plane_judge` 内の `two_dis`)

### 4.3 仕分け(新規の台帳起票候補。承認待ちのため台帳へは未追加)

| 場所 | 発見元 | 内容 | 範囲内か | 区分案 |
| --- | --- | --- | --- | --- |
| `src/laserMapping.cpp:54` | TSan | `SigHandle(int)` 内の `ROS_WARN` / `sig_buffer.notify_all()`(async-signal-unsafe、`errno` 破壊) | ROS 経路のみ | 起票候補 (a) |
| `src/preprocess.cpp:17-18, 890` | `cppcheck` | `disA = 0.01; disA = 0.1; // B?` により `disB` 未初期化(`feature_enabled` 経路) | 範囲外(特徴抽出未使用) | 起票候補 (a/b) |
| `src/preprocess.cpp:950` | `clang-tidy` | `plane_judge` で `two_dis` が未初期化になり得る | 範囲外(特徴抽出未使用) | 起票候補 (a) |
| `include/IKFoM/IKFoM_toolkit/mtk/src/mtkmath.hpp:231` | `cppcheck` | `S2_w_expw_` の `return res;` 欠落 | 範囲外(`S2` 未使用) | 起票候補 (a/b) |
| `include/ivox/ivox3d.h:340` | `clang-tidy` | `StatGridPoints()` の `std::vector<float>{valid_num, ...}` 狭小化エラー(clang ではエラー) | 範囲外(未使用関数) | 起票候補 (b) |
| `src/preprocess.cpp:10`(`time_unit_scale` 等)、`src/preprocess.h:29` | `cppcheck` | コンストラクタ未初期化メンバ(`time_unit_scale` は `process()` 内で必ず代入される) | 一部範囲内(実害未確認) | 参考(必要なら確認) |
| `src/parameters.cpp:138`、`preprocess.cpp` の narrowing/DeadStores 等 | `clang-tidy` | 既知のフォールバック・仕様上の `double → float` 変換・未使用変数 | — | 良性 / スタイル |

## 5. 未検証の範囲

- **MSan**: 上記 3 節の環境制約により未実行。
- **ROS 経路 ASan+UBSan の `ouster` 後半**: `PLAY_RATE=1` のため 887 / 1985 姿勢までの到達(全フレームは `pointlio_offline` で確認済み、`docs/bug-ledger.md` の BL-015/018/029/031)。
- **TSan の全フレーム到達**: `PLAY_RATE=1` のため `avia` 374/487、`ouster` 515/1985 姿勢までの到達。`PLAY_RATE` を下げた再実行や、BL-002 修正後の再確認は未実施。
- **リーク検査(`detect_leaks=1`)**: ROS 終了時のシングルトンと混ざるため今回は `detect_leaks=0`。
- **`cppcheck` の `src/` 全体パース**: `MTK_BUILD_MANIFOLD` 展開で止まったファイル(`common_lib.h` 以降の `Estimator.cpp`・`IMU_Processing.cpp`・`laserMapping.cpp`・`li_initialization.cpp` 等)の `cppcheck` 検査は不完全(`clang-tidy` は全 12 ファイルをパース完了)。
- **`include/IKFoM/` への `clang-tidy`**: `--header-filter` は `src/` と `include/ivox/` に絞ったため未実施。
