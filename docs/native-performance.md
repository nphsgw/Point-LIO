# ネイティブ実験の実行仕様

2027-01-01 に [プラン](../agents/plans/native-performance.md) J1〜J5 を承認。対象は開発用 Avia、Ouster の順。比較と停止条件は同3〜6節に固定。外部9本は別判断。通常の固定環境ルールへの例外はこの実験のホスト実行と隔離した Rust 1.99.0 の Cargo、T・TL の CPU 指定、L・TL の ThinLTO のみ。システム更新は行わない。

リポジトリ直下から実行する。RUN はリポジトリ外の新しい絶対パス。固定 Docker、CPU 2、監視 CPU 0、単独実行を要する。テストは `python3 -B tests/harness/test_native.py`。以下の各段階は直前の成功が前提。

```bash
python3 -B eval/native_build.py "$RUN"
python3 -B eval/native_perf.py pilot "$RUN"
python3 -B eval/native_perf.py explore "$RUN"
python3 -B eval/native_perf.py confirm "$RUN"
```

D0 は build_phase4.sh の固定 D。P とホスト各版は同じ D を一時展開し、入出力と計装の出力先だけ差し替える。ホストは Cargo の設定を隔離し、ビルド・テストは release locked offline。候補の部品出力は各構成の外部ディレクトリに生成し既存の比較器を使用。固定版は主要コマンドの Rust テスト・部品照合を使用する。

予備は未変更 D0 と各構成を通常・計測各1回、探索は環境系列と最適化系列、確認は D0 先行から交互に10組。予備と通常版は統計に入れない。主指標は wall_s、中央値・区間・先行順別の集計はプラン6節に従う。出力差や欠測を検知したら記録を残して停止する。出力差の診断では同じ通常版で full または divergence を別取得し、最初の差を調べる。結果の採否は監視値の点検と別実行の安全性検査を含めて判断する。
