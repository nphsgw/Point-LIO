# ネイティブ実験の実行仕様

2027-01-01 に [プラン](../agents/plans/native-performance.md) J1〜J5 を承認。対象は開発用 Avia、Ouster の順。比較と停止条件は同3〜6節に固定。外部9本は後述の承認に基づく。通常の固定環境ルールへの例外はこの実験のホスト実行と隔離した Rust 1.99.0 の Cargo、T・TL の CPU 指定、L・TL の ThinLTO のみ。システム更新は行わない。

リポジトリ直下から実行する。RUN はリポジトリ外の新しい絶対パス。固定 Docker、CPU 2、監視 CPU 0、単独実行を要する。テストは `python3 -B tests/harness/test_native.py`。以下の各段階は直前の成功が前提。

```bash
python3 -B eval/native_build.py "$RUN"
python3 -B eval/native_perf.py pilot "$RUN"
python3 -B eval/native_perf.py explore "$RUN"
python3 -B eval/native_perf.py confirm "$RUN"
```

D0 は build_phase4.sh の固定 D。P とホスト各版は同じ D を一時展開し、入出力と計装の出力先だけ差し替える。ホストは Cargo の設定を隔離し、ビルド・テストは release locked offline。候補の部品出力は各構成の外部ディレクトリに生成し既存の比較器を使用。固定版は主要コマンドの Rust テスト・部品照合を使用する。

予備は未変更 D0 と各構成を通常・計測各1回、探索は環境系列と最適化系列、確認は D0 先行から交互に10組。予備と通常版は統計に入れない。主指標は wall_s、中央値・区間・先行順別の集計はプラン6節に従う。出力差や欠測を検知したら記録を残して停止する。出力差の診断では同じ通常版で full または divergence を別取得し、最初の差を調べる。結果の採否は監視値の点検と別実行の安全性検査を含めて判断する。

## 検査と追試

2027-01-01、3回目の差し戻しと再レビューを承認。ビルド一覧の必須項目を照合する。入力・ビルドに対して各段階の冒頭でハッシュを検査し、各試行前後にファイルの識別情報・サイズ・変更時刻を検査する。単独実行中は親ディレクトリを交換しない。各段階の再集計は同じコマンドに `--replay` を追加する。元と同じ保存場所・実行環境で行う。

ホストの Python 3.12 は計測親が vfork を使うと親の RSS を子の最大 RSS として拾う場合がある。このためホストの計測親は fork/exec を使い、固定 Docker の Python 3.8 と起動方法を揃える。最大 RSS は子の起動時を含むプロセスの値で、推定器のヒープ使用量とは区別する。

開発用の確認後に `python3 -B eval/native_checks.py "$RUN"` で内部・安全性検査を行う。開発用2本は通常版 divergence で各1回、Avia 派生入力は既存の生成器と固定ハッシュを使い基本・追加の計34組を検査する。容量は固定 D に [既存試験](../tests/ivox/run_capacity.sh)を使い、候補では同じ Rust 試験を候補の設定で実行する。テストは `python3 -B tests/harness/test_native_checks.py`。

2027-01-01 に人が承認した例外として、この追加実験のホスト実行限定で、[トレースの仕様](trace-format.md)の Docker イメージ ID 欄には `sha256:` に続けて confirm/environment.json の SHA256 を格納する。各試行の provenance.json に種別、参照先、実行ファイルと入力のハッシュを記録する。D0 では従来どおり固定イメージ ID を格納する。追加実験のトレースを正式比較に流用しない。

## 外部9本

2027-01-01 に外部9本の検証を承認。開発用の RUN を DEV とし、新規出力先 EXT を指定する。テストは `python3 -B tests/harness/test_native_external.py`。次の順で実行し、失敗時は停止する。

```bash
python3 -B eval/native_external.py build "$DEV" "$EXT"
python3 -B eval/native_external.py confirm "$DEV" "$EXT"
python3 -B eval/native_external.py replay "$DEV" "$EXT"
python3 -B eval/native_external.py checks "$DEV" "$EXT"
```

候補を TL に固定。Flatwall 01〜08 は開発用バイナリと Avia 設定、maths-hard は両版に同一の専用較正を適用する。既存の入力選択・計測・内部検査を共用し、プラン6節の外部条件を適用する。ホストの内部検査は EXT の confirm/environment.json を参照する。
