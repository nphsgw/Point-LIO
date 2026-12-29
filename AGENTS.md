通常作業は `python3 -B agents/tools/session_start.py` で開始する。対象が決まっていれば `--scope ivox` または `--bug BL-021` のように絞る。交代・終了時は[共通手順](agents/handoff/workflow.md)に従う。独立レビューは依頼書の範囲だけを読む。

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

## 必要な情報の読み方

- 見出し・定義・呼び出し元を検索し、該当箇所から読む。判断に必要なら周辺や全文へ広げる。過去のログ・実施記録は根拠が必要なときに参照する。
- 実行前に[主要コマンド](agents/commands.md)の該当行と前提条件・禁止事項を確認する。C++ と Rust は指定の Docker 環境を使い、固定イメージを作り直さない。評価入力の SHA256 不一致時は停止する。
- 差分は対象ファイルと変更量から確認する。長い出力は保存し、終了コード・件数・最初の異常と保存先から読む。

未記入のコマンドは推測して実行しない。必要な操作について確認する。

## 作業前に読むもの

[作業別のルール](agents/README.md)の該当項目をすべて読む。仕組みを追加するときは[既存機能の削減も検討する](agents/README.md#ルールを足す変える)。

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
