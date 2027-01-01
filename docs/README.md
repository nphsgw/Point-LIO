# 現在地と文書の地図

初めて動かす方は[日本語の README](../README.md)へ。比較結果を知りたい方は[検証結果の総括](verification-summary.md)から読めます。

| 調べたいこと | このページの索引 |
| --- | --- |
| どの版を比較したか、何が残っているか | [進捗](#1-いまどこか)・[次の作業](#2-次の作業)・[ゲート](#ゲート) |
| 評価を再現する方法と結果 | [計画と比較結果](#計画と比較結果)・[仕様と基準出力](#仕様と基準出力) |
| 個々の変更をどう検証したか | [実装と検証の記録](#実装と検証の記録)・[基準を決めた経緯](#基準を決めた経緯) |
| 開発に参加する手順 | [開発手順](#開発手順)・[主な節目](#4-主な節目とコミット)・[更新方法](#日々の更新) |

**進捗と次の作業の正本はこの文書だけ**に置く。計画書・プラン・記録は、自分の中身の状態(草案/承認済み/完了)だけを持ち、全体の進捗は書かない。

最終更新: 2027-01-01(フェーズ5通過・検証結果の総括・台帳整理・文書の再整理・ネイティブ外部9本の検証)

## 1. いまどこか

### 系統ごと

| 系統 | 状態 | 詳細 |
| --- | --- | --- |
| A(現状の C++) | 確定。タグ `A-v1`(`3dc49bc`) | [a-baseline.md](history/a-baseline.md) |
| B(修正した C++) | 確定。タグ `B-v1`(`9d4fa41`) | 修正と決定は[台帳](bug-ledger.md) |
| C(Rust) | 完成。タグ `C-v1`(`4d6d13b`) | [完成ゲート](gates/2026-12-31-c-complete.md) |
| D(改良した Rust) | 完成。単一スレッド版 `bd90fd9` | [正式比較](phase5-comparison.md) |

### フェーズごとの進捗

フェーズの定義・実施時期・完了条件の正本は[計画書](rust-reimplementation-verification-plan.md)の「フェーズ」。この表では各フェーズの現在の状態と根拠だけを管理する。フェーズ 1・2・3 の範囲ごとの詳細は下の「移植の範囲ごと」表。

| フェーズ | 状態・根拠 |
| --- | --- |
| **フェーズ0: 土台づくり** | **終了**(2026-12-28 ゲート通過 [2026-12-28-phase0-exit.md](gates/2026-12-28-phase0-exit.md))。完了条件外: PLIN の生成・摂動と A の性能予備計測は実施済み。正式性能計測と MSan を持ち越し(ハーネス差分レビューは [ros-free-harness.md](../agents/plans/ros-free-harness.md) §11 で実施済み) |
| **フェーズ1: バグ調査** | **進行中**(台帳34件(分類済み32・仮説2)。BL-019・023 は継続調査 [bug-ledger.md](bug-ledger.md))。手段の進捗: ASan+UBSan(offline 修正後0件・ROS `detect_leaks=0` `avia` 487/487・`ouster` 887/1985 で0件)・TSan(BL-002 両 bag 再現、`avia` 374/487・`ouster` 515/1985 で全フレーム未到達)・`cppcheck`/`clang-tidy`([phase1-static-and-sanitizer-validation.md](phase1-static-and-sanitizer-validation.md))・手動+LLM レビュー(`13bf9ae`・`b4d22ca`・`aaf3b69`)は済。MSan は GCC 9 環境制約で未実行。IMU の PLIN 摂動 4 種の結合は実施済み。フェーズ1の摂動条件全体の調査は継続 |
| **フェーズ2: B の作成とテスト固定** | **完了**(全5範囲で条件1〜5 済。B-v1 確定) |
| **フェーズ3: Rust 実装(C)** | **完了**(全5範囲 L1・L2、開発用 L3、条件4・注入確認を満たし、[C 完成ゲート](gates/2026-12-31-c-complete.md)通過) |
| **フェーズ4: 比較と報告** | [開発用2本の正式性能計測](../agents/records/phase4-variable-clock.md#開発用2本の正式性能計測)と[9本の正式外部検証](phase4-external.md)済み。全90組で性能・精度・地図を集計し、B・C は別途各9回の内部検査済み。[実行手順](phase4.md)。[総合比較・摂動・Flatwall診断](phase4-comparison.md)を作成。完了。実機飽和と実走容量到達は追加課題 |
| **フェーズ5: D(改良 Rust)** | **完了**。[単一スレッドの改良](../agents/plans/d-event-loop.md)を実装し、[正式比較と安全性検査](phase5-comparison.md)を実施。[完了ゲート](gates/2026-12-31-phase5.md)通過 |
| 追加実験 | [ネイティブ版の開発用2本・外部9本](../agents/records/native-performance.md)を検証。Flatwall 3本で最大 RSS の増加が上限5%を超えたため固定 D を維持 |

### 移植の範囲ごと(フェーズ2・3の詳細、計画書 §6 の5条件)

フェーズ2(条件 1〜5 の準備)とフェーズ3(「移植」列の Rust 実装)を範囲ごとに追う表。範囲は移す順。条件は **1 定義の文書 / 2 台帳(フェーズ1・2) / 3 L1・L2 の試験(フェーズ2) / 4 再現性(フェーズ2) / 5 注入による確認(フェーズ2)**、**移植**は **フェーズ3(Rust 実装 C)**。「—」は、この範囲について条件を満たしたかを誰も判断・記録していないもの。

| 範囲 | 1 | 2 | 3 | 4 | 5 | 移植(フェーズ3) |
| --- | --- | --- | --- | --- | --- | --- |
| 数学と状態の表現 | 済 | 済 | 済 | 済 | 済 | 完了([math-state.md](../agents/plans/math-state.md)) |
| 前処理 | 済 | 済 | 済 | 済 | 済 | 完了([preprocess.md](../agents/plans/preprocess.md)) |
| iVox | 済 | 済 | 済 | 済 | 済 | 完了([ivox.md](../agents/plans/ivox.md)) |
| 推定器 | 済 | 済 | 済 | 済 | 済 | 完了([初回通過](../agents/plans/estimator.md)後、変種差で再判定待ちを経て[完了維持](gates/2026-12-31-c-complete.md#8-判定)) |
| イベントループ | 済 | 済 | 済 | 済 | 済 | 完了([プラン](../agents/plans/event-loop.md)) |

トレースの仕様の状態は [trace-format.md](trace-format.md) の状態行を見る。

### ゲート

出来事を起点に開き、人が判定する。手順は5節。記録は docs/gates/ に1ゲート1ファイルで置き、判定の後は書き換えない。

| ゲート | 開くきっかけ | 判定の基準(計画書) | 記録 |
| --- | --- | --- | --- |
| 範囲の着手 | 範囲の移植を始める前(プラン草案の作成後) | §6 の5条件 | 数学と状態の表現はゲート導入前に通過扱い(プランの承認)、[2026-12-22 前処理(通過)](gates/2026-12-22-preprocess-start.md)、[2026-12-29 iVox(通過)](gates/2026-12-29-ivox-start.md)、[2026-12-29 推定器(通過)](gates/2026-12-29-estimator-start.md)、[2026-12-31 イベントループ(通過)](gates/2026-12-31-event-loop-start.md) |
| 範囲の完了 | 範囲のプランの手順をすべて終えたとき | フェーズ3の完了条件(範囲ごと) | 数学と状態の表現はゲート導入前に通過扱い(プランの完了)、[2026-12-28 前処理(通過)](gates/2026-12-28-preprocess-complete.md)、[2026-12-29 iVox(通過)](gates/2026-12-29-ivox-complete.md)、[2026-12-31 推定器(通過)](gates/2026-12-31-estimator-complete.md)、[2026-12-31 イベントループ(通過)](gates/2026-12-31-event-loop-complete.md) |
| フェーズ0の終了 | 完了条件が揃ったとき | フェーズ0の完了条件 | [2026-11-01(一部判定済み)](gates/2026-11-01-phase0-exit-phase1-cutoff.md)、[2026-12-28(通過・終了)](gates/2026-12-28-phase0-exit.md) |
| フェーズ1の打ち切り | 計画書の手段の表を一通り実行したとき | フェーズ1の終了条件・完了条件 | [2026-11-01(一部判定済み)](gates/2026-11-01-phase0-exit-phase1-cutoff.md) |
| B のタグ | 全範囲でフェーズ2の完了条件が揃ったとき | フェーズ2の完了条件(全範囲) | [2026-12-31 B のタグ(通過)](gates/2026-12-31-b-tag.md) |
| C の完成 | 全範囲の完了ゲートを通ったとき。通ると最終評価用のデータの封印を解く | §6 の C の完成点 | [2026-12-31 C の完成(通過)](gates/2026-12-31-c-complete.md) |
| フェーズ4の完了 | 報告がそろったとき | 各フェーズの完了条件 | [2026-12-31(通過)](gates/2026-12-31-phase4.md) |
| フェーズ5の完了 | 報告がそろったとき | フェーズ5の完了条件 | [2027-01-01(通過)](gates/2026-12-31-phase5.md) |

## 2. 次の作業

当初の比較検証は[総括](verification-summary.md)にまとめた。フェーズ1の打ち切りは未判定。以下は継続調査の優先順。

1. [台帳](bug-ledger.md)の BL-019（72万件目の添字）と BL-023（同時刻 IMU の送り）を調査する。
2. フェーズ1で残る MSan の環境制約と摂動条件の網羅状況を確認する。
3. [数学と状態の表現](../agents/plans/math-state.md)の完了時に持ち越した未検証事項を確認する。

### 人の判断を待っているもの

- [ネイティブ性能改善プラン](../agents/plans/native-performance.md#7-判断事項)の次の調査として、Flatwall 02〜04 の最大 RSS 増加の原因を切り分けるか判断する。

## 3. 文書の地図

仕様・計画・比較報告は `docs/` 直下、初期の計測と数学の検証資料は [history/](history/)、判定時点の記録は [gates/](gates/) にある。上流のセンサ設定や論文の情報は [upstream/README.md](upstream/README.md) に残している。

### 関係

矢印は「上の文書が下の文書を決める・下の文書が上の文書の根拠になる」の向き。

```mermaid
flowchart TD
  hub["docs/README.md<br>進捗と文書の地図(正本)"]
  subgraph core["正本"]
    plan["計画書"]
    prereg["事前登録"]
    ledger["バグ台帳"]
  end
  rules["ルール(agents/rules)"]
  spec["仕様(共通契約)"]
  plans["プラン(agents/plans)"]
  records["実施記録(agents/records)"]
  evidence["記録(検証の証拠)"]
  gates["ゲート(docs/gates)"]
  hist["履歴(承認済み・承認待ちの提案)"]

  hub --> core
  plan --> prereg
  plan --> ledger
  plan --> spec
  plan --> plans
  prereg --> rules
  hist -. 反映済み .-> prereg
  spec --> plans
  plans --> records
  plans --> evidence
  ledger --> evidence
  hub --> gates
```

### 一覧

種類ごとの読み方:

- **正本**: 方針と判定を決める。変えるには人の承認が要る
- **仕様**: C++ と Rust が従う形式・定義
- **プラン**: 1つの作業の設計。実装で決めたことと、次の手順への引き継ぎを含む
- **実施記録**: プランの手順ごとに、何を実行し何が出たか、レビューの経緯。agents/records/ にプランと同じ名前で置く。2026-11-18 より前に完了したプラン(ros-free-harness.md・math-state.md)は、記録をプランの中に持つ
- **記録**: ある日に何を実行し何が出たかの証拠。後から書き換えない
- **履歴**: 正本へ反映するための提案(承認済み・承認待ちを含む)。理由を辿るために残す

#### 計画と比較結果

| 文書 | 種類 | 何のために読むか |
| --- | --- | --- |
| [rust-reimplementation-verification-plan.md](rust-reimplementation-verification-plan.md) | 正本 | 目的、比較の定義、評価の3層、§6 の移植を始める条件、フェーズ、決定事項 |
| [metrics-preregistration.md](metrics-preregistration.md) | 正本 | 評価指標と計算法、B→C の合否(J1〜J6)と範囲ごとの (a, r) |
| [bug-ledger.md](bug-ledger.md) | 正本 | B に入れる修正と、その決定 |
| [evaluation-data.md](evaluation-data.md) | 仕様 | 評価 bag の入手先、PLIN への変換、SHA256、最終評価用データ |
| [phase4.md](phase4.md) | 仕様 | 外部検証の対象、計測条件、準備の検証結果 |
| [verification-summary.md](verification-summary.md) | 比較報告 | 修正・移植・改良ごとの効果と限界、再現手順の入口 |
| [phase4-comparison.md](phase4-comparison.md) | 比較報告 | 3層・性能・安全性・再現性・実装コストと追加診断 |
| [phase4-external.md](phase4-external.md) | 実施記録 | 最終評価9本の精度・性能・地図・内部検査と記録の照合 |
| [phase5-comparison.md](phase5-comparison.md) | 比較報告 | C→D の処理全体・フレーム時間、最大 RSS、精度、地図、内部検査 |

#### 仕様と基準出力

| 文書 | 種類 | 何のために読むか |
| --- | --- | --- |
| [harness-input-format.md](harness-input-format.md) | 仕様 | 入力ファイル(PLIN)の形式 |
| [state-definition.md](state-definition.md) | 仕様 | 状態・誤差状態・座標系・単位(§6 の条件1) |
| [preprocess-definition.md](preprocess-definition.md) | 仕様 | 前処理(S2a・S2b・S3a・S3b)の入出力・演算・分岐・点の時刻と単位(§6 の条件1) |
| [ivox-definition.md](ivox-definition.md) | 仕様 | iVox(`IVox`・`pointBodyToWorld`・S3c・S8)の入出力・演算・LRU/退避・近傍探索の仕様(§6 の条件1) |
| [estimator-definition.md](estimator-definition.md) | 仕様 | 推定器(S4i・S5・S6・S4g・S7)の入出力・演算・分岐と、着手条件 1〜5 の証拠・不足項目 |
| [trace-format.md](trace-format.md) | 仕様 | 段階ごとの記録の形式(前処理から後の L2) |
| [golden/math/README.md](../golden/math/README.md) | 仕様 | 数学のゴールデン出力の形式・出所・更新の規則 |
| [golden/preprocess/README.md](../golden/preprocess/README.md) | 仕様 | 前処理のゴールデン出力の形式・出所・更新の規則 |
| [golden/ivox/README.md](../golden/ivox/README.md) | 仕様 | iVox のゴールデン出力の形式・出所・更新の規則 |
| [golden/estimator/README.md](../golden/estimator/README.md) | 仕様 | 推定器の部品ゴールデン出力の形式・出所・照合 |

#### 実装と検証の記録

| 文書 | 種類 | 何のために読むか |
| --- | --- | --- |
| [ros-free-harness.md](../agents/plans/ros-free-harness.md) | プラン | `pointlio_offline` とハーネスのテスト T1〜T14 |
| [harness-injection-validation.md](harness-injection-validation.md) | 記録 | ハーネスの判定(T1・T3・T4・T11・T13、T10・T12 の未確認分岐)が誤りを検出できること(条件5) |
| [phase1-static-and-sanitizer-validation.md](phase1-static-and-sanitizer-validation.md) | 記録 | フェーズ1の TSan(BL-002 再現)・ROS 経路 ASan+UBSan・MSan 制約・`cppcheck`・`clang-tidy` の実行結果 |
| [trace-b.md](../agents/plans/trace-b.md) | プラン | トレースの B への実装と、仕様 §8 の完了条件の確かめ |
| [records/trace-b.md](../agents/records/trace-b.md) | 実施記録 | トレース実装の手順ごとの実行結果とレビューの経緯 |
| [math-state.md](../agents/plans/math-state.md) | プラン | C の最初の範囲の設計と手順1〜8の記録 |
| [math-state-api.md](../agents/plans/math-state-api.md) | プラン | 上の範囲の Rust の公開 API |
| [preprocess.md](../agents/plans/preprocess.md) | プラン | 前処理(S2a・S2b・S3a・S3b)の Rust 移植の設計・検証・実装順 |
| [records/preprocess.md](../agents/records/preprocess.md) | 実施記録 | 前処理の Rust 実装の手順ごとの実行結果とレビューの経緯 |
| [ivox.md](../agents/plans/ivox.md) | プラン | iVox(`IVox`・`pointBodyToWorld`・S3c・S8)の Rust 移植の設計・検証・実装順 |
| [records/ivox.md](../agents/records/ivox.md) | 実施記録 | iVox の Rust 実装の手順ごとの実行結果とレビューの経緯 |
| [estimator.md](../agents/plans/estimator.md) | プラン | 推定器の Rust 移植の設計・検証・実装順 |
| [records/estimator.md](../agents/records/estimator.md) | 実施記録 | 推定器の B 回帰検証と Rust 移植の実施記録 |
| [event-loop.md](../agents/plans/event-loop.md) | プラン | イベントループの Rust 移植 |
| [records/event-loop.md](../agents/records/event-loop.md) | 実施記録 | Rust 自走・S9・注入試験と独立レビュー |
| [records/l3.md](../agents/records/l3.md) | 実施記録 | B 変種測定と C の開発用 L3 検証 |
| [phase4-variable-clock.md](../agents/plans/phase4-variable-clock.md) | プラン | 可変クロックでの性能計測条件と統計処理 |
| [records/phase4-variable-clock.md](../agents/records/phase4-variable-clock.md) | 実施記録 | 監視の影響、集計処理の検証、開発用の正式性能計測 |
| [d-event-loop.md](../agents/plans/d-event-loop.md) | プラン | D の記録処理と LiDAR 更新の設計 |
| [records/d-event-loop.md](../agents/records/d-event-loop.md) | 実施記録 | D の診断用検査省略・出力照合・LiDAR 区間診断 |
| [records/native-performance.md](../agents/records/native-performance.md) | 実施記録 | 固定 D とネイティブ版の開発用・外部比較、検証とレビュー |
| [実験仕様](native-performance.md) | 仕様 | ネイティブ実験の対象と実行順 |
| [native-performance.md](../agents/plans/native-performance.md) | プラン | 固定 D とホスト実行の比較、CPU 特化・ThinLTO の切り分けと採否 |

#### 基準を決めた経緯

| 文書 | 種類 | 何のために読むか |
| --- | --- | --- |
| [a-baseline.md](history/a-baseline.md) | 記録 | A の演算順の変種 V0〜V4 の幅と精度 |
| [fp-order-sensitivity.md](history/fp-order-sensitivity.md) | 記録 | ビルドフラグだけで軌跡がずれること(判定を J1〜J6 に変えた理由) |
| [metrics-preregistration-revision-proposal.md](history/metrics-preregistration-revision-proposal.md) | 履歴 | J1〜J6 に組み替えた理由 |
| [math-tolerance-proposal.md](history/math-tolerance-proposal.md) | 履歴 | 数学の範囲の (a, r) の導出 |
| [math-injection-validation.md](history/math-injection-validation.md) | 記録 | 数学の照合器が誤りを検出できること(条件5) |
| [math-step6-validation.md](history/math-step6-validation.md) | 記録 | C の数学の範囲の検証(debug/release、libm、逆アセンブル) |
| [math-log-l1-reproduction.md](history/math-log-l1-reproduction.md) | 記録 | BL-011 の発見(B も L1 を満たさない入力) |
| [math-log-l1-basis-investigation.md](history/math-log-l1-basis-investigation.md) | 記録 | BL-011 の L1 の基準の根拠の調査 |
| [bl011-b-fix-validation.md](history/bl011-b-fix-validation.md) | 記録 | BL-011 の B での修正と検証 |
| [preprocess-tolerance-proposal.md](preprocess-tolerance-proposal.md) | 履歴 | 前処理の範囲の (a, r) の導出と根拠 |
| [ivox-tolerance-proposal.md](ivox-tolerance-proposal.md) | 履歴 | iVox の範囲の (a, r) の導出と根拠 |

#### 判定記録

| 文書 | 種類 | 何のために読むか |
| --- | --- | --- |
| [gates/template.md](gates/template.md) | ひな形 | ゲートの記録を作るとき |
| [gates/2026-11-01-phase0-exit-phase1-cutoff.md](gates/2026-11-01-phase0-exit-phase1-cutoff.md) | 記録(ゲート) | フェーズ0の終了とフェーズ1の打ち切りの判断材料 |
| [gates/2026-12-22-preprocess-start.md](gates/2026-12-22-preprocess-start.md) | 記録(ゲート) | 前処理の範囲の着手の判断材料 |
| [gates/2026-12-28-phase0-exit.md](gates/2026-12-28-phase0-exit.md) | 記録(ゲート) | フェーズ0の終了ゲートの判定記録 |
| [gates/2026-12-28-preprocess-complete.md](gates/2026-12-28-preprocess-complete.md) | 記録(ゲート) | 前処理の範囲の完了ゲートの判断材料 |
| [gates/2026-12-29-ivox-start.md](gates/2026-12-29-ivox-start.md) | 記録(ゲート) | iVox の範囲の着手の判断材料 |
| [gates/2026-12-29-ivox-complete.md](gates/2026-12-29-ivox-complete.md) | 記録(ゲート) | iVox の範囲の完了ゲートの判断材料 |
| [gates/2026-12-29-estimator-start.md](gates/2026-12-29-estimator-start.md) | 記録(ゲート) | 推定器の範囲の着手ゲートの判断材料 |
| [gates/2026-12-31-event-loop-start.md](gates/2026-12-31-event-loop-start.md) | 記録(ゲート) | イベントループの着手判定資料 |
| [gates/2026-12-31-c-complete.md](gates/2026-12-31-c-complete.md) | 記録(ゲート) | C の完成判定資料 |
| [gates/2026-12-31-b-tag.md](gates/2026-12-31-b-tag.md) | 記録(ゲート) | B のタグと環境の固定 |
| [gates/2026-12-31-event-loop-complete.md](gates/2026-12-31-event-loop-complete.md) | 記録(ゲート) | イベントループの完了判定資料 |
| [gates/2026-12-31-estimator-complete.md](gates/2026-12-31-estimator-complete.md) | 記録(ゲート) | 推定器の範囲の完了判定資料 |
| [gates/2026-12-31-phase4.md](gates/2026-12-31-phase4.md) | 記録(ゲート) | フェーズ4の完了と D の設計の判断材料 |
| [gates/2026-12-31-phase5.md](gates/2026-12-31-phase5.md) | 記録(ゲート) | フェーズ5の完了の判断材料 |

#### 開発手順

| 文書 | 種類 | 何のために読むか |
| --- | --- | --- |
| [AGENTS.md](../AGENTS.md) | ルール | 作業の開始、変更範囲、ブランチの扱い |
| [template.md](../agents/plans/template.md) | ひな形 | 新しいプランを作るとき |
| [commands.md](../agents/commands.md) | 手順 | 操作別のコマンド、実行環境、前提条件、避ける操作 |
| [agents/README.md](../agents/README.md)、[testing.md](../agents/rules/testing.md)、[rust-port.md](../agents/rules/rust-port.md) | ルール | 作業するときの規則(主にエージェント向け) |
| [codex-handoff.md](../agents/codex-handoff.md)、[brief-template.md](../agents/handoff/brief-template.md) | ルール、ひな形 | Codex CLI の起動・再開と、全ツール共通の実装指示書 |
| [workflow.md](../agents/handoff/workflow.md)、[session-template.md](../agents/handoff/session-template.md) | 手順 | 3ツールの分担・開始診断・中断と再開・実装条件・R1〜R4 |
| [subagent-brief.md](../agents/handoff/subagent-brief.md) | ひな形 | 3ツールで共通に使う subagent への依頼書と、改善の記録 |
| [shared-agent-config.md](../agents/records/shared-agent-config.md) | 記録 | subagent の共通設定で実行した検証と未確認の範囲 |

## 4. 主な節目とコミット

コミットは細かく、文書の改訂だけのものが多い。節目に当たるものだけを挙げる。

| 日付 | 節目 | コミット・タグ・記録 |
| --- | --- | --- |
| 2026-10-21 | 計画書、事前登録の初版、評価データの固定、Docker 環境 | `d4d4718`・`f85e5bd`・`d6d7a6d`・`1608426` |
| 2026-10-24〜26 | ROS 非依存のハーネス(`pointlio_offline`、T1〜T14) | `add3cf1`〜`69441d5`。タグ `A-v1` = `3dc49bc` |
| 2026-10-26 | 環境の固定、台帳の開始、判定を J1〜J6 に改訂、状態の定義、数学の L1 とゴールデン出力、A のベースライン | `5c56e25`・`c8b197a`・`42d2bb4`・`46e9769`・`b2ca192`・`06f2c08`・`a5740d2` |
| 2026-10-30 | B: BL-008・009・010 を修正。数学の (a, r) を登録 | `10f0931`・`aa219a5`・`fff663e`・`efc461e` |
| 2026-10-31 | 照合器と注入による確認。数学のプランを承認。B: BL-011 を修正してゴールデン出力を再生成。C: 数学を実装 | `0ed3d08`・`b1ba605`・`4558dea`・`88b1c83`・`30e5d51` |
| 2026-11-01 | C: 数学の範囲を完了。B: BL-007・BL-012・BL-001 を修正。トレースの仕様を v1→v6 に改訂して承認し、B への実装のプランを承認 | `a5e458d`・`80d49a1`・`86911cb`・`e7da791`・`d8290e9`・`3747389`・`40f505d` |
| 2026-11-03〜18 | B: トレースの実装の手順0〜6(S7 まで) | `0c36973`〜`5cbb617` |
| 2026-11-18〜27 | B: BL-006・015・018・029・031 を修正。トレースの実装の手順7(S9・S8) | `fe28e4d`・`c4db749`・`0fa1cfa`・`87ae426`・`4187b0a`・`e1864f1` |
| 2026-11-29〜30 | B のトレース実装の手順8(J2 の照合器と開発用2本の自己整合の確認) | `3ea41b9`・`49f41ba` |
| 2026-11-30 | B のトレース実装の手順9(BL-017 の停止、契約テスト、J5 のトレース検査) | [修正と再レビューの記録](../agents/records/trace-b.md#手順9の修正と再レビュー2026-11-30) |
| 2026-11-30 | B のトレース実装の手順10(再実行ツールの土台と S1a・S1b) | `3231ab6`・[レビュー記録](../agents/records/trace-b.md#手順10の実装とレビュー2026-11-30) |
| 2026-11-30 | B のトレース実装の手順11(S2a〜S3c の再実行) | [独立再レビューの記録](../agents/records/trace-b.md#手順11の独立再レビュー2026-11-30) |
| 2026-12-01〜09 | B のトレース実装の手順12〜17完了(S0〜S9 再実行、J1〜J5 照合・注入、最終検証・回帰確認) | `e3c2c4b`・`5f1f9a0`・`c78bfe1`・`bf8afe6`・[手順17の実施記録](../agents/records/trace-b.md#手順17の最終検証と回帰確認2026-12-09) |
| 2026-12-28 | フェーズ0終了ゲート通過(ハーネス差分レビュー、T1・T3・T4・T11・T13(+ T10・T12 未確認分岐)注入確認、監査の要判断 4 件確定、BL-034 起票)。フェーズ1 TSan(BL-002 再現)・ROS 経路 ASan+UBSan・`cppcheck`/`clang-tidy`。B: BL-002 を修正(`96dfdb4`、ROS 経路 TSan で Point-LIO 内データ競合 0 件(`avia` 130・`ouster` 101 姿勢、全フレーム未到達。BL-034・外部ライブラリ除く))。前処理: `(a, r)` 登録(`d2471f1`)、`golden/preprocess/` 正式書き出しと本注入確認(`f196e5e`)、台帳5件確定、着手ゲート通過。C: 前処理(`pointlio-preprocess`)を実装(`4b77f1e`) | `f215db7`・[harness-injection-validation.md](harness-injection-validation.md)、[2026-12-28-phase0-exit.md](gates/2026-12-28-phase0-exit.md)、`ba79af3`・[phase1-static-and-sanitizer-validation.md](phase1-static-and-sanitizer-validation.md)、`96dfdb4`、`d2471f1`、`f196e5e`・[2026-12-22-preprocess-start.md](gates/2026-12-22-preprocess-start.md)、`4b77f1e` |
| 2026-12-29 | C: 前処理(`pointlio-preprocess`)の完了ゲート通過(独立レビュー必須 0 件・文書監査 J1〜J8・N1〜N12 反映)。事前登録の実行機 CPU 比較境界・表記を更新(`e4592ca`)、台帳 BL-005 を `分類済み` 統一・BL-024 の C 停止方針を反映。iVox: 独立レビュー・文書監査・R3 再レビューと L1/L2 補強(`f9870b3`)、`(a, r)` 登録(`51b61c2`)、`golden/ivox/` 正式書き出しと本注入確認(`e62e05e`)、台帳 BL-021・BL-026 確定、着手ゲート通過・プラン承認 | `e4592ca`・[2026-12-28-preprocess-complete.md](gates/2026-12-28-preprocess-complete.md)、`f9870b3`・`51b61c2`・`e62e05e`・[2026-12-29-ivox-start.md](gates/2026-12-29-ivox-start.md) |
| 2026-12-29 | C: iVox(`pointlio-ivox`)を実装し、完了ゲート通過。文書監査 J1〜J2・N1〜N23 の対応を確定 | [2026-12-29-ivox-complete.md](gates/2026-12-29-ivox-complete.md)・[実施記録](../agents/records/ivox.md) |
| 2026-12-29 | B: BL-014・BL-016 の修正と開発用 2 本での回帰。推定器の比較基準と部品ゴールデン 8 件を登録し、着手ゲート通過。A の RPE 1 s と性能予備計測、PLIN の IMU 摂動を検証 | `df40b8a`・`1c489a1`・`818a607`・`19532a8`・`8d161e5`、[着手ゲート](gates/2026-12-29-estimator-start.md)、[実施記録](../agents/records/estimator.md)、[A のベースライン](history/a-baseline.md) |
| 2026-12-31 | C: 推定器の完了ゲート通過。B 変種間の1ステップ測定は持ち越し | [完了ゲート](gates/2026-12-31-estimator-complete.md)・[実施記録](../agents/records/estimator.md) |
| 2026-12-31 | イベントループ着手ゲート通過と S9 比較法の承認 | `04e154e`・[着手ゲート](gates/2026-12-31-event-loop-start.md) |
| 2026-12-31 | C: イベントループの完了ゲート通過。全5範囲の移植完了 | [完了ゲート](gates/2026-12-31-event-loop-complete.md)・[実施記録](../agents/records/event-loop.md) |
| 2026-12-31 | B のタグ確定・フェーズ2完了 | `B-v1`(`9d4fa41`)・[判定記録](gates/2026-12-31-b-tag.md) |
| 2026-12-31 | V4 の説明を訂正し、B 変種測定と C の開発用 L3 検証、停止の根拠を記録 | `f1178c7`・`b24a331` |
| 2026-12-31 | 変種間の規則改訂と再開、S3b の既判定維持、推定器の再判定、C 完成を承認 | `8636086`・[判定記録](gates/2026-12-31-c-complete.md#8-判定) |
| 2026-12-31 | C の基準を固定し、最終評価用 PLIN を生成 | `C-v1`・[評価準備](phase4.md) |
| 2026-12-31 | フェーズ4の性能測定条件を改訂 | [第8回改訂](metrics-preregistration.md#改訂履歴) |
| 2026-12-31 | 開発用2本の正式性能計測 | `08ddb43`・[結果](../agents/records/phase4-variable-clock.md#開発用2本の正式性能計測) |
| 2026-12-31 | 9本の正式外部検証 | ランチャー `5e38860`・[結果](phase4-external.md) |
| 2026-12-31 | 総合比較・摂動・区間別計測と D 設計草案 | [総合比較](phase4-comparison.md)・[設計](../agents/plans/d-event-loop.md) |
| 2026-12-31 | フェーズ4完了・D設計承認 | [判定](gates/2026-12-31-phase4.md) |
| 2026-12-31 | 16点以下のセルの選択方式を確定し11本の C→D 正式比較を実施 | D `bd90fd9`・計測手順 `36c1e81`・[結果](phase5-comparison.md) |
| 2026-12-31 | D の共通摂動・容量検証 | `560936c`・[結果](phase5-comparison.md#共通摂動と安全性) |
| 2027-01-01 | フェーズ5通過、台帳の保留範囲を確定、比較検証を総括 | [判定](gates/2026-12-31-phase5.md)・[総括](verification-summary.md) |

## 5. 更新・点検・ゲートの手順

### 1つの事実は1か所に書く

ほかの場所にはリンクだけを置き、同じ事実を写さない。写すと、元を直したときに写しが古くなる。

| 事実 | 書く場所 |
| --- | --- |
| 範囲別の比較法と許容誤差 | [事前登録](metrics-preregistration.md)の付録 |
| 範囲ごとの状態 | 1節の「移植の範囲ごと」表 |
| フェーズの定義・完了条件 | 計画書の「フェーズ」 |
| フェーズの状態 | 1節の「フェーズごとの進捗」表 |
| 各文書の状態(草案・承認済み・版) | その文書の状態行(仕様書に実装の進捗は写さず、1節へリンクする) |
| バグの内容と決定 | 台帳 |
| 方針の決定 | 計画書の決定事項 |
| ゲートの判定 | ゲート記録の8節(方針を変える判定は、中身を計画書の決定事項に書き、8節からリンクする) |
| 実装で決めたこと・次の手順への引き継ぎ・完了時の未検証の範囲 | その作業のプラン(完了時に持ち越しを完了時の節へ集約する) |
| 手順ごとの実施記録(途中の未検証の事項を含む) | agents/records/ の実施記録 |
| 3ツールで共通の subagent の役割指示と登録用の説明 | `.claude/agents/<役割>.md` の本文と YAML ヘッダーの `description` |
| subagent への依頼書、ツール別の起動・後始末、依頼ログの記録方法 | [subagent-brief.md](../agents/handoff/subagent-brief.md) |
| 文書監査の対象と手順 | この節の「文書の監査」 |

ゲート記録は判定の時点の写しで、判定の後は書き換えないので、写しを含んでよい。

以前の進捗の詳細(フェーズ0の各項目の記録など)は、`3d68736` の docs/README.md の付録にある。

### 日々の更新

- 範囲の条件・系統・フェーズの状態が変わる作業を終えたら、同じコミットでこの文書の1〜2節と「最終更新」を直す。進捗の更新だけのコミットは作らない
- 新しい文書を足したら、3節の一覧に種類と読む目的を足す(状態は書かない)。関係が変わるなら図も直す
- 節目に当たるコミットをしたら4節に足す
- 文書変更時はコミット時に検査する。hook が無効なら直前に手動で実行する(下)

### 検査スクリプト

`python3 -B tests/docs/check_docs.py`(リポジトリ直下、ホストの `python3`)。終了0で指摘なし、1で指摘あり、2で前提のファイル(この文書・台帳・事前登録)がない。検査の契約テストは `python3 -B tests/docs/test_check_docs.py`(各検査を誤りの注入で落とす)。

| 検査 | 内容 |
| --- | --- |
| D1 | 相対リンクの先のファイルが存在する(見出しへのアンカーは見ない) |
| D2 | バッククォートで囲んだ16進の語が、このリポジトリのコミットである(ROS の md5 と、スクリプトに列挙した外部のハッシュを除く) |
| D3 | 直下の README.md と docs/・agents/・golden/ の文書がこの文書からリンクされている(未追跡の文書も対象。この文書自身と AGENTS.md は一覧リンクの検査から除く) |
| D4 | この文書の「台帳N件(…)」が台帳の件数・状態と合う |
| D5 | 事前登録の状態行の改訂回数が、改訂履歴と合う |
| D6 | チェックの入った項目に、根拠(コミットか文書へのリンク)がある |
| D7 | ゲート表に曖昧な `同上` がなく、表の判定ラベル(通過・終了・判定待ち)とゲート文書の状態行・プレースホルダ(`【…】`)が合う |
| D8 | この文書の `最終更新` が、4節の節目表とリンクされたゲートファイル名の日付より古くない |
| D9 | `docs/` の文書の状態行が「実装中」なのに、同じ行のリンク先プランが「完了」になっていない |
| D10 | 台帳の状態・分類案が定義された値であり、`分類済み`・`再現済み` に決定が書かれ、`仮説` に `B で直す` が入っていない |

`.githooks/pre-commit` は README.md・AGENTS.md・docs/・agents/・golden/ の Markdown の変更（削除含む）をステージしたコミットで `check_docs.py` を自動実行する(有効化: `git config core.hooksPath .githooks`)。また、未マージブランチ・長期下書きゲート・滞留仮説の棚卸しには `python3 -B tests/docs/check_workspace.py`(契約テスト `tests/docs/test_check_workspace.py`)を使う。

内容が正しいか(実績どおりか、見通しが妥当か)は検査しない。そこはゲートで人が見る。

### ゲートの手順

1. [ひな形](gates/template.md)をコピーし、`docs/gates/<日付>-<ゲート名の英語の略称>.md`(例 `phase0-exit`。同時に開いたゲートは1つの記録にまとめてよい)として下書きし、1節のゲートの表の記録の欄に「(判定待ち)」としてリンクを足す(足すまで検査 D3 が指摘する)
2. 検査スクリプト(`python3 -B tests/docs/check_docs.py` と `python3 -B tests/docs/test_check_docs.py`。必要に応じて `check_workspace.py`)の結果を貼る
3. 判定の基準(計画書の完了条件・終了条件)を1つずつ、根拠つきで「満たす/満たさない/判断が要る」に分ける
4. 実績(前回のゲートから終わったもの)、見通し(残り・リスク。開始日・期限・期間の目安は管理しない)、判断待ちの一覧、台帳の滞留(仮説のままの日数)、持ち越した未検証事項を書く
5. 文脈を持たない subagent(別セッション。役割は reviewer、依頼書は [subagent-brief.md](../agents/handoff/subagent-brief.md))に、下書きと関係する文書だけを渡してレビューさせ、指摘と対応をゲート記録の7節に残す。あわせて下の「文書の監査」を行い、指摘と対応を同じ7節に併記する
6. 人が判定し、ゲート文書の状態行(`下書き` → `判定済み(<日付>)`)と判定(8節)・日付を記録に書く。同じコミットで、この文書の1節(フェーズの表・範囲の表・ゲートの表)・2節(次の作業・人の判断を待っているもの)・「最終更新」・4節、および該当するプランの `状態:` 行(方針変更があれば計画書の決定事項も)を直す

### 軽い点検

ゲートが7日開かなかったときに行う。記録は作らず、指摘があればこの文書か台帳を直す。

- 検査スクリプトを走らせる
- 2節の「人の判断を待っているもの」と、台帳の仮説の滞留を見直す
- 最終更新の日付が7日より古ければ、1節を実態に合わせる
- 下の「文書の監査」を行う

### 文書の監査

Claude Code・Codex・Antigravity のいずれかの `doc-auditor`([共通の定義](../.claude/agents/doc-auditor.md))に、観点を分けた3つの依頼を並列に出す。依頼書は [subagent-brief.md](../agents/handoff/subagent-brief.md) の形にする。

| 依頼 | 観点 |
| --- | --- |
| 事実との一致 | コードとの一致、検証状態、危険な操作 |
| 文書どうし | 文章どうしの一致、正本の一元化、重複・無駄、課題のライフサイクル、鮮度 |
| 読み手 | 手順の漏れ、読者と置き場所、表記 |

1. 監査は指摘を出すだけで、文書を直さない
2. 依頼元が3つの結果の重複をまとめ、通し番号(要判断は J、要判断でないものは N)と推奨案を付けて人に示す。人が、直す指摘を番号で選ぶ
3. 選ばれた指摘のうち「要判断でない」ものは依頼元が直す。「要判断」のものは人が決めてから直す
4. 直したら検査スクリプトを走らせ、人の承認を得てコミットする

監査の対象の既定は、前回の監査から変わった文書(初回は AGENTS.md・この文書・agents/ の手順とルール)。共通の subagent 設定を監査するときは、[設定の配置](../agents/README.md#3ツールの-subagent)にある3ツールの登録と共通の役割本文も読む。

表記の規則は前もって作らない。同じ揺れが2回以上指摘されたら、規則にするかを人が決める([ルールを足す条件](../agents/README.md)と同じ)。
