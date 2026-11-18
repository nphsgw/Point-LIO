# subagent への依頼書のひな形

状態: 草案(2026-11-18 改訂)

Claude Code が subagent(`.claude/agents/` の reviewer・verifier・investigator・locator・doc-auditor)に作業を頼むときの依頼書。少ない文脈で的を外さないように、事実は写さずにリンクと行の範囲で渡し、返答を短く決めた形にする。Codex への実装の依頼は[指示書](brief-template.md)を使う。

## 書き方

- 30行以内を目安にする。問いは1つ。観点が2つあれば subagent を2つに分ける(doc-auditor は例外で、[文書の監査](../../docs/README.md)の組み分けどおりに1つの依頼へまとめる)
- 文書の中身を写さない。基準と範囲は「ファイル:行」とコミットで示す(並列の作業で行がずれないように)
- 役割の定義(`.claude/agents/<役割>.md`)に書いた規則は繰り返さない
- 出力先は subagent ごとに別のディレクトリにする(Claude Code のスクラッチパッドの下か、`~/data/slamrun-runs` の下の新しいディレクトリ)。出力先のファイルは Write か、実行したコマンドの出力のリダイレクトで書かせる(worktree で隔離した subagent が Bash の heredoc で worktree の外へ書こうとすると、隔離の検査に拒まれる。2026-11-17 に確認)
- worktree で隔離した subagent(investigator)には、詳細の報告のファイル(`report.md` など)を書かせない。2026-11-18 に、隔離した investigator 3つがいずれも、出力先の `report.md` への Write を「サブエージェントの報告ファイル」として拒まれた。試したソース・スクリプト・実行のログは同じ出力先に置けた。報告は返答に書かせ、Claude Code が返答とログから出力先に `report.md` を書き起こし、書き起こしたことを冒頭に書く。隔離しない reviewer の `review.md` は Write で書けた(2026-11-18、6回)
- リポジトリの中のファイルを試しに変える subagent(investigator)だけを worktree で隔離して起動する。verifier は出力先にだけ書くので隔離しない。fork は使わない
- worktree は今のブランチではなく、上流の既定のブランチ(`origin/HEAD`)から作られる。investigator には、最初に worktree で `git checkout --detach <コミット>` をして `git rev-parse HEAD` を返答に書かせる。コミットしていない変更は worktree に入らないので、要るなら先にコミットするか、出力先へ写して渡す
- 使い終えた worktree は、subagent が終わると [.claude/hooks/remove-agent-worktree.sh](../../.claude/hooks/remove-agent-worktree.sh) が消す(`SubagentStop` フック。設定は `.claude/settings.json`)。未コミットの変更か、ほかの参照から辿れないコミットがあれば残して知らせる。残すべきものは worktree ではなく出力先に書かせる。残ったものは手で `.claude/hooks/remove-agent-worktree.sh <agent_id>` を実行して消す
- CLAUDE.md は subagent にも読み込まれる(2026-11-17 に確認)。主要コマンドの表やブランチの規則は依頼書に写さない
- 同時に走らせるのは3〜4本まで。Docker のビルドを含むものは2〜3本まで。性能の計測は単独で走らせる

## ひな形

```
役割: 【reviewer | verifier | investigator | locator | doc-auditor】
目的: 【答える問いを1文で】
観点: 【doc-auditor だけ。役割の定義の表から選ぶ。ほかの役割は行ごと消す】
コミット: 【`dev` などのコミット。行番号はこのコミットのもの】
基準: 【判定に使う文書と節。リンクだけ】
読む範囲: 【ファイル:行の範囲】
読まない: 【reviewer なら実施記録(`agents/records/`)・コミットメッセージ・作業の経緯。なければ「—」】
実行してよいもの: 【コマンドと期待(終了コードなど)。verifier は、落ちたときにやり直してよいか(既定はやり直さない)。ゴールデン出力の `write`、評価データの作成・変更、取り消せない操作は入れない(人の承認があっても subagent には頼まない)。なければ「—」】
出力先: 【新しいディレクトリ。locator は「なし」。investigator は「ソース・スクリプト・ログを置く。report.md は書かない(詳細は返答に書く)」と添える】
止まる条件: 【基準が曖昧で答えが2通りに分かれる、範囲の外を変える必要がある、など】
返答(15行以内。investigator は report.md の代わりになるので25行以内):
  1. 結論(1〜2行。locator は省く)
  2. 表(reviewer: 指摘の件数を重さごとに。verifier: 検査ごとの終了コードと合否。investigator: 試した版ごとの条件・値・終了コードと、実行の条件(コミット、イメージ、ビルドのフラグ)。locator: ファイル:行と引用。doc-auditor: 観点ごとの件数を要判断/要判断でないに分けて)
  3. 出力先のファイルのパス(locator は省く。investigator は worktree の HEAD も)
  4. 読む範囲の外を読んだもの(ファイルと理由)。なければ「なし」
  5. 未確認の事項(investigator は起票候補も)
```

## 改善の記録

依頼ごとに、Claude Code が `~/data/slamrun-runs/dispatch-log.tsv`(セッションをまたいで残すため、スクラッチパッドには置かない)に1行足す: 日付、役割、依頼書の行数、所要時間、トークン(取れれば)、範囲の外を読んだか、聞き返し・やり直しの有無。範囲の外の読みややり直しが続く役割は、このひな形か役割の定義を直す。
