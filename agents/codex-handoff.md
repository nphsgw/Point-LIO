# Codex CLI による実装の依頼

対象条件・担当・R1〜R4 は[共通手順](handoff/workflow.md)を使う。旧1節の対象表は[実装を依頼できる条件](handoff/workflow.md#実装を依頼できる条件)に移した。

依頼元が Bash で次を実行する。出力先はリポジトリ外で、依頼ごとに新しい名前を使う。

```bash
agents/handoff/run_codex.sh new <指示書> <スクラッチパッド>/<名前>
```

出力は `<名前>.report.json`(Codex の報告。形式は [report.schema.json](handoff/report.schema.json))、`<名前>.events.jsonl`(Codex が実際に走らせたコマンドと終了コード)、`<名前>.session`(セッション ID)。差し戻しは同じセッションを再開する。

```bash
agents/handoff/run_codex.sh resume "$(cat <スクラッチパッド>/<前の名前>.session)" <修正の指示書> <スクラッチパッド>/<新しい名前>
```

### Docker を使えるようにする設定

`run_codex.sh` は Codex を `workspace-write` のサンドボックスで起動し、`sandbox_workspace_write.network_access=true` を付ける。これがないと、Docker のクライアントが `/var/run/docker.sock` に接続できない(`permission denied`)。2026-11-01 に、`docker version`(29.9.2)と `rust/run.sh fmt --all -- --check` が新規と再開の両方で終了0になることを確かめた。

この設定で Codex に渡る権限:

- ネットワークに出られる
- Docker のデーモンを通じて、ホストのどこでも読み書きできるコンテナを起動できる。サンドボックスの書き込みの制限(作業ディレクトリと `/tmp` だけ)は、Docker 経由では効かない

したがって、リポジトリの外を変えないことは、指示書の禁止事項と R1 の確認で守る。R1 の `git` の確認はリポジトリの中だけを見るので、評価データ(bag と入力ファイル)は R1 で SHA256 を照合する。ほかのリポジトリの外への書き込みは検出できない。

モデルは `~/.codex/config.toml` の既定に従う(`CODEX_MODEL` で替えられる)。古い CLI は新しいモデルを拒む: 0.157.1 では `gpt-6.1-sol` が 400 `model_not_found` になり、0.166.0 では通った(2026-11-01)。拒まれたら、まず `codex update` を試す。
