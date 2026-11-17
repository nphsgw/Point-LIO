#!/usr/bin/env bash
# subagent が使い終えた worktree(.claude/worktrees/agent-<id>)とそのブランチを消す。
#
# 呼び方:
#   - SubagentStop フックから(標準入力に JSON。agent_id を使う)
#   - 手で: .claude/hooks/remove-agent-worktree.sh <agent_id>
#
# 消すのは、次をすべて満たすときだけ。満たさなければ残して理由を出す。
#   - 未コミットの変更も追跡外のファイルもない
#   - HEAD とブランチの先端のコミットが、ほかの参照(ブランチ・タグ・リモート)から辿れる
# 結果は出力先(依頼書の「出力先」)に書く約束なので、worktree 自体は残す理由がない。
set -u

wait_sec=${REMOVE_AGENT_WORKTREE_WAIT:-0}

if [ $# -ge 1 ]; then
  agent_id=$1
else
  agent_id=$(jq -r '.agent_id // empty' 2>/dev/null)
fi
[ -n "${agent_id:-}" ] || exit 0
case $agent_id in *[!A-Za-z0-9_-]*) exit 0 ;; esac

repo=$(dirname "$(git -C "$(dirname "$0")" rev-parse --path-format=absolute --git-common-dir)")
wt="$repo/.claude/worktrees/agent-$agent_id"
branch="worktree-agent-$agent_id"
[ -d "$wt" ] || exit 0

# Claude Code が subagent の後始末を終えるのを待つ(フックは subagent が終わる直前に呼ばれる)
sleep "$wait_sec"
[ -d "$wt" ] || exit 0

say() { printf '{"systemMessage": "%s"}\n' "$1"; }

if [ -n "$(git -C "$wt" status --porcelain --untracked-files=all 2>/dev/null)" ]; then
  say "worktree を残しました(未コミットの変更あり): $wt"
  exit 0
fi

reachable_elsewhere() {
  git -C "$repo" for-each-ref --contains "$1" --format='%(refname)' \
    | grep -vqx "refs/heads/$branch" 2>/dev/null
}
head=$(git -C "$wt" rev-parse HEAD)
if ! reachable_elsewhere "$head"; then
  say "worktree を残しました(HEAD $head がほかの参照から辿れない): $wt"
  exit 0
fi
if git -C "$repo" rev-parse --verify -q "refs/heads/$branch" >/dev/null; then
  tip=$(git -C "$repo" rev-parse "refs/heads/$branch")
  if ! reachable_elsewhere "$tip"; then
    say "worktree を残しました(ブランチ $branch の先端がほかの参照から辿れない): $wt"
    exit 0
  fi
fi

if git -C "$repo" worktree remove "$wt"; then
  git -C "$repo" rev-parse --verify -q "refs/heads/$branch" >/dev/null \
    && git -C "$repo" branch -D -q "$branch"
  say "worktree を消しました: agent-$agent_id"
else
  say "worktree を消せませんでした: $wt"
fi
exit 0
