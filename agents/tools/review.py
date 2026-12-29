"""Create an isolated review brief without implementation history."""
import argparse
from pathlib import Path
import subprocess
from session_start import ROOT, git, snapshot


def create(base, dest, criteria, focus):
    if dest.resolve() == ROOT or ROOT in dest.resolve().parents:
        raise ValueError('external directory required')
    before = snapshot()
    base = git('rev-parse', '--verify', '--end-of-options', base+'^{commit}')
    opts = ['git', 'diff', '--no-ext-diff', '--no-textconv', '--binary']
    patch = subprocess.check_output(opts+[base, '--'], cwd=ROOT)
    for name in git('ls-files', '--others', '--exclude-standard', '-z').split('\0'):
        if name:
            result = subprocess.run(opts+['--no-index', '--', '/dev/null', name],
                                    cwd=ROOT, stdout=subprocess.PIPE)
            if result.returncode != 1:
                raise ValueError(name)
            patch += result.stdout
    if not patch or snapshot() != before:
        raise ValueError('empty or unstable diff')
    dest.mkdir(mode=0o700)
    (dest/'changes.patch').write_bytes(patch)
    (dest/'brief.md').write_text(f"""役割: reviewer
目的: {focus} の観点で差分が基準を満たすか調べる。
コミット: {base} に changes.patch を適用した状態の行番号
基準: {criteria}
読む範囲: 固定差分、基点の該当コード、基準の指定範囲
読まない: 実施記録、コミットメッセージ、実装指示書、報告、引き継ぎ、過去のレビュー
実行してよいもの: 基点の git show と読み取りのみ
出力先: {dest.resolve()}/review.md
止まる条件: 基準が曖昧、必要な差分がない
返答: 15行以内で結論、必須・推奨・軽微の件数、報告先、範囲外の読み取り、未確認事項
""")


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('base')
    parser.add_argument('destination', type=Path)
    parser.add_argument('criteria')
    parser.add_argument('focus')
    args = parser.parse_args()
    create(args.base, args.destination, args.criteria, args.focus)
