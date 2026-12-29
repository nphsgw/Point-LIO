"""Check registrations or refresh the two adapters from Claude role headers."""
import argparse
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
ROLES = {'locator', 'investigator', 'verifier', 'reviewer', 'doc-auditor'}


def registrations(role, description):
    prompt = (f'最初に AGENTS.md と .claude/agents/{role}.md を読み、'
              '後者の YAML ヘッダーの後の本文に従う。この2ファイルは読む範囲に含める。')
    yield f'.agents/agents/{role}.md', (
        f'---\nname: {role}\ndescription: {description}\n---\n\n{prompt}\n')
    fields = dict(name=role, description=description, developer_instructions=prompt)
    yield f'.codex/agents/{role}.toml', ''.join(
        f'{key} = {json.dumps(value, ensure_ascii=False)}\n' for key, value in fields.items())


def check(root=ROOT, sync=False):
    errors = []
    if (root/'CLAUDE.md').resolve() != root/'AGENTS.md' or not (root/'AGENTS.md').is_file():
        errors.append('CLAUDE.md')
    for source in sorted((root/'.claude/agents').glob('*.md')):
        role = source.stem
        header, _, body = source.read_text().removeprefix('---\n').partition('\n---\n')
        descriptions = [s.removeprefix('description: ') for s in header.splitlines()
                        if s.startswith('description: ')]
        if (role not in ROLES or f'name: {role}' not in header.splitlines()
                or len(descriptions) != 1 or not descriptions[0].strip() or not body.strip()):
            errors.append(str(source))
            continue
        for path, expected in registrations(role, descriptions[0]):
            dest = root/path
            if dest.is_file() and dest.read_text() == expected:
                continue
            if sync and not dest.is_symlink() and dest.resolve().is_relative_to(root.resolve()):
                dest.parent.mkdir(parents=True, exist_ok=True)
                dest.write_text(expected)
            else:
                errors.append(path)
    for folder, ext in [('.claude', 'md'), ('.codex', 'toml'), ('.agents', 'md')]:
        if {p.stem for p in (root/folder/'agents').glob('*.'+ext)} != ROLES:
            errors.append(folder)
    return errors


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sync', action='store_true', help='rewrite generated role registrations')
    problems = check(sync=parser.parse_args().sync)
    print('agent configuration:', problems or 'OK')
    raise SystemExit(int(bool(problems)))
