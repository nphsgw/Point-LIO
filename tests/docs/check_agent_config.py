"""Check three sets of role registrations against the common instructions."""
from pathlib import Path
import tomllib

ROOT = Path(__file__).resolve().parents[2]


def check(root=ROOT):
    errors = []
    roles = {'locator', 'investigator', 'verifier', 'reviewer', 'doc-auditor'}
    if (root/'CLAUDE.md').resolve() != root/'AGENTS.md' or not (root/'AGENTS.md').is_file():
        errors.append('CLAUDE.md')
    for folder, ext in [('.claude', 'md'), ('.codex', 'toml'), ('.agents', 'md')]:
        if {p.stem for p in (root/folder/'agents').glob('*.'+ext)} != roles:
            errors.append(folder)
    if errors:
        return errors
    for role in sorted(roles):
        source = f'.claude/agents/{role}.md'
        header, body = (root/source).read_text().split('---', 2)[1:]
        codex = tomllib.loads((root/f'.codex/agents/{role}.toml').read_text())
        other, prompt = (root/f'.agents/agents/{role}.md').read_text().split('---', 2)[1:]
        for key in ['name', 'description']:
            expected = f'{key}: {codex[key]}'
            if expected not in header.splitlines() or expected not in other.splitlines():
                errors.append(role+' '+key)
        if codex['name'] != role or not body.strip():
            errors.append(role)
        for instructions in [prompt, codex['developer_instructions']]:
            if source not in instructions or 'AGENTS.md' not in instructions:
                errors.append(role+' instructions')
    return errors


if __name__ == '__main__':
    problems = check()
    print('agent configuration:', problems or 'OK')
    raise SystemExit(int(bool(problems)))
