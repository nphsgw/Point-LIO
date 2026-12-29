#!/usr/bin/env python3
"""Read-only workspace and branch drift checker for Point-LIO.

Reports:
  - Unmerged local branches ahead of base (highlighting docs/README.md / .gitignore touches)
  - Already-merged local branches that can be cleaned up (INFO)
  - Uncommitted working tree changes (highlighting docs/README.md / docs/gates/* / .gitignore)
  - Open / pending gate records (状態: 下書き / 判定待ち) with age in days
  - Completed phase checklists without a finalized exit gate in docs/README.md
  - Stale ledger hypotheses (仮説) older than --stale-days
"""
import argparse
from datetime import date
from pathlib import Path
import re
import subprocess
import sys

HUB = "docs/README.md"
LEDGER = "docs/bug-ledger.md"
PROTECTED_BRANCHES = {"master", "point-lio-with-grid-map"}
DATE_RE = re.compile(r"(\d{4}-\d{2}-\d{2})")
STATUS_RE = re.compile(r"^状態:\s*(.*)$")


def git(root, *args):
    return subprocess.run(["git", "-C", str(root), *args],
                          capture_output=True, text=True, check=True).stdout


def check_branches(root, base, warnings, infos):
    refs = git(root, "for-each-ref", "--format=%(refname:short)", "refs/heads").splitlines()
    for br in sorted(refs):
        if br == base or br in PROTECTED_BRANCHES:
            continue
        counts = git(root, "rev-list", "--left-right", "--count", f"{base}...{br}").split()
        behind, ahead = int(counts[0]), int(counts[1])
        if ahead > 0:
            changed = git(root, "diff", "--name-only", f"{base}...{br}").splitlines()
            hot = [p for p in changed if p in ("docs/README.md", ".gitignore")]
            extra = f" [touches: {', '.join(hot)}]" if hot else ""
            warnings.append(f"unmerged branch '{br}': ahead={ahead} behind={behind} vs {base}{extra}")
        else:
            infos.append(f"merged branch '{br}': ahead=0 behind={behind} vs {base} (safe to delete)")


def check_worktree(root, warnings):
    status = [l for l in git(root, "status", "--porcelain").splitlines() if l.strip()]
    if not status:
        return
    hot = []
    for line in status:
        path = line[3:].split(" -> ")[-1].strip()
        if path in ("docs/README.md", ".gitignore") or path.startswith("docs/gates/"):
            hot.append(path)
    extra = f" [includes: {', '.join(sorted(set(hot)))}]" if hot else ""
    warnings.append(f"working tree has {len(status)} uncommitted path(s){extra}")


def check_open_gates(root, today, warnings):
    gates_dir = root / "docs" / "gates"
    if not gates_dir.is_dir():
        return
    for p in sorted(gates_dir.glob("*.md")):
        if p.name == "template.md":
            continue
        status = ""
        for line in p.read_text(encoding="utf-8").splitlines():
            m = STATUS_RE.match(line)
            if m:
                status = m.group(1).strip()
                break
        if "下書き" in status or "判定待ち" in status:
            m = DATE_RE.search(p.name)
            age_str = ""
            if m:
                d = date.fromisoformat(m.group(1))
                age_str = f" ({(today - d).days}d old)"
            warnings.append(f"open gate docs/gates/{p.name}: 状態='{status}'{age_str}")


def check_phase_exit_gates(root, warnings):
    hub = root / HUB
    if not hub.is_file():
        return
    lines = hub.read_text(encoding="utf-8").splitlines()
    # Check Phase 0 status from either the unified phase table or the legacy **フェーズ0** checklist
    p0_done = False
    in_p0 = False
    p0_boxes = []
    for line in lines:
        if line.startswith("|") and "フェーズ0" in line.split("|")[1] and not line.startswith("| フェーズ0の終了 |"):
            cells = [c.strip() for c in line.strip().strip("|").split("|")]
            if len(cells) >= 5 and (cells[4].startswith("**終了**") or cells[4].startswith("**完了**")):
                p0_done = True
        if line.startswith("**フェーズ0**"):
            in_p0 = True
            continue
        if in_p0 and line.startswith("**"):
            break
        if in_p0 and re.match(r"^\s*- \[[ xX]\] ", line) and "完了条件の外" not in line:
            p0_boxes.append(line.lstrip().startswith(("- [x]", "- [X]")))
    if p0_boxes and all(p0_boxes):
        p0_done = True
    if p0_done:
        gate_ok = False
        for line in lines:
            if line.startswith("| フェーズ0の終了 |"):
                if "通過" in line or "終了" in line.split("|")[4]:
                    gate_ok = True
                break
        if not gate_ok:
            warnings.append("Phase 0 is marked done/complete, but フェーズ0の終了 gate is not finalized")


def check_stale_hypotheses(root, today, stale_days, warnings, infos):
    ledger = root / LEDGER
    if not ledger.is_file():
        return
    stale = []
    total_hyp = 0
    for line in ledger.read_text(encoding="utf-8").splitlines():
        if not re.match(r"^\| BL-\d+ \| 仮説 \|", line):
            continue
        total_hyp += 1
        dates = [date.fromisoformat(d) for d in DATE_RE.findall(line)]
        if not dates:
            continue
        age = (today - min(dates)).days
        if age >= stale_days:
            bl_id = line.split("|")[1].strip()
            stale.append((age, bl_id))
    if stale:
        oldest = max(a for a, _ in stale)
        warnings.append(
            f"ledger has {len(stale)}/{total_hyp} stale 仮説 (>= {stale_days}d, oldest={oldest}d)"
        )
    elif total_hyp:
        infos.append(f"ledger has {total_hyp} 仮説 (all < {stale_days}d old)")


def run(root, base="dev", stale_days=30, today=None):
    if today is None:
        today = date.today()
    warnings, infos = [], []
    check_branches(root, base, warnings, infos)
    check_worktree(root, warnings)
    check_open_gates(root, today, warnings)
    check_phase_exit_gates(root, warnings)
    check_stale_hypotheses(root, today, stale_days, warnings, infos)
    return warnings, infos


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--root", type=Path, default=Path(__file__).resolve().parents[2])
    parser.add_argument("--base", default="dev")
    parser.add_argument("--stale-days", type=int, default=30)
    parser.add_argument("--today", type=date.fromisoformat, default=None)
    parser.add_argument("--strict", action="store_true", help="exit 1 if any warning is emitted")
    args = parser.parse_args()
    root = args.root.resolve()
    warnings, infos = run(root, base=args.base, stale_days=args.stale_days, today=args.today)
    for w in warnings:
        print(f"WARN: {w}")
    for info in infos:
        print(f"INFO: {info}")
    print(f"warnings={len(warnings)} infos={len(infos)}")
    return 1 if (args.strict and warnings) else 0


if __name__ == "__main__":
    sys.exit(main())
