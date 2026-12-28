#!/usr/bin/env python3
"""Check consistency between the project documents.

Usage: python3 -B tests/docs/check_docs.py [--root DIR]
Exit 0: no findings, 1: findings (one line each), 2: invalid repository.

Checks (docs/README.md section 5 lists what each one means):
  D1  relative links point to existing files (anchors are not checked)
  D2  backticked hex words are commits of this repository
  D3  every project document is linked from docs/README.md
  D4  ledger counts in docs/README.md match docs/bug-ledger.md
  D5  the preregistration status line matches its revision history
  D6  every checked box gives evidence (a commit or a document link)
  D7  gate table avoids '同上' and matches gate document status/placeholders
  D8  docs/README.md 最終更新 is not older than milestone/gate dates
  D9  spec status lines do not claim 実装中 for a completed plan
  D10 ledger rows use valid states/categories and consistent decision fields
Upstream documents (README.md, Log/, include/) are not checked.
"""
import argparse
from pathlib import Path
import re
import subprocess
import sys

HUB = "docs/README.md"
LEDGER = "docs/bug-ledger.md"
PREREG = "docs/metrics-preregistration.md"
# Hashes of other projects; prefixes of the full hash.
EXTERNAL_HASHES = {
    "b940084d7": "rustc 1.99.0",
    "5f94df478": "cargo 1.99.0",
}
# ROS message definitions are identified by 32-hex md5 sums.
MD5_LENGTH = 32

LINK = re.compile(r"\[[^\]]*\]\(([^)\s]+)\)")
MARKDOWN_LINK = re.compile(r"\[([^\]]*)\]\(([^)\s]+)\)")
HEX = re.compile(r"`([0-9a-f]{7,40})`")
CHECKED = re.compile(r"^\s*- \[[xX]\] ")
LEDGER_ROW = re.compile(r"^\| (BL-\d+) \| ([^|]+?) \|")
LEDGER_SUMMARY = re.compile(r"台帳(\d+)件\(([^)]+)\)")
REVISION = re.compile(r"^- \d{4}-\d{2}-\d{2}\((\d+)回目\)")
STATUS_REVISIONS = re.compile(r"(\d+)回改訂")
STATUS_LINE = re.compile(r"^状態:\s*(.*)$")
LAST_UPDATED = re.compile(r"^最終更新:\s*(\d{4}-\d{2}-\d{2})")
PLACEHOLDER = re.compile(r"【[^】]+】")
DATE_RANGE = re.compile(r"(\d{4}-\d{2})-(\d{2})〜(\d{2})")
ISO_DATE = re.compile(r"(\d{4}-\d{2}-\d{2})")
GATE_FILE_DATE = re.compile(r"gates/(\d{4}-\d{2}-\d{2})-")

VALID_LEDGER_STATES = {"仮説", "再現済み", "分類済み"}
VALID_LEDGER_CATS = {"(a)", "(b)", "(c)"}


def project_documents(root):
    out = subprocess.run(["git", "-C", str(root), "ls-files", "--cached", "--others",
                          "--exclude-standard", "*.md"],
                         capture_output=True, text=True, check=True).stdout.split()
    keep = ("AGENTS.md",)
    prefixes = ("docs/", "agents/", "golden/")
    return sorted(p for p in out if p in keep or p.startswith(prefixes))


def prose_lines(text):
    """Yield (line number, line) outside fenced code blocks."""
    fenced = False
    for number, line in enumerate(text.splitlines(), 1):
        if line.lstrip().startswith("```"):
            fenced = not fenced
            continue
        if not fenced:
            yield number, line


def is_commit(root, word):
    return subprocess.run(["git", "-C", str(root), "cat-file", "-e", word + "^{commit}"],
                          capture_output=True).returncode == 0


def relative_targets(line):
    for target in LINK.findall(line):
        if re.match(r"^[a-z]+:", target) or target.startswith("#"):
            continue
        yield target.split("#", 1)[0]


def split_table_row(line):
    stripped = line.strip()
    if not (stripped.startswith("|") and stripped.endswith("|")):
        return None
    return [c.strip() for c in stripped[1:-1].split("|")]


def check_links(root, path, lines):
    for number, line in lines:
        for target in relative_targets(line):
            if not (root / path).parent.joinpath(target).exists():
                yield f"{path}:{number}: [D1] link target does not exist: {target}"


def check_commits(root, path, lines):
    for number, line in lines:
        for word in HEX.findall(line):
            if len(word) == MD5_LENGTH or any(word.startswith(h) for h in EXTERNAL_HASHES):
                continue
            if not is_commit(root, word):
                yield f"{path}:{number}: [D2] not a commit of this repository: {word}"


def check_checkboxes(root, path, lines):
    for number, line in lines:
        if not CHECKED.match(line):
            continue
        has_commit = any(is_commit(root, w) for w in HEX.findall(line))
        has_document = any(t.endswith(".md") for t in relative_targets(line))
        if not (has_commit or has_document):
            yield f"{path}:{number}: [D6] checked box has no commit or document as evidence"


def check_hub_lists_documents(root, documents):
    hub = root / HUB
    linked = set()
    for _, line in prose_lines(hub.read_text(encoding="utf-8")):
        for target in relative_targets(line):
            linked.add((hub.parent / target).resolve())
    for path in documents:
        if path in (HUB, "AGENTS.md"):
            continue
        if (root / path).resolve() not in linked:
            yield f"{HUB}: [D3] project document is not linked: {path}"


def check_ledger_counts(root):
    counts = {}
    for line in (root / LEDGER).read_text(encoding="utf-8").splitlines():
        match = LEDGER_ROW.match(line)
        if match:
            counts[match.group(2)] = counts.get(match.group(2), 0) + 1
    total = sum(counts.values())
    found = 0
    for number, line in prose_lines((root / HUB).read_text(encoding="utf-8")):
        for match in LEDGER_SUMMARY.finditer(line):
            found += 1
            stated = {}
            for item in match.group(2).split("・"):
                part = re.fullmatch(r"(\D+)(\d+)", item)
                if part:
                    stated[part.group(1)] = int(part.group(2))
            if int(match.group(1)) != total or stated != counts:
                yield (f"{HUB}:{number}: [D4] ledger summary {match.group(0)} does not match "
                       f"{LEDGER}: {total} rows {counts}")
    if found == 0:
        yield f"{HUB}: [D4] no ledger summary of the form 台帳N件(状態M・…) found"


def check_preregistration(root):
    text = (root / PREREG).read_text(encoding="utf-8")
    history = [int(m.group(1)) for line in text.splitlines() if (m := REVISION.match(line))]
    status = [(n, line) for n, line in enumerate(text.splitlines(), 1) if line.startswith("状態:")]
    if not history or len(status) != 1:
        yield f"{PREREG}: [D5] expected one status line and a revision history"
        return
    number, line = status[0]
    stated = STATUS_REVISIONS.search(line)
    if not stated or int(stated.group(1)) != max(history):
        yield (f"{PREREG}:{number}: [D5] status line says "
               f"{stated.group(0) if stated else 'no revision count'}, history has {max(history)}")


def status_value(path):
    for _, line in prose_lines(path.read_text(encoding="utf-8")):
        m = STATUS_LINE.match(line)
        if m:
            return m.group(1).strip()
    return None


def check_gates(root):
    hub_path = root / HUB
    lines = list(prose_lines(hub_path.read_text(encoding="utf-8")))
    in_gates = False
    for number, line in lines:
        if line.startswith("### ゲート"):
            in_gates = True
            continue
        if in_gates and line.startswith("#"):
            break
        if not in_gates:
            continue
        cells = split_table_row(line)
        if not cells or len(cells) < 4 or set("".join(cells)) <= {"-", " ", ":"}:
            continue
        if cells[0] == "ゲート":
            continue
        record_col = cells[3]
        if record_col == "同上":
            yield f"{HUB}:{number}: [D7] ambiguous '同上' in gate table"
            continue
        for label, target in MARKDOWN_LINK.findall(record_col):
            if re.match(r"^[a-z]+:", target) or target.startswith("#"):
                continue
            rel = target.split("#", 1)[0]
            if not rel.startswith("gates/") or not rel.endswith(".md"):
                continue
            gate_file = hub_path.parent / rel
            if not gate_file.is_file():
                continue
            gate_status = status_value(gate_file) or ""
            is_pending = "判定待ち" in label
            is_final = (not is_pending) and (
                "通過" in label
                or "終了" in label
                or ("判定済み" in label and "一部判定済み" not in label)
            )
            if is_final:
                if "下書き" in gate_status or "判定待ち" in gate_status:
                    yield (f"{HUB}:{number}: [D7] gate table marks {rel} as finalized "
                           f"({label}) but status is '{gate_status}'")
                for gnum, gline in prose_lines(gate_file.read_text(encoding="utf-8")):
                    m = PLACEHOLDER.search(gline)
                    if m:
                        yield (f"docs/{rel}:{gnum}: [D7] finalized gate still has placeholder "
                               f"{m.group(0)}")
            elif is_pending:
                if "判定済み" in gate_status and "一部判定済み" not in gate_status:
                    yield (f"{HUB}:{number}: [D7] gate table marks {rel} as pending "
                           f"({label}) but status is '{gate_status}'")


def check_freshness(root):
    hub_path = root / HUB
    lines = list(prose_lines(hub_path.read_text(encoding="utf-8")))
    updated = None
    updated_line = None
    dates = []
    in_milestones = False
    for number, line in lines:
        if updated is None:
            m = LAST_UPDATED.match(line)
            if m:
                updated = m.group(1)
                updated_line = number
        if line.startswith("## 4. "):
            in_milestones = True
            continue
        if in_milestones and line.startswith("## "):
            in_milestones = False
        if in_milestones and line.lstrip().startswith("|"):
            cells = split_table_row(line)
            if cells and cells[0] not in ("日付", "") and not set(cells[0]) <= {"-", " ", ":"}:
                for ym, _, end_day in DATE_RANGE.findall(cells[0]):
                    dates.append(f"{ym}-{end_day}")
                for d in ISO_DATE.findall(cells[0]):
                    dates.append(d)
        for d in GATE_FILE_DATE.findall(line):
            dates.append(d)
    if updated is None or not dates:
        return
    newest = max(dates)
    if updated < newest:
        yield f"{HUB}:{updated_line}: [D8] 最終更新 ({updated}) is older than {newest}"


def check_spec_plan_status(root, documents):
    for path in documents:
        if not path.startswith("docs/") or path == HUB or path.startswith("docs/gates/"):
            continue
        doc_path = root / path
        for number, line in prose_lines(doc_path.read_text(encoding="utf-8")):
            m = STATUS_LINE.match(line)
            if not m or "実装中" not in m.group(1):
                continue
            for target in relative_targets(m.group(1)):
                resolved = (doc_path.parent / target).resolve()
                try:
                    rel = resolved.relative_to(root.resolve()).as_posix()
                except ValueError:
                    continue
                if not rel.startswith("agents/plans/") or not resolved.is_file():
                    continue
                p_status = status_value(resolved) or ""
                if re.match(r"^\**完了", p_status):
                    yield (f"{path}:{number}: [D9] spec says 実装中 but linked plan "
                           f"{rel} is 完了")


def check_ledger_consistency(root):
    ledger_path = root / LEDGER
    for number, line in enumerate(ledger_path.read_text(encoding="utf-8").splitlines(), 1):
        cells = split_table_row(line)
        if not cells or not re.fullmatch(r"BL-\d+", cells[0]):
            continue
        bl_id = cells[0]
        state = cells[1] if len(cells) > 1 else ""
        cat = cells[2] if len(cells) > 2 else ""
        if state not in VALID_LEDGER_STATES:
            yield f"{LEDGER}:{number}: [D10] {bl_id} has invalid state '{state}'"
        if cat not in VALID_LEDGER_CATS:
            yield f"{LEDGER}:{number}: [D10] {bl_id} has invalid category '{cat}'"
        if len(cells) >= 6:
            decision = cells[5]
            if state in {"分類済み", "再現済み"} and decision in ("", "—", "-"):
                yield f"{LEDGER}:{number}: [D10] {bl_id} has state '{state}' without decision"
            if state == "仮説" and decision.startswith("B で直す"):
                yield f"{LEDGER}:{number}: [D10] {bl_id} is still 仮説 but decision says B で直す"


def run(root):
    documents = project_documents(root)
    findings = []
    for path in documents:
        lines = list(prose_lines((root / path).read_text(encoding="utf-8")))
        findings += check_links(root, path, lines)
        findings += check_commits(root, path, lines)
        findings += check_checkboxes(root, path, lines)
    findings += check_hub_lists_documents(root, documents)
    findings += check_ledger_counts(root)
    findings += check_preregistration(root)
    findings += check_gates(root)
    findings += check_freshness(root)
    findings += check_spec_plan_status(root, documents)
    findings += check_ledger_consistency(root)
    return documents, findings


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--root", type=Path, default=Path(__file__).resolve().parents[2])
    root = parser.parse_args().root.resolve()
    for required in (HUB, LEDGER, PREREG):
        if not (root / required).is_file():
            print(f"missing {required} under {root}", file=sys.stderr)
            return 2
    documents, findings = run(root)
    for finding in findings:
        print(finding)
    print(f"checked {len(documents)} documents, {len(findings)} findings", file=sys.stderr)
    return 1 if findings else 0


if __name__ == "__main__":
    sys.exit(main())
