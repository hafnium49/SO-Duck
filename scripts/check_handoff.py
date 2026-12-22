"""Check the two SO-Duck review tables, and the local links of every Markdown file, using only local files.

This counts documented reviews and recorded outcomes. It cannot validate measurements. A review whose
result starts with "Open", "Not started" or "In progress" is not counted as done.
"""
from pathlib import Path
from urllib.parse import unquote
import re
import sys

from check_owner_tasks import anchors

ROOT = Path(__file__).resolve().parents[1]
ORDER = "docs/PHYSICAL_ENGINEERING_BUILD_WORK_ORDER.md"
STAGES = "docs/STAGE_REVIEW.md"
LINK = re.compile(r"\[([^\]]+)\]\(([^)]+)\)")
UNFINISHED = re.compile(r"\W*(?:open|not started|in progress)\b", re.I)
CODE = re.compile(r"^```.*?^```|`[^`\n]*`", re.M | re.S)
NOT_OURS = {".git", ".venv", "venv", ".pytest_cache", ".superpowers", "node_modules"}


def check(root=ROOT):
    root = root.resolve()

    def read(name):
        return (root / name).read_text(encoding="utf-8")

    def links(source, text, evidence=False):
        for _, target in LINK.findall(CODE.sub("code", text)):
            path, _, fragment = unquote(target.split()[0]).partition("#")
            if not evidence and re.match(r"[a-z][a-z0-9+.-]*:", path, re.I):
                continue
            file = ((root / source).parent / path if path else root / source).resolve()
            if not file.is_relative_to(root) or not (file.is_file() if evidence else file.exists()):
                raise ValueError(f"{source} missing local evidence {target}")
            if fragment and file.suffix == ".md" and fragment not in anchors(file.read_text(encoding="utf-8")):
                raise ValueError(f"{source} missing heading in {target}")

    def table(source, spec, prefix, columns):
        headings = re.findall(r"^## " + prefix + r"(\d+)[.:] .+$", read(spec), re.M)
        rows = [[cell.strip() for cell in line.strip("|").split("|")]
                for line in read(source).splitlines() if re.match(r"^\| \d+\. ", line)]
        if not headings or headings != [str(i) for i in range(1, len(rows) + 1)]:
            raise ValueError(f"{source} rows do not cover {spec}")
        for number, row in zip(headings, rows):
            if len(row) != columns or not row[0].startswith(number + ". ") or not all(row):
                raise ValueError(f"{source} incomplete or misplaced row {number}")
            if not LINK.search(row[1]) and not UNFINISHED.match(row[1]):
                raise ValueError(f"{source} row {number} needs a source for its offline result")
            links(source, " ".join(row), evidence=True)
        return rows

    handoff = read("HANDOFF.md")
    reviews = table("HANDOFF.md", ORDER, "", 3)
    stages = table(STAGES, "BRINGUP.md", "Stage ", 4)
    passed = 0
    for index, row in enumerate(stages, 1):
        checklist = LINK.search(row[0])
        if not checklist or not checklist[2].startswith(f"../BRINGUP.md#stage-{index}-"):
            raise ValueError(f"{STAGES} stage {index} points to the wrong checklist")
        if row[-1] == "Open":
            continue
        record = LINK.fullmatch(row[-1])
        if not record or record[1] != "Passed" or passed != index - 1:
            raise ValueError(f"{STAGES} stage {index} needs linked evidence and all prior stages")
        if not record[2].endswith(f".md#stage-{index}-measurements"):
            raise ValueError(f"{STAGES} stage {index} needs its physical measurements section")
        passed += 1

    done = sum(not UNFINISHED.match(row[1]) for row in reviews)
    summary = f"Offline reviews {done}/{len(reviews)}. Physical stages passed {passed}/{len(stages)}."
    if summary not in handoff:
        raise ValueError(f"HANDOFF.md should report {summary}")
    if "@AGENTS.md" not in read("CLAUDE.md").splitlines():
        raise ValueError("CLAUDE.md must load AGENTS.md")
    read(".claude/skills/so-duck-review/SKILL.md")  # CLAUDE.md sends the reader there
    for file in sorted(root.rglob("*.md")):
        name = file.relative_to(root)
        if NOT_OURS.isdisjoint(name.parts):
            links(name.as_posix(), read(name))
    return summary


if __name__ == "__main__":
    try:
        print(check())
    except (OSError, ValueError) as error:
        sys.exit(f"Handoff check failed. {error}")
