"""Check the two SO-Duck review tables, the one roadmap, and the local links of every Markdown file, using only local files.

This counts documented reviews and recorded outcomes. It cannot validate measurements. A review whose
result starts with "Open", "Not started" or "In progress" is not counted as done.

ROADMAP.md is the only roadmap. Its item tables, its order of work, its gates and its count must agree, and
no other document may hold a table of its items or a section that reads as a roadmap of its own: such a
heading may only point to ROADMAP.md. A list under a heading worded another way is still the writer's to move,
and so is an order of work that names every item in the wrong order.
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
ROADMAP = "ROADMAP.md"
ITEM = re.compile(r"^\s*(?:\||[-*+]|\d+[.)])\s*\**\[?([BW]\d+)\b", re.M)  # a table row or a list entry
PLAN = re.compile(r"\b(?:roadmap|what is left(?! alone)|what comes next|what waits|next steps|order of work|order and gates"
                  r"|open items|open work|remaining work|still to do|not settled yet|to-?do)\b|^(?:\d+\. )?(?:order|gates)$", re.I)
DATED = ("docs/superpowers/", "archives/")
NOT_OURS = {".git", ".venv", "venv", ".pytest_cache", ".superpowers", "node_modules"}


def sections(text):
    """(heading, body) of each section, its sub-sections included."""
    parts = re.split(r"^(#{1,6}) (.+)$", CODE.sub("code", text), flags=re.M)[1:]
    found = list(zip(parts[::3], parts[1::3], parts[2::3]))
    for i, (level, heading, body) in enumerate(found):
        for deeper, title, more in found[i + 1:]:
            if len(deeper) <= len(level):
                break
            body += f"{deeper} {title}{more}"
        yield heading, body


def codes(text):
    """The item codes in a text; "B4 to B7" stands for all four."""
    text = re.sub(r"\b([BW])(\d+) to \1(\d+)\b", lambda m: " ".join(
        f"{m[1]}{i}" for i in range(int(m[2]), int(m[3]) + 1)), text)
    return set(re.findall(r"\b[BW]\d+\b", text))


def check_roadmap(text, others):
    """ROADMAP.md agrees with itself, and no other document (name, text) has a roadmap of its own."""
    body = dict(sections(text))
    listed = ITEM.findall(body.get("Builder", "")) + ITEM.findall(body.get("Walking repository", ""))
    items = set(listed)
    if not {'Builder', 'Walking repository'} <= set(body) or len(listed) != len(items):
        raise ValueError(f"{ROADMAP} needs each open item once, under Builder or Walking repository")
    gates = "\n".join(re.findall(r"^\|.*", body.get("Gates", ""), re.M))  # the table, not the notes under it
    for part, words in (("Order of work", body.get("Order of work", "")), ("Gates", gates)):
        used = codes(words)
        if used != items:
            raise ValueError(f"{ROADMAP} {part} and the item tables differ on {', '.join(sorted(used ^ items))}")
    if reused := items & codes(body.get("Codes taken off", "")):
        raise ValueError(f"{ROADMAP} lists {', '.join(sorted(reused))} as open and as taken off")
    b, w = (sum(code[0] == kind for code in items) for kind in "BW")
    count = f"{b + w} {'item is' if b + w == 1 else 'items are'} left before the SO-Duck is ready to build: {b} for the builder (B) and {w} for the walking repository (W)."
    if count not in text:
        raise ValueError(f"{ROADMAP} should say: {count}")
    for name, other in others:
        if found := ITEM.search(CODE.sub("code", other)):
            raise ValueError(f"{name} has its own row for {found[1]}. Open items belong in {ROADMAP} only")
        for heading, section in sections(other):
            if PLAN.search(heading) and (ROADMAP not in section or len(section.split()) > 70
                                         or re.search(r"^\s*(?:\||[-*+] |\d+[.)] )", section, re.M)):
                raise ValueError(f"{name} has its own roadmap under '{heading}'. Move it to {ROADMAP} and link there")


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
    others = []
    for file in sorted(root.rglob("*.md")):
        name = file.relative_to(root)
        if NOT_OURS.isdisjoint(name.parts):
            links(name.as_posix(), read(name))
            if name.as_posix() != ROADMAP and not name.as_posix().startswith(DATED):
                others.append((name.as_posix(), read(name)))
    check_roadmap(read(ROADMAP), others)
    return summary


if __name__ == "__main__":
    try:
        print(check())
    except (OSError, ValueError) as error:
        sys.exit(f"Handoff check failed. {error}")
