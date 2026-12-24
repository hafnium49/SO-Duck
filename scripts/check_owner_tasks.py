"""No silent human tasks: every line that gives the owner something to do links OWNER_TASKS.md.

OWNER_TASKS.md is the one list of what a person must do for the SO-Duck. A line of any
other Markdown file, a new one that git does not track yet included, that hands the owner a task, a question or a decision must
link a heading of that list, and every such link must name a heading that exists.

The patterns catch the ways this repository has phrased such tasks. They cannot catch every
phrasing: a new task written another way is still the writer's to list.

    python scripts/check_owner_tasks.py
"""
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
LIST = "OWNER_TASKS.md"
SKIP = ("docs/superpowers/", "archives/", "LICENSES/")  # dated specs and plans, third-party text

TASK = re.compile("|".join([
    r"\bthe owner (?:\w+ly |then |first |also |only |still |now )?(?:weighs|looks|photographs|measures|runs|prints|fills|records|reports|"
    r"checks|confirms|answers|buys|fits|decides|chooses|tries|takes|copies|sends|reads|holds|switches|walks|"
    r"puts|gives|says|accepts|calibrates|tells|picks|settles)\b",
    r"\bfor the owner to\b",
    r"\bthe owner's (?:look|sheet|photographs?|answers?|choice|measurements?|call|decision|report)\b",
    r"\brequests? (?:to|for) the owner\b|\b(?:an |the )?owner's (?:step|task|job)s?\b",
    r"\bask(?:s|ed)? the owner\b|\bput to the owner\b|\bwaits? on the owner\b|\buntil the owner\b",
    r"^\|\s*(?:builder, )?owner\s*\|",
    r"\(owner\b[^)]*\)",
    r"\byou (?:need to|must|should|have to)\b",
    r"(?-i:(?:^|[.:;]\s+|^\s*(?:\d+\.|[-*])\s+(?:\*\*)?)(?:Weigh|Measure|Photograph|Label)\b)",  # a hand measurement as an order
    r"\bthe owner's (?:to|[\w-]+,? [^.]*?\b(?:settles|would settle|shows?)\b)",
    r"\bcheck\b[^.]*\bon the owner's\b|\bon the owner's \w+, check\b",
]), re.IGNORECASE)
LINK = re.compile(r"OWNER_TASKS\.md(#[\w-]*)?")


def anchors(text):
    """GitHub's heading anchors: lower case, punctuation dropped, spaces to hyphens."""
    out = set()
    for line in text.splitlines():
        if line.startswith("#"):
            title = line.lstrip("#").strip().lower()
            out.add(re.sub(r"[^\w\- ]", "", title).replace(" ", "-"))
    return out


def main():
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")  # a Windows console's code page cannot print every line
    listed = anchors((ROOT / LIST).read_text(encoding="utf-8"))
    files = subprocess.run(["git", "ls-files", "-co", "--exclude-standard", "*.md"], cwd=ROOT, capture_output=True, text=True, check=True).stdout.split()
    problems = []
    for name in files:
        if name == LIST or name.startswith(SKIP):
            continue
        for n, line in enumerate((ROOT / name).read_text(encoding="utf-8").splitlines(), 1):
            links = LINK.findall(line)
            for anchor in links:
                if anchor and anchor[1:] not in listed:
                    problems.append(f"{name}:{n}: links {LIST}{anchor}, which has no such heading")
            if TASK.search(line) and not links:
                problems.append(f"{name}:{n}: gives the owner a task without linking {LIST}: {line.strip()[:120]}")
    for p in problems:
        print(p)
    print(f"{'FAIL' if problems else 'PASS'}: owner tasks, {len(files)} Markdown files, {len(problems)} problem(s)")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
