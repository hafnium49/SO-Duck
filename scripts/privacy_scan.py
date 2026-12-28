"""Look for private details in the commits that are about to become public. The general patterns only.

    python scripts/privacy_scan.py --range origin/main..HEAD

The owner's own terms are private, so they are not here: on the owner's PC a hook holds them (HANDOFF.md, rules), and
scripts/push_branch.py runs both. A clone without that hook has this scan alone, and says so. It reads the added lines,
the file names, the messages and the addresses of every commit in the range, since each commit stays readable after a
later one takes a detail out again. A hit is named by its place and kind and never printed. A file that git holds for
binary is named and not read, but for its checksum: the owner's walking policy is known by it. What no pattern can know, such as a fact from the private walking repository, is still the
writer's to keep out.
"""
import hashlib
import re
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

NOREPLY = re.compile(r"^(?:[\w.+\[\]-]+@users\.noreply\.github\.com|noreply@github\.com)$", re.I)     # as in check_merge.py
KINDS = (
    ("an e-mail address", re.compile(r"(?<![\w.@+-])[\w.+-]*\w@(?!(?:[\w-]+\.)*example\.|[\w.-]+\.(?:invalid|test)\b|users\.noreply\.github\.com\b"
                                     r"|(?:anthropic|github)\.com\b)(?:[a-z\d-]+\.)+(?:com|net|org|edu|gov|info|dev|app|xyz|tech|cloud|online|[a-z]{2})\b(?![(\w])", re.I)),
    ("a private network address", re.compile(r"(?<![\d.])(?:192\.168|10\.\d{1,3}|172\.(?:1[6-9]|2\d|3[01])|100\.(?:6[4-9]|[7-9]\d|1[01]\d|12[0-7]))"
                                             r"\.\d{1,3}\.\d{1,3}(?!\.?\d)")),
    ("a computer's name on a local network", re.compile(r"\b(?!rc\.)[\w-]+\.(?:local|lan|ts\.net)\b(?![(\w])", re.I)),
    ("a home folder", re.compile(r"(?:(?<![\w.])/home/|/Users/|[A-Z]:\\+Users\\+)(?!(?:user|pi|duck|you|name|runner|runneradmin|me)\b)[A-Za-z][\w.-]*")),
    ("a hardware address", re.compile(r"\b(?:[0-9A-F]{2}[:-]){5}[0-9A-F]{2}\b", re.I)),
    ("a key or token", re.compile(r"\b(?:gh[pousr]_\w{20,}|github_pat_\w{20,}|glpat-[\w-]{16,}|sk-[\w-]{20,}|hf_[A-Za-z]{20,}|AKIA[A-Z\d]{16}|AIza[\w-]{30,}"
                                  r"|xox[abprs]-[\w-]{10,}|eyJ[\w-]{10,}\.eyJ[\w-]{10,})|-----BEGIN [A-Z ]*PRIVATE KEY-----")),
    ("a password", re.compile(r"(?:password|passwd|passphrase|psk|secret|token|api_?key)[\"']?\s*[=:]\s*"
                              r"(?:[\"'](?![\"'<$%{\\])[^\"'\s]{6,}[\"']|(?=[^\s\"',;()]*\d)(?=[^\s\"',;()]*[a-z])[\w!@#%&*+-]{8,}(?=[\s\"',;]|$))", re.I)),
    ("a Japanese phone number", re.compile(r"(?<![\d.,-])(?:(?:\+81[- ]?|0)\d{1,3}-\d{2,4}-\d{4}|0[789]0\d{8})(?![\d.-])")),
)
# The owner's walking policy and its contract, whatever a browser made of their names. What the program keeps about them is in robot/soduck/data.
POLICY = re.compile(r"\.onnx\b|(?:^|[\\/])(?:[^\\/]*\.contract\b|policy\.(?:before|cleared))[^\\/]*$", re.I)


def kinds(text):
    return [kind for kind, pattern in KINDS if pattern.search(text)]


def shown(name):
    """A file's name for the screen, which others may read too: not one that is private itself."""
    return "a file" if kinds("/" + name) else name


def git(*args):
    run = subprocess.run(["git", "-c", "core.quotepath=false", *args], capture_output=True)
    if run.returncode:
        raise SystemExit(f"privacy scan: git {args[0]}: {run.stderr.decode('utf-8', 'replace').strip()}")
    return run.stdout.decode("utf-8", "replace")


def policies(commits):
    """New files that are the owner's walking policy or its contract under any name: the program names both by their checksums."""
    data = Path(git("rev-parse", "--show-toplevel").strip()) / "robot/soduck/data"
    known = {sha for path in (data / "walk_gate.json", *data.glob("cleared/*.json")) if path.exists()
             for sha in re.findall(r'"(?:policy|contract)_sha256": *"([0-9a-f]{64})"', path.read_text(encoding="utf-8"))}
    named = [line.partition(" ")[::2] for line in git("rev-list", "--objects", commits).split("\n")]
    found = []
    with subprocess.Popen(["git", "cat-file", "--batch"], stdin=subprocess.PIPE, stdout=subprocess.PIPE) as reader:
        for blob, name in named if known else ():
            if not name:                                 # a commit
                continue
            reader.stdin.write(blob.encode() + b"\n")
            reader.stdin.flush()
            size = int(reader.stdout.readline().split()[2])
            if hashlib.sha256(reader.stdout.read(size + 1)[:-1]).hexdigest() in known:
                found.append(f"{blob[:7]} {shown(name)}: the owner's walking policy or its contract, by its checksum")
        reader.stdin.close()
    return found


def one(commit):
    """What this commit would publish, as scan() gives it."""
    found, unread = [], []
    short = commit[:7]
    if not all(NOREPLY.match(address) for address in git("log", "-1", "--format=%ae%x00%ce", commit).strip().split("\0")):
        found.append(f"{short} its author or committer: not a GitHub no-reply address")
    found += [f"{short} its message, or a name in it: {kind}" for kind in kinds(git("log", "-1", "--format=%an%n%cn%n%B", commit))]
    # -m --first-parent: what a merge brought in itself is read too, and what it only joins was read in its own commit
    same = ("-m", "--first-parent", "--root", "--no-commit-id", "-r")
    for name in git("diff-tree", *same, "--name-only", "--diff-filter=d", "-z", commit).split("\0"):
        found += [f"{short} the name of a file: {kind}" for kind in kinds("/" + name) + ["a walking policy or its contract"] * bool(POLICY.search(name))]
    unread += [f"{short} {shown(row.split(chr(9), 2)[2])}" for row in git("diff-tree", *same, "--numstat", "--diff-filter=d", "-z", commit).split("\0") if row.startswith("-\t-\t")]
    name = number = None
    for line in git("show", "-m", "--first-parent", "--format=", "--unified=0", "--no-color", "--no-ext-diff", "--no-renames", commit).split("\n"):
        if line.startswith("+++ ") and number is None:
            name = line[6:].rstrip("\t") if line != "+++ /dev/null" else None
        elif line.startswith("diff --git "):
            name = number = None
        elif m := re.match(r"@@ -\S+ \+(\d+)", line):
            number = int(m[1])
        elif line.startswith("+") and name and number is not None:
            found += [f"{short} {shown(name)}:{number}: {kind}" for kind in kinds(line[1:])]
            number += 1
    return found, unread


def scan(commits):
    """What the commits of a range would publish: (["<commit> <place>: <kind>"], [binary files, not read])."""
    with ThreadPoolExecutor(8) as several:                # most of it is waiting for git, and a landing has hundreds of commits
        read = list(several.map(one, git("rev-list", commits).split()))
    read.append((policies(commits), []))
    return [list(dict.fromkeys(line for part in read for line in part[k])) for k in (0, 1)]


def main(args):
    if len(args) != 2 or args[0] != "--range":
        raise SystemExit(__doc__)
    found, unread = scan(args[1])
    for line in found:
        print("PRIVATE?", line)
    if unread:
        print(f"not read, since git holds them for binary: {', '.join(unread[:20])}{' ...' if len(unread) > 20 else ''}")
    print(f"{'BLOCKED' if found else 'PASS'}: general privacy patterns, {args[1]}, {len(found)} hit(s)")
    return 1 if found else 0


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    raise SystemExit(main(sys.argv[1:]))
