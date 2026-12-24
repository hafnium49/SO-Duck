"""Before a shell command of a Claude Code session: stop the four that have gone wrong here, and say what to run instead.

It reads the call from its input and answers with a refusal, or with nothing. It is there for slips, not against intent: a
command hidden in another script passes. If it cannot read the call, the command goes on.
"""
import json
import os
import re
import subprocess
import sys
from pathlib import Path

GIT = r"\bgit(?:\.exe)?\s+(?:(?:-[cC]\s+\S+|--?[\w-]+(?:=\S+)?)\s+)*"
PUSH = re.compile(GIT + r"push(?![\w-])(?!.*\s(?:--dry-run|-n|--delete|-d|--help|-h)(?!\S))")
COMMIT = re.compile(GIT + r"(?:commit|merge|cherry-pick|revert|rebase|pull|am)(?![\w-])(?!.*\s(?:--abort|--quit|--help|-h)(?!\S))")
MERGE = re.compile(r"\bgh\s+pr\s+(?:.*\s)?merge(?![\w-])|\bgh\s+api\b(?=.*\s(?:-X\s*|--method[ =])(?:PUT|POST)\b|.*\s-[fF]\b).*"
                   r"(?:/pulls/[^/\s]+/(?:merge(?![\w-])|ccr/auto_merge)|/merges(?![\w-]))", re.I)
SKIP = re.compile(GIT + r"(?:(?:commit|push|merge)(?![\w-]).*\s--no-verify|commit(?![\w-]).*\s-[a-zA-Z]*n[a-zA-Z]*)(?!\S)")
NAMED = re.compile(r"(?:user\.email[= ]|GIT_(?:AUTHOR|COMMITTER)_EMAIL=|--author[= ])\S*")
NOREPLY = re.compile(r"^(?:[\w.+\[\]-]+@users\.noreply\.github\.com|noreply@github\.com)$", re.I)
ADDRESS = re.compile(r"[\w.+\[\]-]+@[\w.-]+")


def parts(command):
    """The simple commands of a line, in order. Here-documents, comments and quoted texts are gone, since they may speak of a
    command without being one; what a shell is given with -c is a command."""
    command = re.sub(r"\\\r?\n", " ", command)
    command = re.sub(r"<<-?\s*(['\"]?)(\w+)\1([^\n]*)\n.*?^\s*\2\s*$", r"\3", command, flags=re.S | re.M)
    out, quote, word = [], None, ""
    n = 0
    while n < len(command):                                     # one pass, so that an apostrophe in a comment opens nothing
        c = command[n]
        if quote:
            if c == "\\" and quote == '"' and n + 1 < len(command):
                word, n = word + command[n + 1], n + 1
            elif c == quote:
                if re.search(r"\b(?:ba|z|da)?sh\s+(?:-\w+\s+)*-\w*c\s*$", "".join(out)):
                    out += ["\n", word, "\n"]
                else:
                    out.append(re.sub(r"[\s;&|()#]+", "_", word))      # stays one word: a path or an address is still seen
                quote, word = None, ""
            else:
                word += c
        elif c in "'\"":
            quote = c
        elif c == "\\" and n + 1 < len(command):
            out.append(command[n + 1])
            n += 1
        elif c == "#" and (not out or out[-1][-1:] in ("", " ", "\t", "\n", ";")):
            while n + 1 < len(command) and command[n + 1] != "\n":
                n += 1
        else:
            out.append(c)
        n += 1
    return [p.strip() for p in re.split(r"[;&|\n()`]+", "".join(out)) if p.strip()]


def git(folder, *args):
    run = subprocess.run(["git", "-C", str(folder), *args], capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=10)
    return run.stdout.strip() if run.returncode == 0 else None


def home(folder):
    return git(folder, "rev-parse", "--path-format=absolute", "--git-common-dir") if Path(folder).is_dir() else None


def refusal(command, cwd, project):
    """Why the command is refused, or None."""
    folder, address = Path(cwd), None                           # as the commands before have left them
    for part in parts(command):
        if m := re.match(r"(?:cd|pushd)\s+(\S+)", part):
            folder = folder / os.path.expandvars(os.path.expanduser(m[1]))
            continue
        said = [a for text in NAMED.findall(part) for a in ADDRESS.findall(text)]
        if re.match(GIT + r"config\b", part) and said:
            address = said[-1]
            continue
        if not any(p.search(part) for p in (PUSH, COMMIT, MERGE, SKIP)):
            continue
        there = folder
        for m in re.finditer(r"\s-C\s+(\S+)", part):
            there = there / os.path.expandvars(os.path.expanduser(m[1]))
        if (other := home(there)) is not None and other != home(project):
            continue
        owner = re.search(r"([^/:]+)/[^/]+$", git(project, "config", "--get", "remote.origin.url") or "")
        owner = owner[1] if owner else "OWNER"
        if MERGE.search(part):
            return ("GitHub's own merge writes the account's personal address into this public history. On the owner's word for these pull "
                    "requests: python scripts/land.py NUMBER --word \"what the owner wrote\"")
        if SKIP.search(part):
            return "--no-verify passes over the privacy check, and this repository is public. Fix what the check found."
        if PUSH.search(part):
            return ("Push with: python scripts/push_branch.py. It looks for private details first and stops if the branch has landed or another "
                    "session is on it. main is landed with scripts/land.py, on the owner's word.")
        used = said or [address or git(there if there.is_dir() else project, "config", "user.email") or ""]
        if not all(NOREPLY.match(a) for a in used):
            return (f"This would commit under an address that main may not hold. First: git config user.name {owner} && "
                    f"git config user.email {owner}@users.noreply.github.com")
    return None


def main():
    try:
        call = json.loads(sys.stdin.buffer.read())          # UTF-8, whatever the console's code page is
        project = os.environ.get("CLAUDE_PROJECT_DIR") or Path(__file__).resolve().parents[2]
        why = refusal(call["tool_input"]["command"], call.get("cwd") or project, project)
    except Exception as error:              # a guard that breaks must not stop the work
        print(f"guard.py could not read the call: {error}", file=sys.stderr)
        return
    if why:
        print(json.dumps({"hookSpecificOutput": {"hookEventName": "PreToolUse", "permissionDecision": "deny", "permissionDecisionReason": why}}))


if __name__ == "__main__":
    main()
