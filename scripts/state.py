"""Where the repository really stands, next to what HANDOFF.md says of it. The snapshot there is old as soon as anything lands.

    python scripts/state.py              # main, open pull requests, what landed since the snapshot, this clone's identity
    python scripts/state.py --check      # and fail if a pull request landed that the handoff does not name (the handoff skill)

A Claude Code session on this repository sees it at its start (.claude/settings.json). It changes nothing but the fetched refs.
"""
from pathlib import Path
import re
import subprocess
import sys

from check_merge import NOREPLY, github

ROOT = Path(__file__).resolve().parents[1]
SNAPSHOT = re.compile(r"Snapshot of `main` at `([0-9a-f]{7,40})`")
NAMED_IN = ("HANDOFF.md", "docs/PULL_REQUESTS.md")


def git(*args, timeout=20):
    """The output, or None if git could not."""
    try:
        run = subprocess.run(["git", *args], cwd=ROOT, capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=timeout)
        return run.stdout.strip() if run.returncode == 0 else None
    except (OSError, subprocess.TimeoutExpired):
        return None


def landed_since(snapshot):
    """The pull requests that the commits on main since the snapshot name, or None if this clone cannot tell."""
    merges = git("log", "--merges", "--format=%s%n%b", f"{snapshot}..origin/main")
    straight = git("log", "--first-parent", "--format=%s", f"{snapshot}..origin/main")      # landed as one commit
    if merges is None or straight is None:
        return None
    return sorted({int(n) for n in re.findall(r"#(\d+)\b", f"{merges}\n{straight}")})


def look():
    """(lines to print, the pull requests that landed and are not named)."""
    lines = []
    if git("fetch", "-q", "origin") is None:
        lines.append("GitHub was not reached: what follows may be old.")
    main = git("rev-parse", "--short", "origin/main")
    text = "\n".join((ROOT / name).read_text(encoding="utf-8") for name in NAMED_IN if (ROOT / name).exists())
    snapshot = SNAPSHOT.search(text)
    since = landed_since(snapshot[1]) if snapshot else None
    named = {int(n) for n in re.findall(r"#(\d+)\b", text)}
    for first, last in re.findall(r"#(\d+)\s*(?:–|-|to)\s*#?(\d+)\b", text):           # "#76–84" names them all
        named |= set(range(int(first), int(last) + 1))
    missing = [n for n in since or [] if n not in named]
    lines.append(f"main is {main}; HANDOFF.md was written at {snapshot[1][:7] if snapshot else 'no commit it names'}.")
    if since is None:
        lines.append("What landed since cannot be told from this clone (git fetch --unshallow, if it is shallow).")
    elif missing:
        lines.append(f"Landed since and not in the handoff: {', '.join(f'#{n}' for n in missing)}. Read them before relying on it.")
    url = re.search(r"([^/:]+)/([^/]+?)(?:\.git)?/?$", git("config", "--get", "remote.origin.url") or "")
    pulls = github(f"repos/{url[1]}/{url[2]}/pulls?state=open&per_page=50") if url else None
    if pulls is None:
        lines.append("The open pull requests are not known: `gh api` did not answer.")
    else:
        lines.append(f"Open pull requests: {len(pulls) or 'none'}" + "".join(
            f"\n  #{p['number']} {p['head']['ref']} at {p['head']['sha'][:7]}{' (draft)' if p.get('draft') else ''}: {p['title']}" for p in pulls))
    email = git("config", "user.email") or ""
    if not NOREPLY.match(email):
        owner = url[1] if url else "OWNER"
        lines.append(f"This clone would commit under an address that main may not hold. First: git config user.name {owner} && "
                     f"git config user.email {owner}@users.noreply.github.com")
    return lines, missing


def main(args):
    if set(args) - {"--check"}:
        raise SystemExit(__doc__)
    lines, missing = look()
    print("\n".join(lines))
    return 1 if missing and "--check" in args else 0


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    raise SystemExit(main(sys.argv[1:]))
