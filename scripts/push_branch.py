"""Push the branch you are on, after the privacy check has passed on every commit that is new to GitHub.

    python scripts/push_branch.py

One command, so that a failed check cannot be followed by the push. It stops if:
  - the branch is main: merging is the owner's word, and is done another way (HANDOFF.md);
  - GitHub has commits on this branch that this clone lacks: another session is working on it;
  - the branch has landed: a fix pushed to it then is in no open pull request;
  - scripts/privacy_scan.py, the general patterns, finds anything;
  - the private check in .git/hooks, which knows the owner's own terms, finds anything. A clone without that check, as every
    cloud session's is, goes on with the general patterns alone and says so.
It never forces a push. It uses the repository owner's `gh` login if there is one, for this push only.
"""
from pathlib import Path
import os, re, subprocess, sys


def git(*args, ok=True, env=None):
    run = subprocess.run(["git", *args], capture_output=True, text=True, encoding="utf-8", errors="replace", env=env)
    if ok and run.returncode:
        raise SystemExit(f"STOP: git {args[0]}: {run.stderr.strip()}")
    return run


def owners_login():
    """(git options, environment) that push as the account the repository belongs to, or plain ones."""
    owner = re.search(r"github\.com[:/]([^/]+)/", git("remote", "get-url", "origin").stdout)
    if owner:
        try:
            login = subprocess.run(["gh", "auth", "token", "--user", owner[1]], capture_output=True, text=True)
        except FileNotFoundError:
            login = None
        if login and login.returncode == 0:
            return (["-c", "credential.helper=", "-c", "credential.helper=!gh auth git-credential"],
                    {**os.environ, "GH_TOKEN": login.stdout.strip()})
    return [], None


def private_details(new):
    """What stops the commits of this range from being published, or None: the general patterns, and the owner's own terms if this clone has them."""
    check = Path(git("rev-parse", "--git-path", "hooks").stdout.strip()) / "privacy_check.py"
    scan = Path(__file__).resolve().with_name("privacy_scan.py")
    if not check.exists():
        print("this clone lacks the owner's private term list: only the general patterns are looked for", flush=True)
    failed = [s.name for s in [scan] + [check] * check.exists() if subprocess.run([sys.executable, "-I", str(s), "--range", new]).returncode]
    return f"{' and '.join(failed)} did not pass" if failed else None


def main():
    if len(sys.argv) > 1:                              # --help pushed a branch that nobody wanted on GitHub (2026-12-27)
        raise SystemExit(f"{__doc__}\nSTOP: it takes no arguments. Nothing was pushed.")
    branch = git("rev-parse", "--abbrev-ref", "HEAD").stdout.strip()
    if branch in ("main", "HEAD"):
        raise SystemExit(f"STOP: on {branch}, not on a branch of your own. Merging into main is the owner's word.")
    head = git("rev-parse", "HEAD").stdout.strip()     # the commit checked is the commit pushed, whatever HEAD does meanwhile
    git("fetch", "-q", "origin")
    there = "origin/" + branch
    if git("rev-parse", "-q", "--verify", there, ok=False).returncode == 0:
        if git("merge-base", "--is-ancestor", there, head, ok=False).returncode:
            raise SystemExit(f"STOP: GitHub has commits on {branch} that this clone lacks, so another session is working on it. "
                             "Read them before anything else.")
        if (git("merge-base", "--is-ancestor", there, "origin/main", ok=False).returncode == 0
                and git("merge-base", "--is-ancestor", "origin/main", head, ok=False).returncode):
            raise SystemExit(f"STOP: what GitHub has on {branch} is in main already, so its pull request has landed and nobody would see "
                             "more commits on it. Bring them onto a new branch from origin/main, with a pull request of its own.")
        new = f"{there}..{head}"
    else:
        new = f"origin/main..{head}"
    if why := private_details(new):
        raise SystemExit(f"STOP: {why}. Nothing was pushed.")
    options, env = owners_login()
    git(*options, "push", "-q", "origin", f"{head}:refs/heads/{branch}", env=env)
    print(f"pushed {branch} {head[:7]}")


if __name__ == "__main__":
    main()
