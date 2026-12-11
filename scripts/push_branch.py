"""Push the branch you are on, after the privacy check has passed on every commit that is new to GitHub.

    python scripts/push_branch.py

One command, so that a failed check cannot be followed by the push. It stops if:
  - the branch is main: merging is the owner's word, and is done another way (HANDOFF.md);
  - GitHub has commits on this branch that this clone lacks: another session is working on it;
  - the privacy check is missing from .git/hooks (OWNER_TASKS.md, "Only if something is found") or finds anything.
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


def main():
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
        new = f"{there}..{head}"
    else:
        new = f"origin/main..{head}"
    check = Path(git("rev-parse", "--git-path", "hooks").stdout.strip()) / "privacy_check.py"
    if not check.exists():
        raise SystemExit("STOP: this clone has no privacy_check.py in .git/hooks, so nothing would look at the commits first.")
    if subprocess.run([sys.executable, "-I", str(check), "--range", new]).returncode:
        raise SystemExit("STOP: nothing was pushed.")
    options, env = owners_login()
    git(*options, "push", "-q", "origin", f"{head}:refs/heads/{branch}", env=env)
    print(f"pushed {branch} {head[:7]}")


if __name__ == "__main__":
    main()
